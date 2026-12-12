//! ESRI shapefile (.shp) reader.
//!
//! Only geometry is read. Every part of a polyline or polygon becomes a chain
//! of wall segments, which is exactly what the VGA and segment analyses need,
//! and what the DXF reader produces for a drawing layer.

use dmx_core::geom::{Line, Point2f};

const FILE_CODE: i32 = 9994;
const HEADER_BYTES: usize = 100;

fn be_i32(b: &[u8], at: usize) -> Option<i32> {
    let s = b.get(at..at + 4)?;
    Some(i32::from_be_bytes([s[0], s[1], s[2], s[3]]))
}

fn le_i32(b: &[u8], at: usize) -> Option<i32> {
    let s = b.get(at..at + 4)?;
    Some(i32::from_le_bytes([s[0], s[1], s[2], s[3]]))
}

fn le_f64(b: &[u8], at: usize) -> Option<f64> {
    let s = b.get(at..at + 8)?;
    let mut a = [0u8; 8];
    a.copy_from_slice(s);
    Some(f64::from_le_bytes(a))
}

/// The unit named by the `.prj` sidecar, in either ESRI WKT or a proj string.
pub fn prj_units(path: &str) -> Option<dmx_core::units::Unit> {
    use dmx_core::units::Unit;
    let base = std::path::Path::new(path);
    let mut text = None;
    for ext in ["prj", "PRJ"] {
        if let Ok(t) = std::fs::read_to_string(base.with_extension(ext)) {
            text = Some(t);
            break;
        }
    }
    let text = text?;
    let lower = text.to_ascii_lowercase();
    // a geographic CRS is in degrees, which is not a length unit at all
    if lower.contains("geogcs") || lower.contains("+proj=longlat") {
        return None;
    }
    if lower.contains("+units=us-ft") || lower.contains("+units=ft") || lower.contains("\"foot") || lower.contains("\"feet")
    {
        return Some(Unit::Foot);
    }
    if lower.contains("+units=m") || lower.contains("\"meter") || lower.contains("\"metre") {
        return Some(Unit::Metre);
    }
    None
}

/// Read every polyline and polygon in the file as wall segments.
pub fn read_lines(path: &str) -> Result<Vec<Line>, String> {
    let data = std::fs::read(path).map_err(|e| format!("cannot read {}: {}", path, e))?;
    if data.len() < HEADER_BYTES {
        return Err("file is too short to be a shapefile".into());
    }
    if be_i32(&data, 0) != Some(FILE_CODE) {
        return Err("not a shapefile: bad file code".into());
    }
    let mut out = Vec::new();
    let mut at = HEADER_BYTES;
    while at + 8 <= data.len() {
        // record number (big endian) then the content length in 16 bit words
        let words = match be_i32(&data, at + 4) {
            Some(w) if w > 0 => w as usize,
            _ => break,
        };
        let start = at + 8;
        let end = start + words * 2;
        if end > data.len() {
            break; // a truncated tail is not worth failing the whole file
        }
        read_record(&data[start..end], &mut out)?;
        at = end;
    }
    if out.is_empty() {
        return Err("the shapefile has no polyline or polygon geometry".into());
    }
    Ok(out)
}

/// Shape types 3/13/23 (polyline) and 5/15/25 (polygon) share one layout.
fn read_record(rec: &[u8], out: &mut Vec<Line>) -> Result<(), String> {
    let shape = le_i32(rec, 0).ok_or("empty record")?;
    match shape {
        3 | 5 | 13 | 15 | 23 | 25 => {}
        // null, point and multipoint records carry no walls
        _ => return Ok(()),
    }
    let num_parts = le_i32(rec, 36).ok_or("bad part count")?.max(0) as usize;
    let num_points = le_i32(rec, 40).ok_or("bad point count")?.max(0) as usize;
    if num_parts == 0 || num_points == 0 {
        return Ok(());
    }
    let parts_at = 44;
    let mut parts = Vec::with_capacity(num_parts + 1);
    for i in 0..num_parts {
        parts.push(le_i32(rec, parts_at + i * 4).ok_or("bad part index")?.max(0) as usize);
    }
    parts.push(num_points);

    let points_at = parts_at + num_parts * 4;
    let mut points = Vec::with_capacity(num_points);
    for i in 0..num_points {
        let x = le_f64(rec, points_at + i * 16).ok_or("bad point")?;
        let y = le_f64(rec, points_at + i * 16 + 8).ok_or("bad point")?;
        points.push(Point2f::new(x, y));
    }

    for w in parts.windows(2) {
        let (from, to) = (w[0], w[1]);
        if to <= from || to > points.len() {
            continue;
        }
        for pair in points[from..to].windows(2) {
            if pair[0].dist(&pair[1]) > 0.0 {
                out.push(Line::new(pair[0], pair[1]));
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Build a minimal shapefile holding one two point polyline.
    fn sample_shp() -> Vec<u8> {
        let mut content = Vec::new();
        content.extend_from_slice(&3i32.to_le_bytes()); // polyline
        for _ in 0..4 {
            content.extend_from_slice(&0f64.to_le_bytes()); // bounding box
        }
        content.extend_from_slice(&1i32.to_le_bytes()); // one part
        content.extend_from_slice(&2i32.to_le_bytes()); // two points
        content.extend_from_slice(&0i32.to_le_bytes()); // part starts at 0
        content.extend_from_slice(&0f64.to_le_bytes());
        content.extend_from_slice(&0f64.to_le_bytes());
        content.extend_from_slice(&3f64.to_le_bytes());
        content.extend_from_slice(&4f64.to_le_bytes());

        let words = (content.len() / 2) as i32;
        let mut file = Vec::new();
        file.extend_from_slice(&FILE_CODE.to_be_bytes());
        file.resize(24, 0);
        let total_words = (HEADER_BYTES + 8 + content.len()) / 2;
        file.extend_from_slice(&(total_words as i32).to_be_bytes());
        file.extend_from_slice(&1000i32.to_le_bytes()); // version
        file.extend_from_slice(&3i32.to_le_bytes()); // polyline
        file.resize(HEADER_BYTES, 0);
        file.extend_from_slice(&1i32.to_be_bytes()); // record number
        file.extend_from_slice(&words.to_be_bytes());
        file.extend_from_slice(&content);
        file
    }

    #[test]
    fn a_polyline_becomes_wall_segments() {
        let dir = std::env::temp_dir().join("dmx-shp-test");
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("sample.shp");
        std::fs::write(&path, sample_shp()).unwrap();

        let lines = read_lines(path.to_str().unwrap()).unwrap();
        assert_eq!(lines.len(), 1);
        assert!((lines[0].a.x - 0.0).abs() < 1e-9);
        assert!((lines[0].b.x - 3.0).abs() < 1e-9);
        assert!((lines[0].b.y - 4.0).abs() < 1e-9);
    }

    #[test]
    fn a_file_without_geometry_is_an_error() {
        let dir = std::env::temp_dir().join("dmx-shp-test");
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("empty.shp");
        std::fs::write(&path, vec![0u8; 100]).unwrap();
        assert!(read_lines(path.to_str().unwrap()).is_err());
    }
}
