//! CSV / TSV import and export, matching depthmapX table output.

use std::fs::File;
use std::io::{BufRead, BufReader, BufWriter, Write};

use dmx_core::attr::{format_float, Value};
use dmx_core::geom::Line;
use dmx_core::shape::{MapType, ShapeMap};
use dmx_core::PointMap;

use crate::{IoError, Result};

/// Field delimiter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Delimiter {
    Comma,
    Tab,
}

impl Delimiter {
    pub fn char(self) -> char {
        match self {
            Delimiter::Comma => ',',
            Delimiter::Tab => '\t',
        }
    }

    /// Guess from the file extension or the first line.
    pub fn detect(path: &str, first_line: &str) -> Delimiter {
        if path.to_ascii_lowercase().ends_with(".tsv") || path.to_ascii_lowercase().ends_with(".txt") {
            Delimiter::Tab
        } else if first_line.contains('\t') && !first_line.contains(',') {
            Delimiter::Tab
        } else {
            Delimiter::Comma
        }
    }
}

fn split_line(line: &str, delim: char) -> Vec<String> {
    // minimal RFC4180 support: quoted fields may contain the delimiter
    let mut fields = Vec::new();
    let mut current = String::new();
    let mut in_quotes = false;
    for ch in line.chars() {
        match ch {
            '"' => in_quotes = !in_quotes,
            c if c == delim && !in_quotes => {
                fields.push(current.trim().to_string());
                current = String::new();
            }
            c => current.push(c),
        }
    }
    fields.push(current.trim().to_string());
    fields
}

/// Read a CSV/TSV table of axial or segment lines.
///
/// The header must contain x1/y1/x2/y2 (case insensitive); a Ref column is
/// optional. Every other numeric column is copied into the attribute table so
/// that connectivity/analysis values can be compared against a reference file.
pub fn read_lines_csv(path: &str, map_type: MapType) -> Result<ShapeMap> {
    let file = File::open(path)?;
    let mut reader = BufReader::new(file);
    let mut first = String::new();
    reader.read_line(&mut first)?;
    let delim = Delimiter::detect(path, &first);

    let header = split_line(first.trim_end_matches(['\r', '\n']), delim.char());
    let mut x1 = None;
    let mut y1 = None;
    let mut x2 = None;
    let mut y2 = None;
    let mut ref_col = None;
    for (i, name) in header.iter().enumerate() {
        match name.to_ascii_lowercase().as_str() {
            "x1" => x1 = Some(i),
            "y1" => y1 = Some(i),
            "x2" => x2 = Some(i),
            "y2" => y2 = Some(i),
            "ref" => ref_col = Some(i),
            _ => {}
        }
    }
    let (x1, y1, x2, y2) = match (x1, y1, x2, y2) {
        (Some(a), Some(b), Some(c), Some(d)) => (a, b, c, d),
        _ => return Err(IoError::Parse("missing x1/y1/x2/y2 columns".into())),
    };

    let mut map = ShapeMap::new("Imported map", map_type);
    // create all non-geometry columns up front
    let mut column_map: Vec<(usize, usize)> = Vec::new();
    for (i, name) in header.iter().enumerate() {
        if i == x1 || i == y1 || i == x2 || i == y2 || Some(i) == ref_col {
            continue;
        }
        if name.is_empty() {
            continue;
        }
        let col = map.attributes.insert_or_reset_column(name);
        column_map.push((i, col));
    }

    let mut row_index = 0i32;
    for line in reader.lines() {
        let line = line?;
        if line.trim().is_empty() {
            continue;
        }
        let fields = split_line(&line, delim.char());
        if fields.len() <= x2.max(y2) {
            continue;
        }
        let (px1, py1, px2, py2) = match (
            fields[x1].parse::<f64>(),
            fields[y1].parse::<f64>(),
            fields[x2].parse::<f64>(),
            fields[y2].parse::<f64>(),
        ) {
            (Ok(a), Ok(b), Ok(c), Ok(d)) => (a, b, c, d),
            _ => continue,
        };
        let key = map.make_line_shape(Line::from_xy(px1, py1, px2, py2));
        let _ = row_index;
        row_index += 1;
        for (src, dst) in &column_map {
            if let Some(text) = fields.get(*src) {
                if text.is_empty() {
                    continue;
                }
                let value = match text.parse::<f64>() {
                    Ok(v) => Value::Float(v as f32),
                    Err(_) => Value::Text(text.clone()),
                };
                map.attributes.set(key, *dst, value);
            }
        }
    }
    Ok(map)
}

/// Write a shape map (lines or points) as CSV/TSV.
pub fn write_shape_map_csv(map: &ShapeMap, path: &str, delim: Delimiter) -> Result<()> {
    let file = File::create(path)?;
    let mut out = BufWriter::new(file);
    let d = delim.char();

    let is_point = map.shapes.values().all(|s| s.is_point());
    let mut header: Vec<String> = vec!["Ref".into()];
    if is_point {
        header.push("x".into());
        header.push("y".into());
    } else if map.map_type == MapType::Segment {
        header.extend(["x1", "y1", "x2", "y2"].iter().map(|s| s.to_string()));
    } else {
        header.extend(["x1", "y1", "x2", "y2"].iter().map(|s| s.to_string()));
    }
    for c in map.attributes.columns() {
        header.push(c.name.clone());
    }
    writeln!(out, "{}", header.join(&d.to_string()))?;

    for (key, shape) in &map.shapes {
        let mut row: Vec<String> = vec![key.to_string()];
        if is_point {
            let p = shape.get_point();
            row.push(format_float(p.x));
            row.push(format_float(p.y));
        } else if shape.is_line() {
            let l = shape.get_line();
            row.push(format_float(l.a.x));
            row.push(format_float(l.a.y));
            row.push(format_float(l.b.x));
            row.push(format_float(l.b.y));
        } else {
            for p in &shape.points {
                row.push(format_float(p.x));
                row.push(format_float(p.y));
            }
        }
        for i in 0..map.attributes.column_count() {
            row.push(map.attributes.get(*key, i).as_str());
        }
        writeln!(out, "{}", row.join(&d.to_string()))?;
    }
    out.flush()?;
    Ok(())
}

/// Write a point map (VGA grid) as CSV/TSV: Ref, x, y, then all columns.
pub fn write_pointmap_csv(map: &PointMap, path: &str, delim: Delimiter) -> Result<()> {
    let file = File::create(path)?;
    let mut out = BufWriter::new(file);
    let d = delim.char();
    let mut header: Vec<String> = vec!["Ref".into(), "x".into(), "y".into()];
    for c in map.attributes.columns() {
        header.push(c.name.clone());
    }
    writeln!(out, "{}", header.join(&d.to_string()))?;

    for (idx, point) in map.points.iter().enumerate() {
        if !point.filled {
            continue;
        }
        let (col, row) = map.col_row(idx);
        let p = map.point_location(col, row);
        let mut fields: Vec<String> =
            vec![idx.to_string(), format_float(p.x), format_float(p.y)];
        for i in 0..map.attributes.column_count() {
            fields.push(map.attributes.get(idx as i32, i).as_str());
        }
        writeln!(out, "{}", fields.join(&d.to_string()))?;
    }
    out.flush()?;
    Ok(())
}
