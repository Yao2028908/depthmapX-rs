//! GeoJSON reader.
//!
//! FeatureCollection, Feature, GeometryCollection and the six geometry types
//! are all walked into rings and lines; polygons are closed if the file left
//! them open, and every chain becomes wall segments.

use dmx_core::geom::{Line, Point2f};
use serde_json::Value;

/// True when every coordinate looks like a longitude / latitude pair, which
/// means the file is in degrees and needs reprojecting before any analysis.
pub fn looks_like_lon_lat(path: &str) -> bool {
    let text = match std::fs::read_to_string(path) {
        Ok(t) => t,
        Err(_) => return false,
    };
    let value: Value = match serde_json::from_str(&text) {
        Ok(v) => v,
        Err(_) => return false,
    };
    let mut paths: Vec<Vec<Point2f>> = Vec::new();
    collect(&value, false, &mut paths);
    let mut seen = 0;
    for path in &paths {
        for p in path {
            if p.x.abs() > 180.0 || p.y.abs() > 90.0 {
                return false;
            }
            seen += 1;
        }
    }
    seen > 0
}

/// Read every line and polygon ring in the file as wall segments.
pub fn read_lines(path: &str) -> Result<Vec<Line>, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("cannot read {}: {}", path, e))?;
    let value: Value = serde_json::from_str(&text).map_err(|e| format!("bad JSON: {}", e))?;
    let mut paths: Vec<Vec<Point2f>> = Vec::new();
    collect(&value, false, &mut paths);
    let mut out = Vec::new();
    for path in &paths {
        for pair in path.windows(2) {
            if pair[0].dist(&pair[1]) > 0.0 {
                out.push(Line::new(pair[0], pair[1]));
            }
        }
    }
    if out.is_empty() {
        return Err("no line or polygon geometry in the GeoJSON".into());
    }
    Ok(out)
}

fn collect(value: &Value, close: bool, out: &mut Vec<Vec<Point2f>>) {
    let kind = value.get("type").and_then(|t| t.as_str()).unwrap_or("");
    match kind {
        "FeatureCollection" => {
            if let Some(items) = value.get("features").and_then(|f| f.as_array()) {
                for item in items {
                    collect(item, false, out);
                }
            }
        }
        "Feature" => {
            if let Some(geometry) = value.get("geometry") {
                collect(geometry, false, out);
            }
        }
        "GeometryCollection" => {
            if let Some(items) = value.get("geometries").and_then(|g| g.as_array()) {
                for item in items {
                    collect(item, false, out);
                }
            }
        }
        "LineString" => push_path(value.get("coordinates"), false, out),
        "MultiLineString" => {
            if let Some(items) = value.get("coordinates").and_then(|c| c.as_array()) {
                for item in items {
                    push_path(Some(item), false, out);
                }
            }
        }
        "Polygon" => {
            if let Some(items) = value.get("coordinates").and_then(|c| c.as_array()) {
                for ring in items {
                    push_path(Some(ring), true, out);
                }
            }
        }
        "MultiPolygon" => {
            if let Some(polygons) = value.get("coordinates").and_then(|c| c.as_array()) {
                for polygon in polygons {
                    if let Some(rings) = polygon.as_array() {
                        for ring in rings {
                            push_path(Some(ring), true, out);
                        }
                    }
                }
            }
        }
        // points carry no walls, and unknown types are ignored on purpose
        _ => {
            let _ = close;
        }
    }
}

fn push_path(value: Option<&Value>, close: bool, out: &mut Vec<Vec<Point2f>>) {
    let items = match value.and_then(|v| v.as_array()) {
        Some(items) => items,
        None => return,
    };
    let mut path = Vec::with_capacity(items.len());
    for item in items {
        let pair = match item.as_array() {
            Some(pair) => pair,
            None => continue,
        };
        let x = match pair.first().and_then(|v| v.as_f64()) {
            Some(x) => x,
            None => continue,
        };
        let y = match pair.get(1).and_then(|v| v.as_f64()) {
            Some(y) => y,
            None => continue,
        };
        path.push(Point2f::new(x, y));
    }
    if close {
        if let (Some(first), Some(last)) = (path.first().copied(), path.last().copied()) {
            if first.dist(&last) > 0.0 {
                path.push(first);
            }
        }
    }
    if path.len() >= 2 {
        out.push(path);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn write_temp(name: &str, text: &str) -> String {
        let dir = std::env::temp_dir().join("dmx-geojson-test");
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join(name);
        std::fs::write(&path, text).unwrap();
        path.to_string_lossy().to_string()
    }

    #[test]
    fn a_feature_collection_yields_walls() {
        let text = r#"{"type":"FeatureCollection","features":[
            {"type":"Feature","geometry":{"type":"LineString","coordinates":[[0,0],[4,0]]}},
            {"type":"Feature","geometry":{"type":"Polygon","coordinates":[[[0,0],[2,0],[2,2],[0,0]]]}}
        ]}"#;
        let path = write_temp("walls.geojson", text);
        let lines = read_lines(&path).unwrap();
        // one segment for the line, three for the triangle ring
        assert_eq!(lines.len(), 4);
    }

    #[test]
    fn point_geometry_is_rejected() {
        let text = r#"{"type":"Point","coordinates":[1,2]}"#;
        let path = write_temp("point.geojson", text);
        assert!(read_lines(&path).is_err());
    }

    #[test]
    fn a_closed_polygon_is_not_duplicated() {
        let text = r#"{"type":"Polygon","coordinates":[[[0,0],[2,0],[2,2],[0,0]]]}"#;
        let path = write_temp("closed.geojson", text);
        let lines = read_lines(&path).unwrap();
        assert_eq!(lines.len(), 3);
    }
}
