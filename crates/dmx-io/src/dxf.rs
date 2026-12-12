//! Minimal ASCII DXF reader (LINE, LWPOLYLINE, POLYLINE, POINT, ARC, CIRCLE).
//!
//! depthmapX imports drawings as line layers; this reader keeps the same model:
//! one layer per DXF layer name, each holding straight segments (arcs and
//! circles are tessellated) and points.

use std::collections::BTreeMap;
use std::fs;

use dmx_core::geom::{Line, Point2f};
use dmx_core::shape::{MapType, ShapeMap};

use crate::{IoError, Result};

/// One DXF layer.
#[derive(Clone, Debug, Default)]
pub struct DxfLayer {
    pub lines: Vec<Line>,
    pub points: Vec<Point2f>,
}

/// A parsed DXF drawing.
#[derive(Clone, Debug, Default)]
pub struct DxfDrawing {
    pub layers: BTreeMap<String, DxfLayer>,
}

impl DxfDrawing {
    pub fn layer_names(&self) -> Vec<String> {
        self.layers.keys().cloned().collect()
    }

    /// All lines of a layer (or of every layer when name is None).
    pub fn lines(&self, layer: Option<&str>) -> Vec<Line> {
        match layer {
            Some(name) => self.layers.get(name).map(|l| l.lines.clone()).unwrap_or_default(),
            None => self.layers.values().flat_map(|l| l.lines.iter().copied()).collect(),
        }
    }

    /// Build a drawing shape map from a layer (all layers when None).
    pub fn to_shape_map(&self, layer: Option<&str>) -> ShapeMap {
        let mut map = ShapeMap::new(layer.unwrap_or("DXF drawing"), MapType::Drawing);
        for l in self.lines(layer) {
            map.make_line_shape(l);
        }
        if let Some(name) = layer {
            if let Some(dl) = self.layers.get(name) {
                for p in &dl.points {
                    map.make_point_shape(*p);
                }
            }
        }
        map
    }
}

struct Pair {
    code: i32,
    value: String,
}

fn read_pairs(text: &str) -> Vec<Pair> {
    let mut lines = text.lines();
    let mut pairs = Vec::new();
    while let (Some(code_line), Some(value_line)) = (lines.next(), lines.next()) {
        if let Ok(code) = code_line.trim().parse::<i32>() {
            pairs.push(Pair { code, value: value_line.trim().to_string() });
        }
    }
    pairs
}

fn tessellate_arc(centre: Point2f, radius: f64, start: f64, end: f64, segments: usize) -> Vec<Line> {
    let mut out = Vec::new();
    let mut sweep = end - start;
    while sweep <= 0.0 {
        sweep += std::f64::consts::TAU;
    }
    let steps = segments.max(4);
    let mut prev = Point2f::new(centre.x + radius * start.cos(), centre.y + radius * start.sin());
    for i in 1..=steps {
        let a = start + sweep * i as f64 / steps as f64;
        let p = Point2f::new(centre.x + radius * a.cos(), centre.y + radius * a.sin());
        if prev.dist(&p) > 1e-12 {
            out.push(Line::new(prev, p));
        }
        prev = p;
    }
    out
}

/// Read an ASCII DXF file.
/// The unit the drawing declares through the AutoCAD `$INSUNITS` header
/// variable, which is the authoritative answer when a file bothers to set it.
pub fn header_units(path: &str) -> Option<dmx_core::units::Unit> {
    use dmx_core::units::Unit;
    let text = std::fs::read_to_string(path).ok()?;
    let mut lines = text.lines();
    while let Some(code) = lines.next() {
        let value = match lines.next() {
            Some(v) => v,
            None => return None,
        };
        if code.trim() != "9" || value.trim() != "$INSUNITS" {
            continue;
        }
        // the value follows as a group 70 pair
        for _ in 0..4 {
            let c = lines.next()?;
            let v = lines.next()?;
            if c.trim() == "70" {
                return match v.trim().parse::<i32>().ok()? {
                    1 => Some(Unit::Inch),
                    2 => Some(Unit::Foot),
                    4 => Some(Unit::Millimetre),
                    5 => Some(Unit::Centimetre),
                    6 => Some(Unit::Metre),
                    7 => Some(Unit::Kilometre),
                    _ => None,
                };
            }
        }
        return None;
    }
    None
}

pub fn read_dxf(path: &str) -> Result<DxfDrawing> {
    let text = fs::read_to_string(path)?;
    let pairs = read_pairs(&text);
    let mut drawing = DxfDrawing::default();
    let mut i = 0usize;
    // legacy polyline state
    let mut poly_layer: Option<String> = None;
    let mut poly_points: Vec<Point2f> = Vec::new();
    let mut poly_closed = false;

    while i < pairs.len() {
        if pairs[i].code != 0 {
            i += 1;
            continue;
        }
        let entity = pairs[i].value.to_ascii_uppercase();
        i += 1;
        let mut layer = String::from("0");
        let mut flags = 0i32;
        let mut coords: Vec<(i32, Point2f)> = Vec::new();
        let mut xs: Vec<f64> = Vec::new();
        let mut ys: Vec<f64> = Vec::new();
        let mut radius = 0.0f64;
        let mut start_angle = 0.0f64;
        let mut end_angle = 0.0f64;

        while i < pairs.len() && pairs[i].code != 0 {
            let code = pairs[i].code;
            let value = pairs[i].value.clone();
            match code {
                8 => layer = value,
                70 => flags = value.parse().unwrap_or(0),
                10 => xs.push(value.parse().unwrap_or(0.0)),
                20 => ys.push(value.parse().unwrap_or(0.0)),
                40 => radius = value.parse().unwrap_or(0.0),
                50 => start_angle = value.parse().unwrap_or(0.0),
                51 => end_angle = value.parse().unwrap_or(0.0),
                11 => coords.push((11, Point2f::new(value.parse().unwrap_or(0.0), 0.0))),
                21 => {
                    if let Some(last) = coords.last_mut() {
                        if last.0 == 11 {
                            last.1.y = value.parse().unwrap_or(0.0);
                        }
                    }
                }
                _ => {}
            }
            i += 1;
        }

        match entity.as_str() {
            "LINE" => {
                // 10/20 start, 11/21 end (collected via xs/ys and coords)
                let start = Point2f::new(xs.first().copied().unwrap_or(0.0), ys.first().copied().unwrap_or(0.0));
                let end = coords
                    .iter()
                    .find(|(c, _)| *c == 11)
                    .map(|(_, p)| *p)
                    .unwrap_or_default();
                drawing.layers.entry(layer).or_default().lines.push(Line::new(start, end));
            }
            "POINT" => {
                let p = Point2f::new(xs.first().copied().unwrap_or(0.0), ys.first().copied().unwrap_or(0.0));
                drawing.layers.entry(layer).or_default().points.push(p);
            }
            "LWPOLYLINE" => {
                let mut pts: Vec<Point2f> = Vec::new();
                let n = xs.len().min(ys.len());
                for k in 0..n {
                    pts.push(Point2f::new(xs[k], ys[k]));
                }
                let closed = flags & 1 == 1;
                let l = drawing.layers.entry(layer).or_default();
                for w in pts.windows(2) {
                    l.lines.push(Line::new(w[0], w[1]));
                }
                if closed && pts.len() > 2 {
                    l.lines.push(Line::new(pts[pts.len() - 1], pts[0]));
                }
            }
            "POLYLINE" => {
                poly_layer = Some(layer);
                poly_points.clear();
                poly_closed = flags & 1 == 1;
            }
            "VERTEX" => {
                if poly_layer.is_some() {
                    poly_points.push(Point2f::new(
                        xs.first().copied().unwrap_or(0.0),
                        ys.first().copied().unwrap_or(0.0),
                    ));
                }
            }
            "SEQEND" => {
                if let Some(l) = poly_layer.take() {
                    let entry = drawing.layers.entry(l).or_default();
                    for w in poly_points.windows(2) {
                        entry.lines.push(Line::new(w[0], w[1]));
                    }
                    if poly_closed && poly_points.len() > 2 {
                        entry.lines.push(Line::new(poly_points[poly_points.len() - 1], poly_points[0]));
                    }
                }
            }
            "CIRCLE" | "ARC" => {
                let centre = Point2f::new(xs.first().copied().unwrap_or(0.0), ys.first().copied().unwrap_or(0.0));
                let (a0, a1) = if entity == "CIRCLE" {
                    (0.0, std::f64::consts::TAU)
                } else {
                    (start_angle.to_radians(), end_angle.to_radians())
                };
                let segs = tessellate_arc(centre, radius, a0, a1, 64);
                drawing.layers.entry(layer).or_default().lines.extend(segs);
            }
            _ => {}
        }
    }
    if drawing.layers.is_empty() {
        return Err(IoError::Parse("no supported DXF entities found".into()));
    }
    Ok(drawing)
}
