//! The native depthmapX .graph container.
//!
//! A .graph file is a sequence of tagged sections:
//!
//!   'grf' + version, state, view class, grid/text flags,
//!   'x' properties, 'l' drawing layers, 'p' point maps, 'g' processed flag,
//!   'a' angular flag, 'x' shape graphs, 's' data maps.
//!
//! The binary layout follows salalib/shapemap.cpp, salalib/spacepix*.cpp and
//! salalib/mgraph.cpp (version 440, the format written by current depthmapX).

use std::collections::BTreeMap;
use std::fs::File;
use std::io::{BufReader, Read};

use dmx_core::attr::Value;
use dmx_core::geom::{Line, Point2f, Region};
use dmx_core::shape::{Connector, MapType, SalaShape, ShapeKind, ShapeMap};

use crate::{IoError, Result};

/// A loaded document: drawing layers plus shape graphs.
#[derive(Debug, Default)]
pub struct GraphDocument {
    pub version: i32,
    pub state: i32,
    pub properties: BTreeMap<String, String>,
    pub drawing_layers: BTreeMap<String, Vec<Line>>,
    pub shape_graphs: Vec<ShapeMap>,
}

struct Reader {
    data: Vec<u8>,
    pos: usize,
}

impl Reader {
    fn new(data: Vec<u8>) -> Self {
        Reader { data, pos: 0 }
    }

    fn remaining(&self) -> usize {
        self.data.len().saturating_sub(self.pos)
    }

    fn u8(&mut self) -> Result<u8> {
        if self.pos >= self.data.len() {
            return Err(IoError::Parse("unexpected end of graph file".into()));
        }
        let b = self.data[self.pos];
        self.pos += 1;
        Ok(b)
    }

    fn bool(&mut self) -> Result<bool> {
        Ok(self.u8()? != 0)
    }

    fn i32(&mut self) -> Result<i32> {
        if self.pos + 4 > self.data.len() {
            return Err(IoError::Parse("unexpected end of graph file".into()));
        }
        let v = i32::from_le_bytes(self.data[self.pos..self.pos + 4].try_into().unwrap());
        self.pos += 4;
        Ok(v)
    }

    fn u32(&mut self) -> Result<u32> {
        Ok(self.i32()? as u32)
    }

    fn i64(&mut self) -> Result<i64> {
        if self.pos + 8 > self.data.len() {
            return Err(IoError::Parse("unexpected end of graph file".into()));
        }
        let v = i64::from_le_bytes(self.data[self.pos..self.pos + 8].try_into().unwrap());
        self.pos += 8;
        Ok(v)
    }

    fn f32(&mut self) -> Result<f32> {
        Ok(f32::from_bits(self.u32()?))
    }

    fn f64(&mut self) -> Result<f64> {
        if self.pos + 8 > self.data.len() {
            return Err(IoError::Parse("unexpected end of graph file".into()));
        }
        let v = f64::from_le_bytes(self.data[self.pos..self.pos + 8].try_into().unwrap());
        self.pos += 8;
        Ok(v)
    }

    fn skip(&mut self, n: usize) -> Result<()> {
        if self.pos + n > self.data.len() {
            return Err(IoError::Parse("unexpected end of graph file".into()));
        }
        self.pos += n;
        Ok(())
    }

    /// Length-prefixed string (int32 length, then bytes).
    fn string(&mut self) -> Result<String> {
        let len = self.i32()?;
        if len < 0 || len as usize > self.remaining() {
            return Err(IoError::Parse("bad string length in graph file".into()));
        }
        let bytes = &self.data[self.pos..self.pos + len as usize];
        self.pos += len as usize;
        Ok(String::from_utf8_lossy(bytes).to_string())
    }

    fn region(&mut self) -> Result<Region> {
        let x1 = self.f64()?;
        let y1 = self.f64()?;
        let x2 = self.f64()?;
        let y2 = self.f64()?;
        Ok(Region::new(Point2f::new(x1.min(x2), y1.min(y2)), Point2f::new(x1.max(x2), y1.max(y2))))
    }

    fn vector_i32(&mut self) -> Result<Vec<i32>> {
        let n = self.u32()? as usize;
        if n > self.remaining() / 4 {
            return Err(IoError::Parse("bad vector length in graph file".into()));
        }
        let mut v = Vec::with_capacity(n);
        for _ in 0..n {
            v.push(self.i32()?);
        }
        Ok(v)
    }

    fn vector_f32(&mut self) -> Result<Vec<f32>> {
        let n = self.u32()? as usize;
        if n > self.remaining() / 4 {
            return Err(IoError::Parse("bad vector length in graph file".into()));
        }
        let mut v = Vec::with_capacity(n);
        for _ in 0..n {
            v.push(self.f32()?);
        }
        Ok(v)
    }

    fn vector_points(&mut self) -> Result<Vec<Point2f>> {
        let n = self.u32()? as usize;
        if n > self.remaining() / 16 {
            return Err(IoError::Parse("bad point list in graph file".into()));
        }
        let mut v = Vec::with_capacity(n);
        for _ in 0..n {
            let x = self.f64()?;
            let y = self.f64()?;
            v.push(Point2f::new(x, y));
        }
        Ok(v)
    }

    #[allow(dead_code)]
    fn peek(&self) -> Option<u8> {
        self.data.get(self.pos).copied()
    }
}

/// Read a .graph file.
pub fn read_graph(path: &str) -> Result<GraphDocument> {
    let mut data = Vec::new();
    BufReader::new(File::open(path)?).read_to_end(&mut data)?;
    if data.len() < 8 || &data[0..3] != b"grf" {
        return Err(IoError::Parse("not a depthmapX graph file".into()));
    }
    let mut r = Reader::new(data);
    r.skip(3)?;
    let version = r.i32()?;
    if !(70..=440).contains(&version) {
        return Err(IoError::Unsupported(format!("graph version {} is not supported", version)));
    }
    let mut doc = GraphDocument { version, ..Default::default() };
    if version >= 72 {
        doc.state = r.i32()?;
    }
    if version >= 130 {
        let _view_class = r.i32()?;
    }
    if version >= 220 {
        let _showgrid = r.bool()?;
        let _showtext = r.bool()?;
    }
    if version < 70 {
        return Err(IoError::Unsupported("pre-ngraph files are not supported".into()));
    }

    let mut typ = r.u8()?;
    if typ == b'x' {
        // FileProperties: person, organisation, date, program, title, location, description
        for key in ["person", "organisation", "date", "program", "title", "location", "description"] {
            let value = r.string()?;
            doc.properties.insert(key.to_string(), value);
        }
        if r.remaining() == 0 {
            return Ok(doc);
        }
        typ = r.u8()?;
    }
    if typ == b'l' {
        read_drawing_layers(&mut r, &mut doc)?;
        if r.remaining() == 0 {
            return Ok(doc);
        }
        typ = r.u8()?;
    }
    if typ == b'p' {
        // point maps are not needed for axial/segment work
        return Ok(doc);
    }
    if typ == b'g' {
        if r.remaining() == 0 {
            return Ok(doc);
        }
        typ = r.u8()?;
    }
    if typ == b'a' {
        if r.remaining() == 0 {
            return Ok(doc);
        }
        typ = r.u8()?;
    }
    if typ == b'x' {
        read_shape_graphs(&mut r, &mut doc)?;
    }
    Ok(doc)
}

fn read_drawing_layers(r: &mut Reader, doc: &mut GraphDocument) -> Result<()> {
    // SuperSpacePixel (vector of SpacePixelFile): name, region, count
    let _name = r.string()?;
    let _region = r.region()?;
    let files = r.i32()?.max(0);
    for _ in 0..files {
        // SpacePixelFile: name, region, count of ShapeMap sub-layers
        let file_name = r.string()?;
        let _file_region = r.region()?;
        let layers = r.i32()?.max(0);
        for _ in 0..layers {
            let layer = read_shape_map(r)?;
            let key = if file_name.is_empty() { layer.name.clone() } else { file_name.clone() };
            let entry = doc.drawing_layers.entry(key).or_default();
            for shape in layer.shapes.values() {
                if shape.points.len() < 2 {
                    continue;
                }
                if shape.is_line() {
                    entry.push(shape.get_line());
                } else if !shape.is_point() {
                    for w in shape.points.windows(2) {
                        entry.push(Line::new(w[0], w[1]));
                    }
                }
            }
        }
    }
    Ok(())
}

fn read_shape_graphs(r: &mut Reader, doc: &mut GraphDocument) -> Result<()> {
    let _displayed = r.u32()?;
    let count = r.u32()? as usize;
    for _ in 0..count {
        // ShapeGraph::read: key vertex count then the key vertex sets
        let _keyvertexcount = r.i32()?;
        let sets = r.i32()?.max(0);
        for _ in 0..sets {
            let _vertices = r.vector_i32()?;
        }
        let map = read_shape_map(r)?;
        doc.shape_graphs.push(map);
    }
    // trailing all-line map placeholders (two empty vectors)
    if r.remaining() >= 8 {
        let _ = r.u32()?;
        let _ = r.u32()?;
    }
    Ok(())
}

fn map_type_from_i32(v: i32) -> MapType {
    match v & 0x00ff {
        0x01 => MapType::Drawing,
        0x02 => MapType::Data,
        0x04 => MapType::PointMap,
        0x08 => MapType::Convex,
        0x10 => MapType::AllLine,
        0x20 => MapType::Axial,
        0x40 => MapType::Segment,
        0x80 => MapType::Pesh,
        _ => MapType::Empty,
    }
}

fn read_shape_map(r: &mut Reader) -> Result<ShapeMap> {
    let name = r.string()?;
    let map_type = map_type_from_i32(r.i32()?);
    let _show = r.bool()?;
    let _editable = r.bool()?;
    let region = r.region()?;
    let _rows = r.i32()?;
    let _cols = r.i32()?;
    let _obj_ref = r.i32()?;
    let _depr = r.i32()?;

    let mut map = ShapeMap::new(&name, map_type);
    map.region = region;

    // ---- shapes ------------------------------------------------------------
    let shape_count = r.i32()?.max(0);
    for _ in 0..shape_count {
        let key = r.i32()?;
        let kind = r.u8()?;
        // Line: four doubles plus parity/direction flags; for a line shape this
        // region *is* the geometry (m_points stays empty in the file)
        let x1 = r.f64()?;
        let y1 = r.f64()?;
        let x2 = r.f64()?;
        let y2 = r.f64()?;
        let parity = r.u8()? != 0;
        r.skip(7)?;
        let cx = r.f64()?;
        let cy = r.f64()?;
        let _area = r.f64()?;
        let _perimeter = r.f64()?;
        let mut points = r.vector_points()?;
        let shape_kind = if kind & 0x01 == 0x01 {
            dmx_core::shape::ShapeKind::Point
        } else if kind & 0x02 == 0x02 {
            dmx_core::shape::ShapeKind::Line
        } else if kind & 0x04 == 0x04 {
            if kind & 0x40 == 0x40 {
                dmx_core::shape::ShapeKind::Poly
            } else {
                dmx_core::shape::ShapeKind::PolyLine
            }
        } else {
            dmx_core::shape::ShapeKind::Point
        };
        if shape_kind == dmx_core::shape::ShapeKind::Line && points.len() < 2 {
            let start = Point2f::new(x1, if parity { y1 } else { y2 });
            let end = Point2f::new(x2, if parity { y2 } else { y1 });
            points = vec![start, end];
        } else if shape_kind == dmx_core::shape::ShapeKind::Point && points.is_empty() {
            points = vec![Point2f::new(cx, cy)];
        }
        map.insert_loaded_shape(key, dmx_core::shape::SalaShape { kind: shape_kind, points });
    }

    // ---- legacy object list (unused by depthmapX) --------------------------
    let objects = r.i32()?.max(0);
    for _ in 0..objects {
        let _key = r.i32()?;
        let size = r.u32()? as usize;
        r.skip(size.saturating_mul(4))?;
    }

    // ---- attribute table ---------------------------------------------------
    read_attribute_table(r, &mut map)?;
    let _displayed_attribute = r.i32()?;

    // ---- connectors --------------------------------------------------------
    let connectors = r.i32()?.max(0);
    for _ in 0..connectors {
        let connections: Vec<i32> = r.vector_i32()?;
        let axialref = r.i32()?;
        let forward = read_segconn_map(r)?;
        let backward = read_segconn_map(r)?;
        let mut connector = Connector::default();
        connector.connections = connections.iter().map(|c| *c as usize).collect();
        connector.weights = vec![0.0; connector.connections.len()];
        connector.ss_weight = axialref as f32;
        connector.forward_segconns = forward;
        connector.back_segconns = backward;
        map.connectors.push(connector);
    }
    let links = r.vector_i32()?;
    let unlinks = r.vector_i32()?;
    map.links = links.chunks(2).map(|c| (c[0], *c.get(1).unwrap_or(&c[0]))).collect();
    map.unlinks = unlinks.chunks(2).map(|c| (c[0], *c.get(1).unwrap_or(&c[0]))).collect();

    // the map always ends with a one-byte tag: 'x' or 'm' (MapInfo follows)
    let tag = r.u8()?;
    if tag == b'm' {
        return Err(IoError::Unsupported("MapInfo data in .graph files is not supported".into()));
    }
    map.reindex();
    Ok(map)
}

fn read_segconn_map(r: &mut Reader) -> Result<Vec<(i8, usize, f64)>> {
    let n = r.u32()? as usize;
    if n > r.remaining() / 12 {
        return Err(IoError::Parse("bad segment connection count".into()));
    }
    let mut out = Vec::with_capacity(n);
    for _ in 0..n {
        let dir = r.u8()? as i8;
        r.skip(3)?; // char padding + short padding
        let reference = r.i32()?;
        let weight = r.f32()?;
        out.push((dir, reference as usize, weight as f64));
    }
    Ok(out)
}


// ------------------------------------------------------------------ writing

fn push_u32(out: &mut Vec<u8>, v: u32) {
    out.extend_from_slice(&v.to_le_bytes());
}

fn push_i32(out: &mut Vec<u8>, v: i32) {
    out.extend_from_slice(&v.to_le_bytes());
}

fn push_i64(out: &mut Vec<u8>, v: i64) {
    out.extend_from_slice(&v.to_le_bytes());
}

fn push_f32(out: &mut Vec<u8>, v: f32) {
    out.extend_from_slice(&v.to_le_bytes());
}

fn push_f64(out: &mut Vec<u8>, v: f64) {
    out.extend_from_slice(&v.to_le_bytes());
}

fn push_string(out: &mut Vec<u8>, s: &str) {
    push_i32(out, s.len() as i32);
    out.extend_from_slice(s.as_bytes());
}

fn push_region(out: &mut Vec<u8>, r: &Region) {
    push_f64(out, r.bottom_left.x);
    push_f64(out, r.bottom_left.y);
    push_f64(out, r.top_right.x);
    push_f64(out, r.top_right.y);
}

fn map_type_to_i32(map_type: MapType) -> i32 {
    match map_type {
        MapType::Drawing => 0x01,
        MapType::Data => 0x02,
        MapType::PointMap => 0x04,
        MapType::Convex => 0x08,
        MapType::AllLine => 0x10,
        MapType::Axial => 0x20,
        MapType::Segment => 0x40,
        MapType::Pesh => 0x80,
        MapType::Empty => 0,
    }
}

fn shape_kind_to_u8(kind: ShapeKind) -> u8 {
    match kind {
        ShapeKind::Point => 0x01,
        ShapeKind::Line => 0x02,
        ShapeKind::PolyLine => 0x04,
        ShapeKind::Poly => 0x44,
    }
}

fn write_shape(out: &mut Vec<u8>, key: i32, shape: &SalaShape) {
    push_i32(out, key);
    out.push(shape_kind_to_u8(shape.kind));
    let (a, b) = if shape.is_line() {
        let line = shape.get_line();
        (line.a, line.b)
    } else {
        (Point2f::default(), Point2f::default())
    };
    push_f64(out, a.x);
    push_f64(out, a.y);
    push_f64(out, b.x);
    push_f64(out, b.y);
    out.push(1); // the y order is already normalised
    out.extend_from_slice(&[0u8; 7]);
    let centre = if shape.is_point() {
        shape.points.first().copied().unwrap_or_default()
    } else {
        Point2f::default()
    };
    push_f64(out, centre.x);
    push_f64(out, centre.y);
    push_f64(out, 0.0); // area
    push_f64(out, 0.0); // perimeter
    push_u32(out, shape.points.len() as u32);
    for p in &shape.points {
        push_f64(out, p.x);
        push_f64(out, p.y);
    }
}

fn write_shape_map(out: &mut Vec<u8>, map: &ShapeMap) {
    push_string(out, &map.name);
    push_i32(out, map_type_to_i32(map.map_type));
    out.push(1); // shown
    out.push(1); // editable
    push_region(out, &map.region);
    push_i32(out, 0); // rows
    push_i32(out, 0); // cols
    push_i32(out, 0); // obj ref
    push_i32(out, 0); // deprecated

    push_i32(out, map.shapes.len() as i32);
    for (key, shape) in &map.shapes {
        write_shape(out, *key, shape);
    }

    push_i32(out, 0); // legacy object list

    // ---- attribute table -------------------------------------------------
    push_i64(out, 0); // layer key
    push_i64(out, 0); // visible layers
    push_i32(out, 0); // no named layers
    push_i32(out, map.attributes.column_count() as i32);
    for i in 0..map.attributes.column_count() {
        let stats = map.attributes.stats(i);
        push_string(out, map.attributes.column_name(i));
        push_f32(out, stats.min as f32);
        push_f32(out, stats.max as f32);
        push_f64(out, 0.0); // total, unused by the reader
        push_i32(out, 0); // physical layer
        out.push(0); // hidden
        out.push(0); // locked
        out.extend_from_slice(&[0u8; 12]); // display params
        push_string(out, ""); // formula
    }
    // one row per shape that carries data
    let mut rows: Vec<(i32, Vec<f32>)> = Vec::new();
    for key in map.shapes.keys() {
        let mut values = Vec::with_capacity(map.attributes.column_count());
        let mut any = false;
        for i in 0..map.attributes.column_count() {
            let value = map.attributes.get(*key, i);
            if value.is_none() {
                values.push(0.0);
            } else {
                any = true;
                values.push(value.as_f64() as f32);
            }
        }
        if any {
            rows.push((*key, values));
        }
    }
    push_i32(out, rows.len() as i32);
    for (key, values) in &rows {
        push_i32(out, *key);
        push_i64(out, 0); // layer
        push_u32(out, values.len() as u32);
        for v in values {
            push_f32(out, *v);
        }
    }
    out.extend_from_slice(&[0u8; 12]); // display params of the key column
    push_i32(out, 0); // displayed attribute

    // ---- connectors ------------------------------------------------------
    push_i32(out, map.connectors.len() as i32);
    for connector in &map.connectors {
        push_u32(out, connector.connections.len() as u32);
        for c in &connector.connections {
            push_i32(out, *c as i32);
        }
        push_i32(out, connector.ss_weight as i32);
        write_segconns(out, &connector.forward_segconns);
        write_segconns(out, &connector.back_segconns);
    }

    push_u32(out, (map.links.len() * 2) as u32);
    for (a, b) in &map.links {
        push_i32(out, *a);
        push_i32(out, *b);
    }
    push_u32(out, (map.unlinks.len() * 2) as u32);
    for (a, b) in &map.unlinks {
        push_i32(out, *a);
        push_i32(out, *b);
    }

    out.push(b'x'); // end of the map
}

fn write_segconns(out: &mut Vec<u8>, conns: &[(i8, usize, f64)]) {
    push_u32(out, conns.len() as u32);
    for (dir, reference, weight) in conns {
        out.push(*dir as u8);
        out.extend_from_slice(&[0u8; 3]);
        push_i32(out, *reference as i32);
        push_f32(out, *weight as f32);
    }
}

/// Write a .graph file. The layout mirrors what [`read_graph`] parses, so a
/// file this writes can be read back, and follows version 440 as used by
/// current depthmapX.
pub fn write_graph(path: &str, doc: &GraphDocument) -> Result<()> {
    let mut out: Vec<u8> = Vec::new();
    out.extend_from_slice(b"grf");
    push_i32(&mut out, if doc.version > 0 { doc.version } else { 440 });
    push_i32(&mut out, doc.state);
    push_i32(&mut out, 0); // view class
    out.push(1); // show grid
    out.push(0); // show text

    // ---- properties ------------------------------------------------------
    out.push(b'x');
    for key in ["person", "organisation", "date", "program", "title", "location", "description"] {
        let value = doc.properties.get(key).cloned().unwrap_or_default();
        push_string(&mut out, &value);
    }

    // ---- drawing layers --------------------------------------------------
    out.push(b'l');
    let mut whole = Region::default();
    let mut first = true;
    for lines in doc.drawing_layers.values() {
        for line in lines {
            let r = line.region();
            whole = if first { r } else { whole.union(&r) };
            first = false;
        }
    }
    push_string(&mut out, "Space Pixel File");
    push_region(&mut out, &whole);
    push_i32(&mut out, doc.drawing_layers.len() as i32);
    for (name, lines) in &doc.drawing_layers {
        push_string(&mut out, name);
        let mut layer_region = Region::default();
        let mut layer_first = true;
        for line in lines {
            let r = line.region();
            layer_region = if layer_first { r } else { layer_region.union(&r) };
            layer_first = false;
        }
        push_region(&mut out, &layer_region);
        push_i32(&mut out, 1); // one shape map per file
        let mut map = ShapeMap::new(name, MapType::Drawing);
        map.region = layer_region;
        for line in lines {
            map.make_line_shape(*line);
        }
        write_shape_map(&mut out, &map);
    }

    // ---- processed / angular section tags --------------------------------
    // these sections carry no payload: the reader moves straight to the next
    // tag, so writing a flag byte here would swallow the shape graph section
    out.push(b'g');
    out.push(b'a');

    // ---- shape graphs ----------------------------------------------------
    out.push(b'x');
    push_u32(&mut out, 0); // displayed map index
    push_u32(&mut out, doc.shape_graphs.len() as u32);
    for map in &doc.shape_graphs {
        push_i32(&mut out, 0); // key vertex count
        push_i32(&mut out, 0); // key vertex sets
        write_shape_map(&mut out, map);
    }
    // the all-line map placeholders depthmapX writes after the graphs
    push_u32(&mut out, 0);
    push_u32(&mut out, 0);

    std::fs::write(path, &out).map_err(|e| IoError::Io(e))
}
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_large_drawing_layer_round_trips() {
        let dir = std::env::temp_dir().join("dmx-graph-test");
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("large.graph");

        let mut map = ShapeMap::new("plan", MapType::Drawing);
        let mut lines = Vec::new();
        for i in 0..600 {
            let x = i as f64;
            map.make_line_shape(Line::from_xy(x, 0.0, x, 10.0));
            lines.push(Line::from_xy(x, 0.0, x, 10.0));
        }
        let mut doc = GraphDocument { version: 440, ..Default::default() };
        doc.drawing_layers.insert("plan".into(), lines);
        doc.shape_graphs.push(map.clone());
        write_graph(path.to_str().unwrap(), &doc).unwrap();

        let back = read_graph(path.to_str().unwrap()).unwrap();
        assert_eq!(back.shape_graphs.len(), 1, "shape graph lost");
        assert_eq!(back.shape_graphs[0].shape_count(), 600);
        assert_eq!(back.drawing_layers.get("plan").map(|v| v.len()), Some(600));
    }

    #[test]
    fn a_graph_round_trips_through_the_writer() {
        let dir = std::env::temp_dir().join("dmx-graph-test");
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("roundtrip.graph");

        let mut map = ShapeMap::new("Axial Map", MapType::Axial);
        map.make_line_shape(Line::from_xy(0.0, 0.0, 10.0, 5.0));
        map.make_line_shape(Line::from_xy(10.0, 5.0, 20.0, 0.0));
        let column = map.attributes.insert_or_reset_column("Connectivity");
        for (i, key) in map.shapes.keys().copied().enumerate() {
            map.attributes.set(key, column, Value::Float((i + 1) as f32));
        }

        let mut doc = GraphDocument { version: 440, ..Default::default() };
        doc.properties.insert("program".into(), "dmx".into());
        doc.drawing_layers
            .insert("walls".into(), vec![Line::from_xy(0.0, 0.0, 4.0, 0.0)]);
        doc.shape_graphs.push(map.clone());
        write_graph(path.to_str().unwrap(), &doc).unwrap();

        let back = read_graph(path.to_str().unwrap()).unwrap();
        assert_eq!(back.version, 440);
        assert_eq!(back.properties.get("program").map(|s| s.as_str()), Some("dmx"));
        assert_eq!(back.shape_graphs.len(), 1);
        assert_eq!(back.drawing_layers.get("walls").map(|v| v.len()), Some(1));

        let graph = &back.shape_graphs[0];
        assert_eq!(graph.shape_count(), map.shape_count());
        assert_eq!(graph.map_type, MapType::Axial);
        let column = graph.attributes.column_index("Connectivity").expect("column survives");
        let key = *graph.shapes.keys().next().unwrap();
        assert!((graph.attributes.get_f64(key, column) - 1.0).abs() < 1e-6);
    }
}

fn read_attribute_table(r: &mut Reader, map: &mut ShapeMap) -> Result<()> {
    // LayerManager: key, visible layers, count, then (key, name) pairs
    let _layer_key = r.i64()?;
    let _visible = r.i64()?;
    let layers = r.i32()?.max(0);
    for _ in 0..layers {
        let _key = r.i64()?;
        let _name = r.string()?;
    }

    let col_count = r.i32()?.max(0);
    let mut columns = Vec::with_capacity(col_count as usize);
    for _ in 0..col_count {
        let name = r.string()?;
        let _min = r.f32()?;
        let _max = r.f32()?;
        let _total = r.f64()?;
        let _physical = r.i32()?;
        let _hidden = r.bool()?;
        let locked = r.bool()?;
        r.skip(12)?; // DisplayParams: float blue, float red, int colorscale
        let _formula = r.string()?;
        let index = map.attributes.insert_or_reset_column(&name);
        if locked {
            let _ = index;
        }
        columns.push(name);
    }

    let row_count = r.i32()?.max(0);
    for _ in 0..row_count {
        let key = r.i32()?;
        let _layer = r.i64()?;
        let values = r.vector_f32()?;
        map.attributes.add_row(key);
        for (i, v) in values.iter().enumerate() {
            map.attributes.set(key, i, Value::Float(*v));
        }
    }
    r.skip(12)?; // DisplayParams of the key column
    Ok(())
}
