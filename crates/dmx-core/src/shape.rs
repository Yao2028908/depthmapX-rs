//! Shape maps, ported from salalib ShapeMap / SalaShape.
//!
//! A shape map holds points, lines, polylines and polygons keyed by a shape
//! reference, plus the attribute table that travels with them.  When a map is a
//! graph (axial, segment, convex...) it also holds a packed connector list that
//! is index-aligned with the shapes in reference order.

use std::collections::{BTreeMap, HashMap};

use crate::attr::{AttributeTable, Value};
use crate::geom::{
    intersect_line, intersect_region, point_in_poly, poly_area, poly_centroid, poly_perimeter, Line, Point2f, Region,
    TOLERANCE_B,
};

/// The kind of geometry stored by a shape.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ShapeKind {
    Point,
    Line,
    Poly,
    PolyLine,
}

/// Map types, matching ShapeMap::m_map_type numeric values in the C++ code.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MapType {
    Empty,
    Drawing,
    Data,
    PointMap,
    Convex,
    AllLine,
    Axial,
    Segment,
    Pesh,
}

impl MapType {
    pub fn is_line_graph(self) -> bool {
        matches!(self, MapType::Axial | MapType::Segment | MapType::AllLine)
    }

    pub fn is_axial(self) -> bool {
        matches!(self, MapType::Axial | MapType::AllLine)
    }

    pub fn is_segment(self) -> bool {
        matches!(self, MapType::Segment)
    }
}

/// A single shape: a point, a straight line, a polyline or a closed polygon.
#[derive(Clone, Debug)]
pub struct SalaShape {
    pub kind: ShapeKind,
    pub points: Vec<Point2f>,
}

impl SalaShape {
    pub fn point(p: Point2f) -> Self {
        SalaShape { kind: ShapeKind::Point, points: vec![p] }
    }

    pub fn line(l: Line) -> Self {
        SalaShape { kind: ShapeKind::Line, points: vec![l.a, l.b] }
    }

    pub fn poly(points: Vec<Point2f>, open: bool) -> Self {
        SalaShape { kind: if open { ShapeKind::PolyLine } else { ShapeKind::Poly }, points }
    }

    pub fn is_point(&self) -> bool {
        self.kind == ShapeKind::Point
    }

    pub fn is_line(&self) -> bool {
        self.kind == ShapeKind::Line
    }

    pub fn is_poly(&self) -> bool {
        self.kind == ShapeKind::Poly
    }

    pub fn is_poly_line(&self) -> bool {
        self.kind == ShapeKind::PolyLine
    }

    pub fn get_line(&self) -> Line {
        match (self.points.first(), self.points.get(1)) {
            (Some(a), Some(b)) => Line::new(*a, *b),
            (Some(a), None) => Line::new(*a, *a),
            _ => Line::default(),
        }
    }

    pub fn get_point(&self) -> Point2f {
        self.points.first().copied().unwrap_or_default()
    }

    pub fn get_length(&self) -> f64 {
        match self.kind {
            ShapeKind::Point => 0.0,
            ShapeKind::Line => self.get_line().length(),
            _ => crate::geom::poly_perimeter(&self.points, false),
        }
    }

    pub fn get_area(&self) -> f64 {
        if self.kind == ShapeKind::Poly {
            poly_area(&self.points)
        } else {
            0.0
        }
    }

    pub fn get_perimeter(&self) -> f64 {
        if self.kind == ShapeKind::Poly {
            poly_perimeter(&self.points, true)
        } else {
            0.0
        }
    }

    pub fn centroid(&self) -> Point2f {
        match self.kind {
            ShapeKind::Point | ShapeKind::Line => {
                if self.points.is_empty() {
                    Point2f::default()
                } else if self.points.len() == 1 {
                    self.points[0]
                } else {
                    Line::new(self.points[0], self.points[1]).midpoint()
                }
            }
            _ => poly_centroid(&self.points),
        }
    }

    pub fn region(&self) -> Region {
        let mut r = Region::default();
        let mut first = true;
        for p in &self.points {
            if first {
                r.bottom_left = *p;
                r.top_right = *p;
                first = false;
            } else {
                r.expand(*p);
            }
        }
        r
    }

    pub fn contains_point(&self, p: Point2f) -> bool {
        match self.kind {
            ShapeKind::Point => self.points[0].dist(&p) < 1e-9,
            ShapeKind::Line => crate::geom::dist_point_line(p, &self.get_line()) < 1e-9,
            ShapeKind::Poly => point_in_poly(p, &self.points),
            ShapeKind::PolyLine => {
                for i in 1..self.points.len() {
                    if crate::geom::dist_point_line(p, &Line::new(self.points[i - 1], self.points[i])) < 1e-9 {
                        return true;
                    }
                }
                false
            }
        }
    }
}

/// Graph connector for one shape (index aligned with shape reference order).
#[derive(Clone, Debug, Default)]
pub struct Connector {
    /// Neighbour indices (positions in the packed shape order, not shape refs).
    pub connections: Vec<usize>,
    /// Edge weights, parallel to connections (segment maps: angular weight,
    /// topological steps or metric length).
    pub weights: Vec<f64>,
    /// Directed segment connections leaving the forward end: (entry dir, segment, weight).
    pub forward_segconns: Vec<(i8, usize, f64)>,
    /// Directed segment connections leaving the backward end.
    pub back_segconns: Vec<(i8, usize, f64)>,
    /// Segment weight (segment length) - segment maps only.
    pub ss_weight: f32,
    /// Direction flag used by segment maps.
    pub direction: i8,
    /// Forward / backward markers for segment maps.
    pub forward: bool,
    pub backward: bool,
}

/// A uniform grid over line bounding boxes: answers "which lines might cross
/// this one" without walking them all.
struct LineIndex {
    cell: f64,
    min_x: f64,
    min_y: f64,
    cols: i64,
    rows: i64,
    buckets: Vec<Vec<u32>>,
}

impl LineIndex {
    fn build(boxes: &[Region], lengths: &[f64], extent: f64) -> LineIndex {
        // cell size from the typical line, so a floor plan and a city both work
        let mut sample: Vec<f64> = lengths.iter().copied().filter(|l| *l > 0.0).collect();
        sample.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let median = if sample.is_empty() { extent / 64.0 } else { sample[sample.len() / 2] };
        let cell = median.max(extent / 512.0).max(1e-9);

        let mut min_x = f64::INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        for b in boxes {
            min_x = min_x.min(b.bottom_left.x);
            min_y = min_y.min(b.bottom_left.y);
            max_x = max_x.max(b.top_right.x);
            max_y = max_y.max(b.top_right.y);
        }
        if !min_x.is_finite() {
            min_x = 0.0;
            min_y = 0.0;
            max_x = extent;
            max_y = extent;
        }
        let cols = (((max_x - min_x) / cell).floor() as i64 + 1).clamp(1, 1024);
        let rows = (((max_y - min_y) / cell).floor() as i64 + 1).clamp(1, 1024);
        let mut index = LineIndex {
            cell,
            min_x,
            min_y,
            cols,
            rows,
            buckets: vec![Vec::new(); (cols * rows) as usize],
        };
        for (i, b) in boxes.iter().enumerate() {
            index.insert(b, i as u32);
        }
        index
    }

    fn range(&self, b: &Region) -> (i64, i64, i64, i64) {
        let x0 = (((b.bottom_left.x - self.min_x) / self.cell).floor() as i64).clamp(0, self.cols - 1);
        let x1 = (((b.top_right.x - self.min_x) / self.cell).floor() as i64).clamp(0, self.cols - 1);
        let y0 = (((b.bottom_left.y - self.min_y) / self.cell).floor() as i64).clamp(0, self.rows - 1);
        let y1 = (((b.top_right.y - self.min_y) / self.cell).floor() as i64).clamp(0, self.rows - 1);
        (x0, x1, y0, y1)
    }

    fn insert(&mut self, b: &Region, value: u32) {
        let (x0, x1, y0, y1) = self.range(b);
        for y in y0..=y1 {
            for x in x0..=x1 {
                self.buckets[(y * self.cols + x) as usize].push(value);
            }
        }
    }

    fn for_each_candidate<F: FnMut(u32)>(&self, b: &Region, mut visit: F) {
        let (x0, x1, y0, y1) = self.range(b);
        for y in y0..=y1 {
            for x in x0..=x1 {
                for &value in &self.buckets[(y * self.cols + x) as usize] {
                    visit(value);
                }
            }
        }
    }
}

/// A shape map, optionally a graph.
#[derive(Clone, Debug)]
pub struct ShapeMap {
    pub name: String,
    pub map_type: MapType,
    pub has_graph: bool,
    pub shapes: BTreeMap<i32, SalaShape>,
    pub attributes: AttributeTable,
    pub region: Region,
    pub connectors: Vec<Connector>,
    /// Explicit links between shapes (ref, ref).
    pub links: Vec<(i32, i32)>,
    /// Explicit unlinks between shapes (ref, ref).
    pub unlinks: Vec<(i32, i32)>,
    next_ref: i32,
    ref_to_index: HashMap<i32, usize>,
}

impl ShapeMap {
    pub fn new(name: &str, map_type: MapType) -> Self {
        ShapeMap {
            name: name.to_string(),
            map_type,
            has_graph: map_type.is_line_graph(),
            shapes: BTreeMap::new(),
            attributes: AttributeTable::new(),
            region: Region::default(),
            connectors: Vec::new(),
            links: Vec::new(),
            unlinks: Vec::new(),
            next_ref: 0,
            ref_to_index: HashMap::new(),
        }
    }

    pub fn shape_count(&self) -> usize {
        self.shapes.len()
    }

    pub fn refs(&self) -> Vec<i32> {
        self.shapes.keys().copied().collect()
    }

    pub fn index_of_ref(&self, key: i32) -> Option<usize> {
        self.ref_to_index.get(&key).copied()
    }

    pub fn ref_at_index(&self, index: usize) -> Option<i32> {
        self.shapes.keys().nth(index).copied()
    }

    pub fn shape(&self, key: i32) -> Option<&SalaShape> {
        self.shapes.get(&key)
    }

    pub fn lines(&self) -> impl Iterator<Item = (i32, Line)> + '_ {
        self.shapes.iter().filter(|(_, s)| s.is_line()).map(|(k, s)| (*k, s.get_line()))
    }

    fn insert_shape(&mut self, shape: SalaShape) -> i32 {
        let key = self.next_ref;
        self.next_ref += 1;
        self.region = if self.shapes.is_empty() {
            shape.region()
        } else {
            self.region.union(&shape.region())
        };
        self.ref_to_index.insert(key, self.shapes.len());
        self.shapes.insert(key, shape);
        self.attributes.add_row(key);
        // keep connectors index-aligned
        while self.connectors.len() < self.shapes.len() {
            self.connectors.push(Connector::default());
        }
        key
    }

    pub fn make_shape(&mut self, shape: SalaShape) -> i32 {
        self.insert_shape(shape)
    }

    /// Insert a shape with an explicit reference (used when loading .graph
    /// files, where references are stored with the shapes).
    pub fn insert_loaded_shape(&mut self, key: i32, shape: SalaShape) {
        self.next_ref = self.next_ref.max(key + 1);
        self.region = if self.shapes.is_empty() { shape.region() } else { self.region.union(&shape.region()) };
        self.ref_to_index.insert(key, self.shapes.len());
        self.shapes.insert(key, shape);
        while self.connectors.len() < self.shapes.len() {
            self.connectors.push(Connector::default());
        }
        self.reindex();
    }

    pub fn make_line_shape(&mut self, line: Line) -> i32 {
        self.insert_shape(SalaShape::line(line))
    }

    pub fn make_point_shape(&mut self, point: Point2f) -> i32 {
        self.insert_shape(SalaShape::point(point))
    }

    pub fn make_poly_shape(&mut self, points: Vec<Point2f>, open: bool) -> i32 {
        self.insert_shape(SalaShape::poly(points, open))
    }

    /// The connection tolerance used by depthmapX: relative to the map extent.
    pub fn connection_tolerance(&self) -> f64 {
        TOLERANCE_B * self.region.width().max(self.region.height())
    }

    /// Port of ShapeMap::getLineConnections.  Returns packed indices, self
    /// excluded, ordered ascending (insert_sorted in the original).
    pub fn get_line_connections(&self, lineref: i32, tolerance: f64) -> Vec<usize> {
        let mut connections = Vec::new();
        let self_shape = match self.shapes.get(&lineref) {
            Some(s) => s,
            None => return connections,
        };
        if !self_shape.is_line() {
            return connections;
        }
        let l = self_shape.get_line();
        for (key, shape) in &self.shapes {
            if *key == lineref || !shape.is_line() {
                continue;
            }
            let line = shape.get_line();
            let tol = line.length() * tolerance;
            if intersect_region(&line, &l, tol) && intersect_line(&line, &l, tol) {
                if let Some(idx) = self.index_of_ref(*key) {
                    connections.push(idx);
                }
            }
        }
        connections.sort_unstable();
        connections.dedup();
        connections
    }

    /// Port of ShapeGraph::makeConnections: builds connectors and writes the
    /// Connectivity and Line Length columns.
    ///
    /// depthmapX answers each line with a spatial index; testing every pair in
    /// turn is quadratic and made a 40k line drawing take eleven seconds, so
    /// the same index is built here: a line is only tested against the lines
    /// whose boxes share a grid cell with it.
    pub fn make_connections(&mut self) {
        self.connectors.clear();
        self.links.clear();
        self.unlinks.clear();
        let conn_col = self.attributes.insert_or_reset_locked_column("Connectivity");
        let leng_col = self.attributes.insert_or_reset_locked_column("Line Length");
        let tolerance = self.connection_tolerance();
        let keys: Vec<i32> = self.shapes.keys().copied().collect();

        // everything the inner loop needs, copied out of the map so the index
        // and the candidate test do not fight over the borrow
        let lines: Vec<Line> = keys.iter().map(|k| self.shapes[k].get_line()).collect();
        let lengths: Vec<f64> = lines.iter().map(|l| l.length()).collect();
        let mut boxes: Vec<Region> = Vec::with_capacity(lines.len());
        for (i, line) in lines.iter().enumerate() {
            let grow = lengths[i] * tolerance;
            boxes.push(line.region().grow(grow));
        }

        let extent = self.region.width().max(self.region.height()).max(1e-9);
        let index = LineIndex::build(&boxes, &lengths, extent);
        if std::env::var_os("DMX_DEBUG_INDEX").is_some() {
            eprintln!(
                "index: n={} extent={:.3} cell={:.4} grid={}x{} inserts={}",
                lines.len(),
                extent,
                index.cell,
                index.cols,
                index.rows,
                index.buckets.iter().map(|b| b.len()).sum::<usize>()
            );
        }
        let mut seen = vec![0u32; lines.len()];
        let mut stamp = 0u32;

        for (i, key) in keys.iter().enumerate() {
            stamp += 1;
            let mut connections: Vec<usize> = Vec::new();
            index.for_each_candidate(&boxes[i], |j| {
                let j = j as usize;
                if j == i || seen[j] == stamp {
                    return;
                }
                seen[j] = stamp;
                let tol_j = lengths[j] * tolerance;
                if intersect_region(&lines[j], &lines[i], tol_j)
                    && intersect_line(&lines[j], &lines[i], tol_j)
                {
                    connections.push(j);
                }
            });
            connections.sort_unstable();
            connections.dedup();

            let mut connector = Connector::default();
            connector.connections = connections;
            let len = lengths[i];
            self.connectors.push(connector);
            self.attributes.set(*key, conn_col, Value::Float(self.connectors[i].connections.len() as f32));
            self.attributes.set(*key, leng_col, Value::Float(len as f32));
        }
        debug_assert_eq!(self.connectors.len(), self.shapes.len());
    }

    /// Connectivity of a packed index (number of connections).
    pub fn connectivity(&self, index: usize) -> usize {
        self.connectors.get(index).map(|c| c.connections.len()).unwrap_or(0)
    }

    /// Control value for a packed index (Hillier & Hanson).
    pub fn control(&self, index: usize) -> f64 {
        let mut control = 0.0;
        if let Some(conn) = self.connectors.get(index) {
            for &n in &conn.connections {
                let size = self.connectors.get(n).map(|c| c.connections.len()).unwrap_or(0);
                if size > 0 {
                    control += 1.0 / size as f64;
                }
            }
        }
        control
    }

    /// Controllability: connections / (size of two-step neighbourhood - 1).
    pub fn controllability(&self, index: usize) -> Option<f64> {
        let conn = self.connectors.get(index)?;
        if conn.connections.is_empty() {
            return None;
        }
        let mut hood: Vec<usize> = Vec::new();
        for &n in &conn.connections {
            if !hood.contains(&n) {
                hood.push(n);
            }
            if let Some(c) = self.connectors.get(n) {
                for &m in &c.connections {
                    if !hood.contains(&m) {
                        hood.push(m);
                    }
                }
            }
        }
        let denom = hood.len().saturating_sub(1);
        if denom == 0 {
            None
        } else {
            Some(conn.connections.len() as f64 / denom as f64)
        }
    }

    /// Build connections for arbitrary shapes (points/polygons), writing
    /// Connectivity only (ShapeMap::makeShapeConnections).
    pub fn make_shape_connections(&mut self) {
        self.connectors.clear();
        self.links.clear();
        self.unlinks.clear();
        let conn_col = self.attributes.insert_or_reset_locked_column("Connectivity");
        let tol = self.connection_tolerance();
        let keys: Vec<i32> = self.shapes.keys().copied().collect();
        for key in keys {
            let shape = self.shapes[&key].clone();
            let mut hits: Vec<usize> = Vec::new();
            for (other_key, other) in &self.shapes {
                if *other_key == key {
                    continue;
                }
                let hit = match shape.kind {
                    ShapeKind::Point => other.contains_point(shape.get_point()),
                    _ => other.region().intersects(&shape.region(), tol)
                        && self.shape_intersects(&shape, other, tol),
                };
                if hit {
                    if let Some(i) = self.index_of_ref(*other_key) {
                        hits.push(i);
                    }
                }
            }
            hits.sort_unstable();
            hits.dedup();
            self.attributes.set(key, conn_col, Value::Float(hits.len() as f32));
            self.connectors.push(Connector { connections: hits, ..Default::default() });
        }
    }

    fn shape_intersects(&self, a: &SalaShape, b: &SalaShape, tol: f64) -> bool {
        match (&a.kind, &b.kind) {
            (ShapeKind::Line, ShapeKind::Line) => {
                intersect_region(&a.get_line(), &b.get_line(), tol)
                    && intersect_line(&a.get_line(), &b.get_line(), tol)
            }
            (ShapeKind::Poly, _) => crate::geom::line_intersects_poly(&b.get_line(), &a.points)
                || b.points.iter().any(|p| point_in_poly(*p, &a.points)),
            (_, ShapeKind::Poly) => crate::geom::line_intersects_poly(&a.get_line(), &b.points)
                || a.points.iter().any(|p| point_in_poly(*p, &b.points)),
            _ => false,
        }
    }

    /// Unlink two shapes (their connection is removed).
    pub fn unlink_shapes(&mut self, a: i32, b: i32) {
        self.unlinks.push((a, b));
        if let (Some(ia), Some(ib)) = (self.index_of_ref(a), self.index_of_ref(b)) {
            if ia < self.connectors.len() {
                self.connectors[ia].connections.retain(|n| *n != ib);
            }
            if ib < self.connectors.len() {
                self.connectors[ib].connections.retain(|n| *n != ia);
            }
        }
    }

    /// Link two shapes (their connection is added).
    pub fn link_shapes(&mut self, a: i32, b: i32) {
        self.links.push((a, b));
        if let (Some(ia), Some(ib)) = (self.index_of_ref(a), self.index_of_ref(b)) {
            if ia < self.connectors.len() && !self.connectors[ia].connections.contains(&ib) {
                self.connectors[ia].connections.push(ib);
                self.connectors[ia].connections.sort_unstable();
            }
            if ib < self.connectors.len() && !self.connectors[ib].connections.contains(&ia) {
                self.connectors[ib].connections.push(ia);
                self.connectors[ib].connections.sort_unstable();
            }
        }
    }

    /// Total line length of the map (segments with length zero excluded).
    pub fn total_length(&self) -> f64 {
        self.shapes.values().filter(|s| s.is_line()).map(|s| s.get_length()).sum()
    }

    /// Rebuild the reference-to-index cache (after removal or bulk edits).
    pub fn reindex(&mut self) {
        self.ref_to_index.clear();
        for (i, key) in self.shapes.keys().enumerate() {
            self.ref_to_index.insert(*key, i);
        }
        while self.connectors.len() < self.shapes.len() {
            self.connectors.push(Connector::default());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cross_map() -> ShapeMap {
        let mut m = ShapeMap::new("test", MapType::Axial);
        m.make_line_shape(Line::from_xy(0.0, 0.0, 3.0, 0.0));
        m.make_line_shape(Line::from_xy(1.0, -1.0, 1.0, 1.0));
        m.make_line_shape(Line::from_xy(2.0, -1.0, 2.0, 2.0));
        m
    }

    #[test]
    fn connectivity_counts_crossings_without_self() {
        let mut m = cross_map();
        m.make_connections();
        assert_eq!(m.connectivity(0), 2);
        assert_eq!(m.connectivity(1), 1);
        assert_eq!(m.connectivity(2), 1);
        assert_eq!(m.attributes.get_f64(0, 0), 2.0);
    }

    #[test]
    fn non_touching_lines_are_not_connected() {
        let mut m = ShapeMap::new("test", MapType::Axial);
        m.make_line_shape(Line::from_xy(0.0, 0.0, 1.0, 0.0));
        m.make_line_shape(Line::from_xy(0.0, 1.0, 1.0, 1.0));
        m.make_connections();
        assert_eq!(m.connectivity(0), 0);
        assert_eq!(m.connectivity(1), 0);
    }

    #[test]
    fn control_uses_neighbour_degrees() {
        let mut m = cross_map();
        m.make_connections();
        // node 0 has two neighbours of degree 1 -> 1/1 + 1/1 = 2.0
        assert!((m.control(0) - 2.0).abs() < 1e-12);
    }
}
