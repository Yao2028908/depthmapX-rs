//! Isovist generation.
//!
//! The C++ implementation (salalib/isovist.cpp) sweeps lines front-to-back in
//! BSP order, subtracting angular spans from the set of open gaps. This port
//! computes the same visibility polygon with an angular sweep over the critical
//! directions (line endpoints): between two consecutive critical angles the
//! nearest wall cannot change, so one ray per interval determines the boundary
//! segment, and a silhouette jump between neighbouring intervals produces the
//! occlusion edge.
//!
//! The derived metrics (area, perimeter, occlusivity, radials, drift,
//! compactness) match the depthmapX definitions.

use crate::attr::AttributeTable;
use crate::attr::Value;
use crate::geom::{normalise_angle, poly_perimeter, Line, Point2f, Region};

/// A computed isovist.
#[derive(Clone, Debug, Default)]
pub struct Isovist {
    pub centre: Point2f,
    pub polygon: Vec<Point2f>,
    pub perimeter: f64,
    pub occluded_perimeter: f64,
    pub area: f64,
    pub min_radial: f64,
    pub max_radial: f64,
    pub drift_angle: f64,
    pub drift_magnitude: f64,
    pub compactness: f64,
    /// Occlusion (shadow) edges: consecutive polygon vertices that do not share a wall.
    pub occlusion_edges: Vec<(Point2f, Point2f)>,
}

fn ray_line_hit(centre: Point2f, angle: f64, line: &Line) -> Option<(Point2f, f64)> {
    let d = Point2f::new(angle.cos(), angle.sin());
    let v = line.vector();
    let denom = d.x * v.y - d.y * v.x;
    if denom.abs() < 1e-14 {
        return None;
    }
    let diff = line.start() - centre;
    let t = (diff.x * v.y - diff.y * v.x) / denom;
    if t < 1e-12 {
        return None;
    }
    let u = if v.x.abs() > v.y.abs() {
        (centre.x + d.x * t - line.start().x) / v.x
    } else {
        (centre.y + d.y * t - line.start().y) / v.y
    };
    if u < -1e-9 || u > 1.0 + 1e-9 {
        return None;
    }
    Some((centre + d * t, t))
}

fn nearest_hit(centre: Point2f, angle: f64, lines: &[Line]) -> Option<(usize, Point2f, f64)> {
    let mut best: Option<(usize, Point2f, f64)> = None;
    for (i, l) in lines.iter().enumerate() {
        if let Some((p, d)) = ray_line_hit(centre, angle, l) {
            if best.map(|(_, _, bd)| d < bd - 1e-12).unwrap_or(true) {
                best = Some((i, p, d));
            }
        }
    }
    best
}

impl Isovist {
    /// Compute the isovist of a point against a set of wall lines.
    ///
    /// The angular arguments are accepted for API compatibility; a full 360
    /// degree isovist is produced when they are equal or span the full circle.
    pub fn new(centre: Point2f, lines: &[Line], _region: Region, startangle: f64, endangle: f64) -> Isovist {
        let full = startangle == endangle
            || (startangle == 0.0 && (endangle - std::f64::consts::TAU).abs() < 1e-12)
            || (startangle > endangle && startangle - endangle < 1e-12);
        let mut iso = Isovist { centre, min_radial: f64::MAX, max_radial: 0.0, ..Default::default() };
        if lines.is_empty() {
            return iso;
        }

        // ---- critical directions: every line endpoint seen from the centre --
        let mut angles: Vec<f64> = Vec::new();
        for l in lines {
            for p in [l.start(), l.end()] {
                let v = p - centre;
                if v.length() > 1e-9 {
                    angles.push(normalise_angle(v.angle()));
                }
            }
        }
        if angles.is_empty() {
            return iso;
        }
        angles.sort_by(|a, b| a.partial_cmp(b).unwrap());
        angles.dedup_by(|a, b| (*a - *b).abs() < 1e-10);
        if !full {
            let a = normalise_angle(startangle.min(endangle));
            let b = normalise_angle(startangle.max(endangle));
            angles.retain(|x| *x >= a - 1e-12 && *x <= b + 1e-12);
            if angles.len() < 2 {
                return iso;
            }
            iso.polygon.push(centre);
        }
        let n = angles.len();

        // ---- nearest wall for each interval between critical directions -----
        let mut interval_line: Vec<usize> = Vec::with_capacity(n);
        let mut interval_point: Vec<Point2f> = Vec::with_capacity(n);
        for i in 0..n {
            let a = angles[i];
            let b = if i + 1 < n { angles[i + 1] } else { angles[0] + std::f64::consts::TAU };
            let mid = normalise_angle((a + b) * 0.5);
            match nearest_hit(centre, mid, lines) {
                Some((li, p, _)) => {
                    interval_line.push(li);
                    interval_point.push(p);
                }
                None => {
                    interval_line.push(usize::MAX);
                    interval_point.push(centre);
                }
            }
        }

        // ---- assemble the polygon ------------------------------------------
        let mut polygon: Vec<Point2f> = Vec::new();
        let mut perimeter = 0.0;
        let mut occluded = 0.0;
        let mut occlusion_edges = Vec::new();

        let push_point = |p: Point2f, polygon: &mut Vec<Point2f>| {
            if polygon.last().map(|q| q.dist(&p) > 1e-9).unwrap_or(true) {
                polygon.push(p);
            }
        };

        for i in 0..n {
            let prev = (i + n - 1) % n;
            let angle = angles[i];
            // an interval with no wall at all (open edge of the drawing) stores
            // usize::MAX, which must not be used as a line index
            let p_prev = if interval_line[prev] == usize::MAX {
                interval_point[prev]
            } else {
                match ray_line_hit(centre, angle, &lines[interval_line[prev]]) {
                    Some((p, _)) => p,
                    None => interval_point[prev],
                }
            };
            let p_curr = if interval_line[i] == usize::MAX {
                p_prev
            } else {
                match ray_line_hit(centre, angle, &lines[interval_line[i]]) {
                    Some((p, _)) => p,
                    None => interval_point[i],
                }
            };
            if interval_line[i] != interval_line[prev] && p_prev.dist(&p_curr) > 1e-9 {
                // silhouette jump: both endpoints belong to the boundary
                push_point(p_prev, &mut polygon);
                push_point(p_curr, &mut polygon);
                occluded += p_prev.dist(&p_curr);
                occlusion_edges.push((p_prev, p_curr));
            } else {
                push_point(p_curr, &mut polygon);
            }
        }

        iso.perimeter = poly_perimeter(&polygon, true);
        iso.occluded_perimeter = occluded;
        iso.polygon = polygon;
        iso.occlusion_edges = occlusion_edges;
        let _ = &mut perimeter;
        iso.compute_derived();
        iso
    }

    fn compute_derived(&mut self) {
        let mut area = 0.0;
        let mut centroid = Point2f::default();
        for i in 0..self.polygon.len() {
            let p1 = self.polygon[i];
            let p2 = self.polygon[(i + 1) % self.polygon.len()];
            let a_i = (p1.x * p2.y - p2.x * p1.y) / 2.0;
            area += a_i;
            centroid.x += (p1.x + p2.x) * a_i / 6.0;
            centroid.y += (p1.y + p2.y) * a_i / 6.0;
            let dpoint = self.centre.dist(&p1);
            let dline = crate::geom::dist_point_line(self.centre, &Line::new(p1, p2));
            if i != 0 {
                self.min_radial = self.min_radial.min(dline);
                self.max_radial = self.max_radial.max(dpoint);
            } else {
                self.max_radial = dpoint;
                self.min_radial = dline;
            }
        }
        if area.abs() > 1e-12 {
            centroid = centroid * (2.0 / area.abs());
        }
        let drift = centroid - self.centre;
        self.drift_magnitude = drift.length();
        self.drift_angle = if self.drift_magnitude > 0.0 {
            drift.normalise().angle().to_degrees()
        } else {
            0.0
        };
        self.area = area.abs();
        if self.perimeter > 0.0 {
            self.compactness = 4.0 * std::f64::consts::PI * self.area / (self.perimeter * self.perimeter);
        }
        if self.min_radial == f64::MAX {
            self.min_radial = 0.0;
        }
    }

    /// Write the standard isovist columns into an attribute table row.
    pub fn set_data(&self, table: &mut AttributeTable, key: i32, simple_version: bool) {
        let set = |table: &mut AttributeTable, name: &str, value: f64| {
            let col = table.get_or_insert_locked_column(name);
            table.set(key, col, Value::Float(value as f32));
        };
        set(table, "Isovist Area", self.area);
        if !simple_version {
            set(table, "Isovist Compactness", self.compactness);
            set(table, "Isovist Drift Angle", self.drift_angle);
            set(table, "Isovist Drift Magnitude", self.drift_magnitude);
            set(table, "Isovist Min Radial", self.min_radial);
            set(table, "Isovist Max Radial", self.max_radial);
            set(table, "Isovist Occlusivity", self.occluded_perimeter);
            set(table, "Isovist Perimeter", self.perimeter);
        }
    }
}

/// Convenience wrapper matching MetaGraph::makeIsovist.
pub fn isovist_from_point(centre: Point2f, lines: &[Line], region: Region) -> Isovist {
    Isovist::new(centre, lines, region, 0.0, 0.0)
}

/// The isovist boundary polygon.
pub fn isovist_polygon(iso: &Isovist) -> Vec<Point2f> {
    iso.polygon.clone()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn l_room() -> Vec<Line> {
        vec![
            Line::from_xy(1.0, 1.0, 1.0, 3.0),
            Line::from_xy(1.0, 3.0, 3.0, 3.0),
            Line::from_xy(3.0, 3.0, 3.0, 2.0),
            Line::from_xy(3.0, 2.0, 2.0, 2.0),
            Line::from_xy(2.0, 2.0, 2.0, 1.0),
            Line::from_xy(2.0, 1.0, 1.0, 1.0),
        ]
    }

    #[test]
    fn l_shaped_room_isovist_area() {
        let region = Region::new(Point2f::new(1.0, 1.0), Point2f::new(3.0, 3.0));
        let iso = Isovist::new(Point2f::new(1.5, 1.5), &l_room(), region, 0.0, 0.0);
        assert!((iso.area - 2.5).abs() < 1e-6, "area = {}", iso.area);
        assert!((iso.perimeter - 7.414213562373095).abs() < 1e-6, "perimeter = {}", iso.perimeter);
        assert!(iso.occluded_perimeter > 0.0);
    }

    #[test]
    fn square_room_centre_isovist() {
        let lines = vec![
            Line::from_xy(0.0, 0.0, 4.0, 0.0),
            Line::from_xy(4.0, 0.0, 4.0, 4.0),
            Line::from_xy(4.0, 4.0, 0.0, 4.0),
            Line::from_xy(0.0, 4.0, 0.0, 0.0),
        ];
        let region = Region::new(Point2f::new(0.0, 0.0), Point2f::new(4.0, 4.0));
        let iso = Isovist::new(Point2f::new(2.0, 2.0), &lines, region, 0.0, 0.0);
        assert!((iso.area - 16.0).abs() < 1e-6, "area = {}", iso.area);
        assert!((iso.perimeter - 16.0).abs() < 1e-6, "perimeter = {}", iso.perimeter);
        assert!(iso.occluded_perimeter < 1e-6);
        assert!((iso.min_radial - 2.0).abs() < 1e-6);
        assert!((iso.max_radial - 8.0f64.sqrt()).abs() < 1e-6);
        // a square has compactness pi/4 (1.0 is a circle)
        assert!((iso.compactness - std::f64::consts::PI / 4.0).abs() < 1e-6);
    }

    #[test]
    fn half_partition_casts_a_shadow() {
        // 2x2 room with a half partition from (1,0) to (1,1); observer at (0.5,0.5)
        let lines = vec![
            Line::from_xy(0.0, 0.0, 2.0, 0.0),
            Line::from_xy(2.0, 0.0, 2.0, 2.0),
            Line::from_xy(2.0, 2.0, 0.0, 2.0),
            Line::from_xy(0.0, 2.0, 0.0, 0.0),
            Line::from_xy(1.0, 0.0, 1.0, 1.0),
        ];
        let region = Region::new(Point2f::new(0.0, 0.0), Point2f::new(2.0, 2.0));
        let iso = Isovist::new(Point2f::new(0.5, 0.5), &lines, region, 0.0, 0.0);
        // left half (2.0) plus the triangle above the shadow line (0.5)
        assert!((iso.area - 2.5).abs() < 1e-6, "area = {}", iso.area);
        assert!((iso.occluded_perimeter - 2.0f64.sqrt()).abs() < 1e-6, "occl = {}", iso.occluded_perimeter);
    }

    #[test]
    fn point_with_a_fully_open_direction_does_not_panic() {
        // nothing blocks the ray straight up, so one interval has no wall and
        // stores usize::MAX; that used to be used as a line index
        let lines = vec![Line::from_xy(0.0, 0.0, 4.0, 0.0)];
        let region = Region::new(Point2f::new(0.0, 0.0), Point2f::new(4.0, 4.0));
        let iso = Isovist::new(Point2f::new(2.0, 1.0), &lines, region, 0.0, 0.0);
        assert!(iso.area.is_finite());
        assert!(iso.perimeter.is_finite());
    }
}
