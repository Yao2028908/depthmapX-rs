//! Polygon tests and angle helpers (genlib p2dpoly + salalib usage).

use super::line::{intersect_line, intersection_point, Line};
use super::point::Point2f;
use super::TOLERANCE_C;

/// Standard ray-casting point-in-polygon test (crossing number).
pub fn point_in_poly(p: Point2f, poly: &[Point2f]) -> bool {
    if poly.len() < 3 {
        return false;
    }
    let mut inside = false;
    let n = poly.len();
    let mut j = n - 1;
    for i in 0..n {
        let pi = poly[i];
        let pj = poly[j];
        if (pi.y > p.y) != (pj.y > p.y) {
            let x_int = (pj.x - pi.x) * (p.y - pi.y) / (pj.y - pi.y) + pi.x;
            if p.x < x_int {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

/// Signed area (positive for counter-clockwise winding).
pub fn poly_area_signed(poly: &[Point2f]) -> f64 {
    if poly.len() < 3 {
        return 0.0;
    }
    let mut area = 0.0;
    let mut j = poly.len() - 1;
    for i in 0..poly.len() {
        area += (poly[j].x * poly[i].y) - (poly[i].x * poly[j].y);
        j = i;
    }
    area * 0.5
}

pub fn poly_area(poly: &[Point2f]) -> f64 {
    poly_area_signed(poly).abs()
}

pub fn poly_perimeter(poly: &[Point2f], closed: bool) -> f64 {
    if poly.len() < 2 {
        return 0.0;
    }
    let mut len = 0.0;
    for i in 1..poly.len() {
        len += poly[i].dist(&poly[i - 1]);
    }
    if closed && poly.len() > 2 {
        len += poly[0].dist(&poly[poly.len() - 1]);
    }
    len
}

pub fn poly_centroid(poly: &[Point2f]) -> Point2f {
    let a = poly_area_signed(poly);
    if a.abs() < 1e-12 {
        if poly.is_empty() {
            return Point2f::default();
        }
        let mut s = Point2f::default();
        for p in poly {
            s = s + *p;
        }
        return s / poly.len() as f64;
    }
    let mut cx = 0.0;
    let mut cy = 0.0;
    let mut j = poly.len() - 1;
    for i in 0..poly.len() {
        let f = poly[j].x * poly[i].y - poly[i].x * poly[j].y;
        cx += (poly[j].x + poly[i].x) * f;
        cy += (poly[j].y + poly[i].y) * f;
        j = i;
    }
    Point2f::new(cx / (6.0 * a), cy / (6.0 * a))
}

/// True when the segment intersects the closed polygon (edges included).
pub fn line_intersects_poly(l: &Line, poly: &[Point2f]) -> bool {
    if poly.len() < 2 {
        return false;
    }
    if point_in_poly(l.start(), poly) || point_in_poly(l.end(), poly) {
        return true;
    }
    let mut j = poly.len() - 1;
    for i in 0..poly.len() {
        let edge = Line::new(poly[j], poly[i]);
        if edge.region().intersects(&l.region(), 0.0) && intersect_line(&edge, l, 0.0) {
            return true;
        }
        j = i;
    }
    false
}

/// Compute the intersection points of a segment with a polygon boundary.
pub fn line_poly_intersections(l: &Line, poly: &[Point2f]) -> Vec<Point2f> {
    let mut hits = Vec::new();
    if poly.len() < 2 {
        return hits;
    }
    let mut j = poly.len() - 1;
    for i in 0..poly.len() {
        let edge = Line::new(poly[j], poly[i]);
        if edge.region().intersects(&l.region(), 0.0) && intersect_line(&edge, l, 0.0) {
            let p = intersection_point(&edge, l, super::TOLERANCE_A);
            if !hits.iter().any(|q: &Point2f| q.dist(&p) < TOLERANCE_C) {
                hits.push(p);
            }
        }
        j = i;
    }
    hits
}

/// Normalise an angle in radians into 0..2*PI.
pub fn normalise_angle(mut a: f64) -> f64 {
    let two_pi = std::f64::consts::TAU;
    a %= two_pi;
    if a < 0.0 {
        a += two_pi;
    }
    a
}

/// Smallest absolute difference between two directions, 0..=PI.
pub fn angular_difference(a: f64, b: f64) -> f64 {
    let mut d = (normalise_angle(a) - normalise_angle(b)).abs();
    if d > std::f64::consts::PI {
        d = std::f64::consts::TAU - d;
    }
    d
}

/// Parameters (0..1) of the given points projected onto a line, sorted and
/// de-duplicated. Used when splitting a line into segments.
pub fn split_parameters(l: &Line, hits: &[Point2f]) -> Vec<f64> {
    let v = l.vector();
    let len2 = crate::geom::point::dot(v, v);
    if len2 == 0.0 {
        return Vec::new();
    }
    let mut ts: Vec<f64> = hits
        .iter()
        .map(|p| crate::geom::point::dot(*p - l.start(), v) / len2)
        .filter(|t| *t > 1e-12 && *t < 1.0 - 1e-12)
        .collect();
    ts.sort_by(|a, b| a.partial_cmp(b).unwrap());
    ts.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
    ts
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn polygon_helpers() {
        let sq = [
            Point2f::new(0.0, 0.0),
            Point2f::new(1.0, 0.0),
            Point2f::new(1.0, 1.0),
            Point2f::new(0.0, 1.0),
        ];
        assert!((poly_area(&sq) - 1.0).abs() < 1e-12);
        assert!((poly_perimeter(&sq, true) - 4.0).abs() < 1e-12);
        assert!(point_in_poly(Point2f::new(0.5, 0.5), &sq));
        assert!(!point_in_poly(Point2f::new(1.5, 0.5), &sq));
        let c = poly_centroid(&sq);
        assert!((c.x - 0.5).abs() < 1e-9 && (c.y - 0.5).abs() < 1e-9);
        assert!(line_intersects_poly(&Line::from_xy(-1.0, 0.5, 2.0, 0.5), &sq));
        assert!(!line_intersects_poly(&Line::from_xy(-1.0, 1.5, 2.0, 1.5), &sq));
    }

    #[test]
    fn splitting_a_line_at_a_crossing() {
        let l = Line::from_xy(0.0, 0.0, 10.0, 0.0);
        let hits = vec![Point2f::new(4.0, 0.0), Point2f::new(7.0, 0.0)];
        let ts = split_parameters(&l, &hits);
        assert_eq!(ts.len(), 2);
        assert!((ts[0] - 0.4).abs() < 1e-9);
        assert!((ts[1] - 0.7).abs() < 1e-9);
    }

    #[test]
    fn angular_difference_wraps_pi() {
        let a = 0.1_f64;
        let b = -0.1_f64 + std::f64::consts::TAU;
        assert!((angular_difference(a, b) - 0.2).abs() < 1e-12);
    }
}
