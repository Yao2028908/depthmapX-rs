//! Line segments and intersection tests (genlib Line + p2dpoly predicates).

use super::point::{dot, Point2f, Region};

/// A line segment.
///
/// The original Line normalises the segment into a region plus a parity bit;
/// ax()/ay()/bx()/by() expose the same values as depthmapX and are what the
/// intersection predicates are defined on.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Line {
    /// First endpoint, in the order the line was created.
    pub a: Point2f,
    /// Second endpoint, in the order the line was created.
    pub b: Point2f,
}

impl Default for Line {
    fn default() -> Self {
        Line { a: Point2f::default(), b: Point2f::default() }
    }
}

impl Line {
    pub fn new(a: Point2f, b: Point2f) -> Self {
        Line { a, b }
    }

    pub fn from_xy(x1: f64, y1: f64, x2: f64, y2: f64) -> Self {
        Line { a: Point2f::new(x1, y1), b: Point2f::new(x2, y2) }
    }

    pub fn ax(&self) -> f64 {
        self.a.x.min(self.b.x)
    }

    pub fn bx(&self) -> f64 {
        self.a.x.max(self.b.x)
    }

    pub fn ay(&self) -> f64 {
        if self.a.x < self.b.x {
            self.a.y
        } else if self.a.x > self.b.x {
            self.b.y
        } else {
            self.a.y.min(self.b.y)
        }
    }

    pub fn by(&self) -> f64 {
        if self.a.x < self.b.x {
            self.b.y
        } else if self.a.x > self.b.x {
            self.a.y
        } else {
            self.a.y.max(self.b.y)
        }
    }

    pub fn start(&self) -> Point2f {
        self.a
    }

    pub fn end(&self) -> Point2f {
        self.b
    }

    pub fn midpoint(&self) -> Point2f {
        Point2f::new((self.a.x + self.b.x) * 0.5, (self.a.y + self.b.y) * 0.5)
    }

    pub fn vector(&self) -> Point2f {
        self.b - self.a
    }

    pub fn length(&self) -> f64 {
        let w = self.bx() - self.ax();
        let h = self.by() - self.ay();
        (w * w + h * h).sqrt()
    }

    pub fn width(&self) -> f64 {
        self.bx() - self.ax()
    }

    /// Bounding-box height (always non-negative, like genlib's QtRegion).
    /// ay()/by() are the y values at the left/right ends and can be descending.
    pub fn height(&self) -> f64 {
        (self.by() - self.ay()).abs()
    }

    /// Axis-aligned bounding box. Note that ay()/by() are the y values at the
    /// left/right ends (not sorted), so the region must re-order them.
    pub fn region(&self) -> Region {
        let y0 = self.ay().min(self.by());
        let y1 = self.ay().max(self.by());
        Region { bottom_left: Point2f::new(self.ax(), y0), top_right: Point2f::new(self.bx(), y1) }
    }

    /// +1 if the line rises left-to-right, -1 otherwise (genlib sign()).
    pub fn sign(&self) -> f64 {
        if self.by() >= self.ay() { 1.0 } else { -1.0 }
    }

    /// Genlib grad(axis), where axis 0 is x and 1 is y.
    pub fn grad(&self, axis: usize) -> f64 {
        if axis == 1 {
            if self.width() == 0.0 {
                return 0.0;
            }
            self.sign() * self.height() / self.width()
        } else {
            if self.height() == 0.0 {
                return 0.0;
            }
            self.sign() * self.width() / self.height()
        }
    }

    /// Genlib constant(axis).
    pub fn constant(&self, axis: usize) -> f64 {
        if axis == 1 {
            self.ay() - self.grad(axis) * self.ax()
        } else {
            self.ax() - self.grad(axis) * self.ay()
        }
    }

    /// Direction angle in radians, normalised to 0..PI (sign-invariant; this is
    /// what segment angular analysis uses).
    pub fn angle_rad(&self) -> f64 {
        let v = self.vector();
        let mut a = v.y.atan2(v.x);
        if a < 0.0 {
            a += std::f64::consts::PI;
        }
        if a >= std::f64::consts::PI {
            a -= std::f64::consts::PI;
        }
        a
    }

    /// Angle in degrees, 0..180.
    pub fn angle_deg(&self) -> f64 {
        self.angle_rad().to_degrees()
    }

    pub fn reversed(&self) -> Line {
        Line { a: self.b, b: self.a }
    }

    /// Point at the given location along the chosen axis.
    pub fn point_on_line(&self, loc: f64, axis: usize) -> Point2f {
        if axis == 0 {
            Point2f::new(loc, self.grad(1) * loc + self.constant(1))
        } else {
            Point2f::new(self.grad(0) * loc + self.constant(0), loc)
        }
    }

    /// Port of Line::intersection_point(l, axis, tolerance).
    pub fn intersection_axis_point(&self, l: &Line, axis: usize, tolerance: f64) -> f64 {
        if axis == 0 {
            if l.width() == 0.0 {
                l.ax()
            } else {
                let lg = l.grad(1);
                let g = self.grad(1);
                if (lg - g).abs() <= tolerance {
                    let p = l.midpoint();
                    p.x.max(self.ax()).min(self.bx())
                } else {
                    ((self.ay() - g * self.ax()) - (l.ay() - lg * l.ax())) / (lg - g)
                }
            }
        } else if l.height() == 0.0 {
            l.ay()
        } else {
            let lg = l.grad(0);
            let g = self.grad(0);
            if (lg - g).abs() <= tolerance {
                let p = l.midpoint();
                p.y.max(self.ay()).min(self.by())
            } else {
                ((self.ax() - g * self.ay()) - (l.ax() - lg * l.ay())) / (lg - g)
            }
        }
    }

    /// Crop this segment to a region (Liang-Barsky); used by viewport export.
    pub fn crop(&self, r: &Region) -> Option<Line> {
        let mut t0 = 0.0f64;
        let mut t1 = 1.0f64;
        let d = self.vector();
        let p = self.a;
        let checks = [
            (-d.x, p.x - r.bottom_left.x),
            (d.x, r.top_right.x - p.x),
            (-d.y, p.y - r.bottom_left.y),
            (d.y, r.top_right.y - p.y),
        ];
        for (pk, qk) in checks {
            if pk == 0.0 {
                if qk < 0.0 {
                    return None;
                }
            } else {
                let t = qk / pk;
                if pk < 0.0 {
                    if t > t1 {
                        return None;
                    }
                    if t > t0 {
                        t0 = t;
                    }
                } else {
                    if t < t0 {
                        return None;
                    }
                    if t < t1 {
                        t1 = t;
                    }
                }
            }
        }
        Some(Line::new(p + d * t0, p + d * t1))
    }
}

/// Test intersecting regions; touching counts.
pub fn intersect_region(a: &Line, b: &Line, tolerance: f64) -> bool {
    a.region().intersects(&b.region(), tolerance)
}

/// Port of genlib intersect_line: touching counts as an intersection.
///
/// The predicate compares the product of two cross products against tolerance;
/// that odd scaling is part of depthmapX behaviour and is reproduced verbatim,
/// along with the requirement that the caller has already checked that the two
/// bounding regions overlap.
pub fn intersect_line(a: &Line, b: &Line, tolerance: f64) -> bool {
    let alpha = (a.ay() - a.by()) * (b.ax() - a.ax()) + (a.bx() - a.ax()) * (b.ay() - a.ay());
    let beta = (a.ay() - a.by()) * (b.bx() - a.ax()) + (a.bx() - a.ax()) * (b.by() - a.ay());
    if alpha * beta > tolerance {
        return false;
    }
    let gamma = (b.ay() - b.by()) * (a.ax() - b.ax()) + (b.bx() - b.ax()) * (a.ay() - b.ay());
    let delta = (b.ay() - b.by()) * (a.bx() - b.ax()) + (b.bx() - b.ax()) * (a.by() - b.ay());
    gamma * delta <= tolerance
}

/// Port of genlib intersect_line_no_touch: touching does not count.
pub fn intersect_line_no_touch(a: &Line, b: &Line, tolerance: f64) -> bool {
    let alpha = (a.ay() - a.by()) * (b.ax() - a.ax()) + (a.bx() - a.ax()) * (b.ay() - a.ay());
    let beta = (a.ay() - a.by()) * (b.bx() - a.ax()) + (a.bx() - a.ax()) * (b.by() - a.ay());
    if alpha * beta >= -tolerance {
        return false;
    }
    let gamma = (b.ay() - b.by()) * (a.ax() - b.ax()) + (b.bx() - b.ax()) * (a.ay() - b.ay());
    let delta = (b.ay() - b.by()) * (a.bx() - b.ax()) + (b.bx() - b.ax()) * (a.by() - b.ay());
    gamma * delta < -tolerance
}

/// 0 = no intersect, 1 = touching, 2 = crossing (genlib version).
pub fn intersect_line_distinguish(a: &Line, b: &Line, tolerance: f64) -> i32 {
    let alpha = (a.ay() - a.by()) * (b.ax() - a.ax()) + (a.bx() - a.ax()) * (b.ay() - a.ay());
    let beta = (a.ay() - a.by()) * (b.bx() - a.ax()) + (a.bx() - a.ax()) * (b.by() - a.ay());
    let ab = alpha * beta;
    let gamma = (b.ay() - b.by()) * (a.ax() - b.ax()) + (b.bx() - b.ax()) * (a.ay() - b.ay());
    let delta = (b.ay() - b.by()) * (a.bx() - b.ax()) + (b.bx() - b.ax()) * (a.by() - b.ay());
    let gd = gamma * delta;
    if ab <= tolerance && gd <= tolerance { if ab < -tolerance && gd < -tolerance { 2 } else { 1 } } else { 0 }
}

/// Intersection point of two segments (genlib intersection_point).
pub fn intersection_point(a: &Line, b: &Line, tolerance: f64) -> Point2f {
    let axis = if a.width() >= a.height() { 0 } else { 1 };
    let loc = a.intersection_axis_point(b, axis, tolerance);
    a.point_on_line(loc, axis)
}

/// Distance from a point to a line segment.
pub fn dist_point_line(point: Point2f, line: &Line) -> f64 {
    let alpha = line.end() - line.start();
    let beta = point - line.end();
    let gamma = line.start() - line.end();
    let delta = point - line.start();
    if dot(alpha, beta) > 0.0 {
        beta.length()
    } else if dot(gamma, delta) > 0.0 {
        delta.length()
    } else if alpha.length() == 0.0 {
        delta.length()
    } else {
        crate::geom::point::det(alpha, beta).abs() / alpha.length()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::TOLERANCE_A;

    #[test]
    fn line_accessors_match_region_normalisation() {
        let l = Line::from_xy(1.0, 1.0, 1.0, 0.0);
        assert_eq!(l.ax(), 1.0);
        assert_eq!(l.bx(), 1.0);
        assert_eq!(l.ay(), 0.0);
        assert_eq!(l.by(), 1.0);
        assert_eq!(l.length(), 1.0);

        let l = Line::from_xy(3.0, 0.0, 0.0, 4.0);
        assert_eq!(l.ax(), 0.0);
        assert_eq!(l.bx(), 3.0);
        assert_eq!(l.ay(), 4.0);
        assert_eq!(l.by(), 0.0);
        assert!((l.length() - 5.0).abs() < 1e-12);
    }

    #[test]
    fn crossing_lines_intersect() {
        let a = Line::from_xy(0.0, 0.0, 2.0, 2.0);
        let b = Line::from_xy(0.0, 2.0, 2.0, 0.0);
        assert!(a.region().intersects(&b.region(), 0.0));
        assert!(intersect_line(&a, &b, 0.0));
        let p = intersection_point(&a, &b, TOLERANCE_A);
        assert!((p.x - 1.0).abs() < 1e-9);
        assert!((p.y - 1.0).abs() < 1e-9);
    }

    #[test]
    fn touching_lines_count_as_intersection() {
        let a = Line::from_xy(0.0, 0.0, 1.0, 0.0);
        let b = Line::from_xy(1.0, 0.0, 1.0, 1.0);
        assert!(intersect_line(&a, &b, 0.0));
        assert!(!intersect_line_no_touch(&a, &b, 0.0));
    }

    #[test]
    fn parallel_lines_do_not_intersect() {
        let a = Line::from_xy(0.0, 0.0, 1.0, 0.0);
        let b = Line::from_xy(0.0, 1.0, 1.0, 1.0);
        assert!(!intersect_line(&a, &b, 0.0));
    }
}
