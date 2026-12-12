//! Points and axis-aligned regions (genlib Point2f / QtRegion).

use std::ops::{Add, Div, Mul, Sub};

/// A 2d point. depthmapX uses double for Point2f; so do we.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Point2f {
    pub x: f64,
    pub y: f64,
}

impl Point2f {
    pub const fn new(x: f64, y: f64) -> Self {
        Point2f { x, y }
    }

    pub fn at_zero(&self) -> bool {
        self.x == 0.0 && self.y == 0.0
    }

    pub fn length(&self) -> f64 {
        (self.x * self.x + self.y * self.y).sqrt()
    }

    pub fn dist(&self, other: &Point2f) -> f64 {
        ((self.x - other.x).powi(2) + (self.y - other.y).powi(2)).sqrt()
    }

    pub fn normalise(&self) -> Point2f {
        let l = self.length();
        if l == 0.0 { Point2f::default() } else { Point2f::new(self.x / l, self.y / l) }
    }

    /// Rotate 90 degrees counter-clockwise.
    pub fn rotate90(&self) -> Point2f {
        Point2f::new(-self.y, self.x)
    }

    pub fn angle(&self) -> f64 {
        self.y.atan2(self.x)
    }

    pub fn normal_scale(&self, r: &Region) -> Point2f {
        let x = if r.width() != 0.0 { (self.x - r.bottom_left.x) / r.width() } else { 0.0 };
        let y = if r.height() != 0.0 { (self.y - r.bottom_left.y) / r.height() } else { 0.0 };
        Point2f::new(x, y)
    }

    pub fn denormal_scale(&self, r: &Region) -> Point2f {
        Point2f::new(self.x * r.width() + r.bottom_left.x, self.y * r.height() + r.bottom_left.y)
    }
}

impl Add for Point2f {
    type Output = Point2f;
    fn add(self, o: Point2f) -> Point2f {
        Point2f::new(self.x + o.x, self.y + o.y)
    }
}

impl Sub for Point2f {
    type Output = Point2f;
    fn sub(self, o: Point2f) -> Point2f {
        Point2f::new(self.x - o.x, self.y - o.y)
    }
}

impl Mul<f64> for Point2f {
    type Output = Point2f;
    fn mul(self, s: f64) -> Point2f {
        Point2f::new(self.x * s, self.y * s)
    }
}

impl Div<f64> for Point2f {
    type Output = Point2f;
    fn div(self, s: f64) -> Point2f {
        Point2f::new(self.x / s, self.y / s)
    }
}

pub fn dot(p1: Point2f, p2: Point2f) -> f64 {
    p1.x * p2.x + p1.y * p2.y
}

pub fn det(p1: Point2f, p2: Point2f) -> f64 {
    p1.x * p2.y - p1.y * p2.x
}

pub fn dist(p1: Point2f, p2: Point2f) -> f64 {
    p1.dist(&p2)
}

/// Unsigned angle (0..=PI) at p2 between the rays p2->p1 and p2->p3.
pub fn angle(p1: Point2f, p2: Point2f, p3: Point2f) -> f64 {
    let a = p1 - p2;
    let b = p3 - p2;
    let denom = a.length() * b.length();
    if denom == 0.0 {
        return 0.0;
    }
    (dot(a, b) / denom).clamp(-1.0, 1.0).acos()
}

pub fn approx_eq(p1: Point2f, p2: Point2f, tolerance: f64) -> bool {
    (p1.x - p2.x).abs() < tolerance && (p1.y - p2.y).abs() < tolerance
}

/// Axis-aligned bounding box, matching QtRegion from genlib.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Region {
    pub bottom_left: Point2f,
    pub top_right: Point2f,
}

impl Default for Region {
    fn default() -> Self {
        Region { bottom_left: Point2f::default(), top_right: Point2f::default() }
    }
}

impl Region {
    pub fn new(bottom_left: Point2f, top_right: Point2f) -> Self {
        Region { bottom_left, top_right }
    }

    /// Build the region spanning two arbitrary points.
    pub fn spanning(a: Point2f, b: Point2f) -> Self {
        Region {
            bottom_left: Point2f::new(a.x.min(b.x), a.y.min(b.y)),
            top_right: Point2f::new(a.x.max(b.x), a.y.max(b.y)),
        }
    }

    pub fn width(&self) -> f64 {
        self.top_right.x - self.bottom_left.x
    }

    pub fn height(&self) -> f64 {
        self.top_right.y - self.bottom_left.y
    }

    pub fn area(&self) -> f64 {
        self.width() * self.height()
    }

    pub fn centre(&self) -> Point2f {
        Point2f::new((self.bottom_left.x + self.top_right.x) * 0.5, (self.bottom_left.y + self.top_right.y) * 0.5)
    }

    pub fn at_zero(&self) -> bool {
        self.bottom_left.at_zero() && self.top_right.at_zero()
    }

    pub fn empty(&self) -> bool {
        self.width() == 0.0 || self.height() == 0.0
    }

    pub fn contains(&self, p: Point2f) -> bool {
        p.x >= self.bottom_left.x && p.x <= self.top_right.x && p.y >= self.bottom_left.y && p.y <= self.top_right.y
    }

    pub fn contains_region(&self, r: &Region) -> bool {
        r.bottom_left.x >= self.bottom_left.x
            && r.top_right.x <= self.top_right.x
            && r.bottom_left.y >= self.bottom_left.y
            && r.top_right.y <= self.top_right.y
    }

    pub fn expand(&mut self, p: Point2f) {
        if p.x < self.bottom_left.x {
            self.bottom_left.x = p.x;
        }
        if p.y < self.bottom_left.y {
            self.bottom_left.y = p.y;
        }
        if p.x > self.top_right.x {
            self.top_right.x = p.x;
        }
        if p.y > self.top_right.y {
            self.top_right.y = p.y;
        }
    }

    pub fn union(&self, other: &Region) -> Region {
        Region {
            bottom_left: Point2f::new(
                self.bottom_left.x.min(other.bottom_left.x),
                self.bottom_left.y.min(other.bottom_left.y),
            ),
            top_right: Point2f::new(
                self.top_right.x.max(other.top_right.x),
                self.top_right.y.max(other.top_right.y),
            ),
        }
    }

    pub fn intersects(&self, other: &Region, tolerance: f64) -> bool {
        overlap_x(self, other, tolerance) && overlap_y(self, other, tolerance)
    }

    /// The region grown by `by` on every side.
    pub fn grow(&self, by: f64) -> Region {
        Region {
            bottom_left: Point2f::new(self.bottom_left.x - by, self.bottom_left.y - by),
            top_right: Point2f::new(self.top_right.x + by, self.top_right.y + by),
        }
    }

    pub fn scaled(&self, by: f64) -> Region {
        Region { bottom_left: self.bottom_left * by, top_right: self.top_right * by }
    }
}

/// Port of genlib overlap_x.
pub fn overlap_x(a: &Region, b: &Region, tolerance: f64) -> bool {
    if a.bottom_left.x > b.bottom_left.x {
        b.top_right.x >= a.bottom_left.x - tolerance
    } else {
        a.top_right.x >= b.bottom_left.x - tolerance
    }
}

/// Port of genlib overlap_y.
pub fn overlap_y(a: &Region, b: &Region, tolerance: f64) -> bool {
    if a.bottom_left.y > b.bottom_left.y {
        b.top_right.y >= a.bottom_left.y - tolerance
    } else {
        a.top_right.y >= b.bottom_left.y - tolerance
    }
}
