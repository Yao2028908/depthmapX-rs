//! Geometry primitives, ported from depthmapX genlib (p2dpoly.h / p2dpoly.cpp).
//!
//! Layout:
//! * [`point`] - `Point2f` and the axis-aligned `Region` (`QtRegion`).
//! * [`line`] - `Line`, the intersection predicates and point-to-line distance.
//! * [`poly`] - polygons, areas, point-in-polygon and angle helpers.

mod line;
mod point;
mod poly;

pub use line::{
    dist_point_line, intersect_line, intersect_line_distinguish, intersect_line_no_touch, intersect_region,
    intersection_point, Line,
};
pub use point::{approx_eq, angle, det, dist, dot, overlap_x, overlap_y, Point2f, Region};
pub use poly::{
    angular_difference, line_intersects_poly, line_poly_intersections, normalise_angle, point_in_poly, poly_area,
    poly_area_signed, poly_centroid, poly_perimeter, split_parameters,
};

/// Absolute tolerance used for point comparisons (genlib TOLERANCE_A).
pub const TOLERANCE_A: f64 = 1e-9;
/// Relative tolerance used for graph connection tests (genlib TOLERANCE_B).
pub const TOLERANCE_B: f64 = 1e-12;
/// Loose tolerance used for shape/map comparisons (genlib TOLERANCE_C).
pub const TOLERANCE_C: f64 = 1e-6;
