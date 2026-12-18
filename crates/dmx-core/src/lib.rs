//! # dmx-core
//!
//! Core spatial network analysis engine: a pure-Rust reimplementation of the
//! depthmapX analysis libraries (genlib, mgraph440, salalib).
//!
//! Module layout mirrors the original C++ structure so behaviour can be traced
//! back line by line:
//!
//! * [`geom`] - genlib: points, lines, regions, polygons, intersections.
//! * [`attr`] - mgraph440 AttributeTable: typed columns keyed by shape.
//! * [`shape`] - salalib ShapeMap: points / lines / polygons and attributes.
//! * [`pointmap`] - salalib PointMap: the raster grid used for VGA.
//! * [`analysis`] - analysis modules (axial, segment, isovist, VGA).

pub mod analysis;
pub mod attr;
pub mod geom;
pub mod mesh3d;
pub mod pointmap;
pub mod shape;
pub mod units;

pub use attr::{AttributeTable, Column, ColumnKind, Value};
pub use geom::{Line, Point2f, Region};
pub use mesh3d::{Mesh3d, Point3f, Tri};
pub use pointmap::PointMap;
pub use shape::{Connector, MapType, SalaShape, ShapeKind, ShapeMap};
pub use units::{format_area, format_length, guess_unit, median_length, percentile_length, Scale, Unit};

/// Version of the engine, reported by the CLI.
pub const VERSION: &str = env!("CARGO_PKG_VERSION");
