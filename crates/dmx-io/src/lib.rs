//! File formats for depthmapX.
//!
//! * [`csv`] - axial/segment CSV and TSV tables (the format depthmapX exports).
//! * [`dxf`] - ASCII DXF drawings (LINE, LWPOLYLINE, POLYLINE, POINT).
//! * [`shp`] - ESRI shapefiles, geometry only.
//! * [`geojson`] - GeoJSON feature collections and bare geometries.
//! * [`graphfile`] - the native depthmapX .graph container.

pub mod csv;
pub mod dxf;
pub mod geojson;
pub mod graphfile;
pub mod shp;

pub use csv::{read_lines_csv, write_pointmap_csv, write_shape_map_csv, Delimiter};
pub use dxf::{read_dxf, DxfDrawing};
pub use graphfile::{read_graph, write_graph, GraphDocument};

/// True for the extensions the GIS readers handle.
pub fn is_gis_path(path: &str) -> bool {
    let lower = path.to_ascii_lowercase();
    lower.ends_with(".shp") || lower.ends_with(".geojson") || lower.ends_with(".json")
}

/// What the file itself says about its drawing unit, plus the reason, which
/// the UI shows in its log. `None` means the format carries no unit.
pub fn detect_units(path: &str) -> (Option<dmx_core::units::Unit>, String) {
    let lower = path.to_ascii_lowercase();
    if lower.ends_with(".dxf") {
        return match dxf::header_units(path) {
            Some(unit) => (Some(unit), format!("the DXF header $INSUNITS says {}", unit.label())),
            None => (None, "the DXF header has no $INSUNITS".to_string()),
        };
    }
    if lower.ends_with(".shp") {
        return match shp::prj_units(path) {
            Some(unit) => (Some(unit), format!("the .prj sidecar says {}", unit.label())),
            None => (None, "no .prj sidecar, or its CRS is in degrees".to_string()),
        };
    }
    if lower.ends_with(".geojson") || lower.ends_with(".json") {
        let reason = if geojson::looks_like_lon_lat(path) {
            "GeoJSON coordinates look like lon/lat degrees".to_string()
        } else {
            "GeoJSON has no unit field".to_string()
        };
        return (None, reason);
    }
    if lower.ends_with(".graph") {
        return (None, "a .graph file does not record a unit".to_string());
    }
    (None, "a line table has no unit".to_string())
}

/// Read wall segments from a shapefile or a GeoJSON file.
pub fn read_gis_lines(path: &str) -> std::result::Result<Vec<dmx_core::geom::Line>, String> {
    if path.to_ascii_lowercase().ends_with(".shp") {
        shp::read_lines(path)
    } else {
        geojson::read_lines(path)
    }
}

use std::fmt;

/// Errors produced by the IO layer.
#[derive(Debug)]
pub enum IoError {
    Io(std::io::Error),
    Parse(String),
    Unsupported(String),
}

impl fmt::Display for IoError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            IoError::Io(e) => write!(f, "io error: {}", e),
            IoError::Parse(s) => write!(f, "parse error: {}", s),
            IoError::Unsupported(s) => write!(f, "unsupported: {}", s),
        }
    }
}

impl std::error::Error for IoError {}

impl From<std::io::Error> for IoError {
    fn from(e: std::io::Error) -> Self {
        IoError::Io(e)
    }
}

pub type Result<T> = std::result::Result<T, IoError>;
