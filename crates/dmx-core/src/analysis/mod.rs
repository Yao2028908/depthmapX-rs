//! Analysis modules, mirroring salalib axialmodules / segmmodules / vgamodules.

pub mod agent;
pub mod axial;
pub mod isovist;
pub mod math;
pub mod planlines;
pub mod segment;
pub mod vga;
pub mod vga3d;

pub use axial::{axial_integration, AxialOptions};
pub use isovist::{isovist_from_point, Isovist};
pub use segment::{angular_analysis, make_segment_map, SegmentOptions};
pub use vga::{vga_analysis, VgaMode, VgaOptions};
pub use vga3d::{analyze_visibility_graph_3d, build_visibility_graph_3d, isovist3d_points, Isovist3dOptions};
pub use planlines::{skeleton_lines, SkeletonOptions};
pub use agent::{
    simulate_crowd, snap_seed, CrowdCell, CrowdOptions, CrowdResult, CrowdSpace, MeshSpace3d,
    PlanSpace2d, TrailPoint, VisualRule,
};
