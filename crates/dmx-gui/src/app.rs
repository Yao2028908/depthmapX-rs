//! Application state for the pure-Rust depthmapX UI.
//!
//! All file loading, analysis and export logic lives here so it can be tested
//! without opening a window; ui.rs only renders and drives this state.

use std::path::{Path, PathBuf};

use dmx_core::analysis::agent::{
    simulate_crowd, snap_seed, CrowdOptions, CrowdSpace, MeshSpace3d, PlanSpace2d, Portal,
    TrailPoint, VisualRule,
};
use dmx_core::mesh3d::Mesh3d;
use dmx_core::analysis::axial::{axial_integration, axial_integration_with, AxialOptions};
use dmx_core::analysis::isovist::Isovist;
use dmx_core::analysis::segment::{make_segment_map, segment_analysis, segment_analysis_with, SegmentOptions, WeightType};
use dmx_core::analysis::vga::{vga_analysis, VgaMode, VgaOptions};
use dmx_core::units::{format_area, format_length, guess_unit, percentile_length, Scale};
use dmx_core::geom::{dist_point_line, Line, Point2f, Region};
use dmx_core::pointmap::PointMap;
use dmx_core::attr::Value;
use dmx_core::shape::{MapType, ShapeMap};
use crate::ramp::Ramp;
use crate::render::Raster;
use dmx_io::csv::{read_lines_csv, write_pointmap_csv, write_shape_map_csv, Delimiter};
use dmx_io::dxf::read_dxf;
use dmx_io::graphfile::{read_graph, write_graph, GraphDocument};

/// What kind of map a layer holds.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum MapKind {
    Drawing,
    Axial,
    Segment,
    Convex,
    Other,
}

impl MapKind {
    pub fn label(self) -> &'static str {
        match self {
            MapKind::Drawing => "drawing",
            MapKind::Axial => "axial",
            MapKind::Segment => "segment",
            MapKind::Convex => "convex",
            MapKind::Other => "map",
        }
    }
}

/// A vector map layer (drawing, axial, segment...).
#[derive(Clone)]
pub struct ShapeLayer {
    pub name: String,
    pub map: ShapeMap,
    pub kind: MapKind,
    pub visible: bool,
    pub color_attr: Option<usize>,
}

/// A VGA grid layer.
#[derive(Clone)]
pub struct PointLayer {
    pub name: String,
    pub map: PointMap,
    pub visible: bool,
    pub color_attr: Option<usize>,
}

#[derive(Clone)]
pub enum Layer {
    Shapes(ShapeLayer),
    Points(PointLayer),
}

impl Layer {
    /// Copy taken for the undo history: a VGA layer drops its visibility
    /// graph, which is rebuilt if the analysis is run again.
    fn history_copy(&self) -> Layer {
        match self {
            Layer::Shapes(l) => Layer::Shapes(l.clone()),
            Layer::Points(l) => Layer::Points(PointLayer {
                name: l.name.clone(),
                map: l.map.history_copy(),
                visible: l.visible,
                color_attr: l.color_attr,
            }),
        }
    }
}

impl Layer {
    pub fn name(&self) -> &str {
        match self {
            Layer::Shapes(l) => &l.name,
            Layer::Points(l) => &l.name,
        }
    }
    pub fn visible(&self) -> bool {
        match self {
            Layer::Shapes(l) => l.visible,
            Layer::Points(l) => l.visible,
        }
    }
    pub fn set_visible(&mut self, v: bool) {
        match self {
            Layer::Shapes(l) => l.visible = v,
            Layer::Points(l) => l.visible = v,
        }
    }
}

/// What the pointer snaps to while drawing.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum SnapKind {
    None,
    Endpoint,
    Edge,
    Grid,
    Ortho,
}

/// Which tool the canvas is running.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Tool {
    Select,
    Draw,
}

/// State of the drawing tool.
pub struct Draw {
    pub tool: Tool,
    /// First point of the segment being drawn; the chain continues from it.
    pub anchor: Option<Point2f>,
    /// Snapped cursor position, kept for the preview line.
    pub preview: Option<Point2f>,
    pub snap: SnapKind,
}

impl Default for Draw {
    fn default() -> Self {
        Draw { tool: Tool::Select, anchor: None, preview: None, snap: SnapKind::None }
    }
}

/// 2D camera: world point at the centre of the viewport plus pixels per unit.
pub struct View2D {
    pub centre: Point2f,
    pub scale: f64,
}

impl Default for View2D {
    fn default() -> Self {
        View2D { centre: Point2f::new(0.0, 0.0), scale: 1.0 }
    }
}

/// Parameters shown in the analysis panel.
pub struct AnalysisPanel {
    pub radii: String,
    pub choice: bool,
    pub full: bool,
    pub local: bool,
    pub seg_weight: usize,
    pub degrees: bool,
    /// VGA grid spacing in metres; the smallest allowed value is 0.1 m.
    pub grid_m: f32,
    pub vga_mode: usize,
    pub vga_radius: String,
    pub pick_point: bool,
    pub isovist_point: Option<Point2f>,
    /// Restrict the VGA grid to this rectangle (drawing units).
    pub vga_region: Option<Region>,
    /// Region picking: armed, and the first corner once it has been clicked.
    pub region_mode: bool,
    pub region_anchor: Option<Point2f>,
    /// Click a space and VGA only fills the connected region around it.
    pub seed_mode: bool,
    pub vga_seed: Option<Point2f>,
}

impl Default for AnalysisPanel {
    fn default() -> Self {
        AnalysisPanel {
            radii: "n".into(),
            choice: false,
            full: true,
            local: true,
            seg_weight: 0,
            degrees: true,
            grid_m: 1.0,
            vga_mode: 0,
            vga_radius: "n".into(),
            pick_point: false,
            isovist_point: None,
            vga_region: None,
            region_mode: false,
            region_anchor: None,
            seed_mode: false,
            vga_seed: None,
        }
    }
}

/// The point of a segment closest to `p`, clamped to its ends.
fn closest_on_segment(a: Point2f, b: Point2f, p: Point2f) -> Point2f {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let len2 = dx * dx + dy * dy;
    if len2 <= 0.0 {
        return a;
    }
    let t = (((p.x - a.x) * dx + (p.y - a.y) * dy) / len2).clamp(0.0, 1.0);
    Point2f::new(a.x + t * dx, a.y + t * dy)
}

/// What a background analysis produces.
pub enum JobOutcome {
    /// A finished VGA grid, plus how long the visibility graph took.
    Points(PointMap, u128),
    /// The analysed axial map, ready to replace the layer it came from.
    Axial(ShapeMap),
    /// A fresh segment map.
    Segment(ShapeMap),
}

/// Messages a worker sends back.
pub enum JobMessage {
    /// Fraction of the work done, 0..1
    Progress(f32),
    Done(JobOutcome),
}

/// Which analysis a job is running, so the result lands in the right place.
pub enum JobKind {
    Vga { grid_m: f64, count: usize, mode: usize },
    Axial { layer: usize },
    Segment { weight: usize },
}

/// A background analysis: progress and the result arrive on the channel.
pub struct Job {
    rx: std::sync::mpsc::Receiver<JobMessage>,
    /// Shown next to the progress bar.
    pub label: String,
    pub kind: JobKind,
    /// 0..1, as last reported by the worker
    pub progress: f32,
    /// Wall clock seconds this should take.
    pub estimate_s: f64,
    pub started: std::time::Instant,
}

/// A picture of the view the user asked for.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Shot {
    /// Put it on the clipboard as an image.
    Clipboard(u32),
    /// Ask for a file name and write a PNG.
    File(u32),
}

/// Everything an edit can change, captured for the undo history.
pub struct Snapshot {
    layers: Vec<Layer>,
    active: usize,
    selected: Option<i32>,
    isovist: Option<Isovist>,
}

/// Parameters of the crowd (agent) simulation panel.
pub struct CrowdPanel {
    pub timesteps: String,
    pub release_rate: String,
    pub lifetime: String,
    /// 0 = los, 1 = standard, 2 = occ, 3 = occ-memory.
    pub rule: usize,
    pub fov: String,
    pub explore_weight: String,
    pub avoid_radius: String,
    pub seed: String,
    /// Release gates, `x,y;x,y`; empty picks four extremal walkable cells.
    pub seeds: String,
    /// 3D release gates, `x,y,z;x,y,z` (eye level); empty picks extreme cells.
    pub seeds3d: String,
    /// 3D storey links: `x,y,radius,from_floor,to_floor;...` (1-based storeys).
    pub portals: String,
    /// Storey index picked for 3D doors (0-based).
    pub storey: usize,
    /// Index into `storey_pairs(n)` of the next drawn transport.
    pub pair: usize,
    /// 0 = stair, 1 = escalator, 2 = lift.
    pub transport_kind: usize,
}

impl Default for CrowdPanel {
    fn default() -> Self {
        CrowdPanel {
            timesteps: "400".into(),
            release_rate: "1.0".into(),
            lifetime: "400".into(),
            rule: 0,
            fov: "160".into(),
            explore_weight: "1.0".into(),
            avoid_radius: "1.6".into(),
            seed: "42".into(),
            seeds: String::new(),
            seeds3d: String::new(),
            portals: String::new(),
            storey: 0,
            pair: 0,
            transport_kind: 1,
        }
    }
}

/// Ordered storey pairs for vertical transport, short connections first:
/// 0->1, 1->2, 0->2, 1->0, 2->1, 2->0 for three storeys.
pub fn storey_pairs(n: usize) -> Vec<(usize, usize)> {
    let mut pairs: Vec<(usize, usize)> = Vec::new();
    for span in 1..n {
        for a in 0..n {
            for b in 0..n {
                if (a as i32 - b as i32).abs() as usize == span {
                    pairs.push((a, b));
                }
            }
        }
    }
    pairs
}

/// What the next click on the 2D plan places.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Pick {
    /// A 2D release door (appended to `CrowdPanel::seeds`).
    Seed2d,
    /// A 3D release door on `CrowdPanel::storey` (appended to `seeds3d`).
    Seed3d,
    /// A stair / escalator / lift between two storeys.
    Transport,
}

/// A vertical-transport element drawn on the plan: a 3D storey portal that
/// is also rendered as a stair, escalator or lift model in the 3D view.
#[derive(Clone, Copy, Debug)]
pub struct Transport {
    /// 0 = stair, 1 = escalator, 2 = lift.
    pub kind: u8,
    /// Landing on `floor_a`.
    pub x: f64,
    pub y: f64,
    /// Landing on `floor_b` (the two storeys' stair mouths often differ).
    pub x2: f64,
    pub y2: f64,
    pub radius: f64,
    pub floor_a: u16,
    pub floor_b: u16,
}

/// A loaded triangle mesh (OBJ) used by the 3D view and the 3D crowd.
pub struct MeshScene {
    pub name: String,
    pub mesh: Mesh3d,
    pub bbox_min: [f64; 3],
    pub bbox_max: [f64; 3],
}

/// A finished crowd run plus its animation state.
pub struct CrowdRun {
    pub cells: Vec<[f64; 3]>,
    /// Visits per cell (same order as `cells`), for the 3D view heat map.
    pub visits: Vec<u64>,
    pub trails: Vec<Vec<TrailPoint>>,
    pub timesteps: usize,
    pub released: usize,
    pub moves: u64,
    pub visits_total: u64,
    pub coverage: f32,
    pub grid_m: f64,
    /// Fractional playhead position in timesteps.
    pub play_pos: f32,
    pub playing: bool,
    /// Animation speed in timesteps per second.
    pub speed: f32,
    pub seeds: Vec<[f64; 3]>,
    /// True for a 3D mesh run: positions are eye-level (z = slab + 1.6 m).
    pub elevated: bool,
    /// Storey portals of a 3D run (drawn as vertical links in the 3D view).
    pub portals: Vec<Portal>,
    /// Slab z of every storey (drawing units), for 3D portals and bounds.
    pub floor_z: Vec<f64>,
}

impl CrowdRun {
    /// Position of agent `i` at (fractional) timestep `t`; `None` before the
    /// agent has been released. Positions are in drawing units. Between two
    /// recorded trail points the position is interpolated, so playback stays
    /// smooth at any speed; a storey-portal jump is never interpolated.
    pub fn position_at(&self, i: usize, t: f32) -> Option<[f64; 3]> {
        let trail = self.trails.get(i)?;
        if trail.is_empty() {
            return None;
        }
        let tf = t.max(0.0);
        if tf < trail[0].step as f32 {
            return None;
        }
        let idx = trail.partition_point(|p| (p.step as f32) <= tf);
        let a = &trail[idx.max(1) - 1];
        let Some(b) = trail.get(idx) else {
            return Some(a.pos);
        };
        let span = (b.step - a.step) as f32;
        if span <= 0.0 || (a.pos[2] - b.pos[2]).abs() > 1.0 {
            return Some(a.pos);
        }
        let frac = ((tf - a.step as f32) / span).clamp(0.0, 1.0) as f64;
        Some([
            a.pos[0] + (b.pos[0] - a.pos[0]) * frac,
            a.pos[1] + (b.pos[1] - a.pos[1]) * frac,
            a.pos[2] + (b.pos[2] - a.pos[2]) * frac,
        ])
    }

    /// Advance the playhead by `dt` seconds, looping at the end.
    pub fn advance(&mut self, dt: f32) {
        if !self.playing || self.timesteps == 0 {
            return;
        }
        self.play_pos += dt * self.speed.max(1.0);
        if self.play_pos > self.timesteps as f32 {
            self.play_pos = 0.0;
        }
    }
}

/// Orbit camera of the 3D view.
pub struct View3D {
    pub yaw: f32,
    pub pitch: f32,
    pub dist: f32,
    pub target: [f32; 3],
    /// Reset the camera to the scene bounds on the next frame.
    pub fitted: bool,
}

impl Default for View3D {
    fn default() -> Self {
        View3D { yaw: -0.9, pitch: 0.62, dist: 60.0, target: [0.0, 0.0, 0.0], fitted: false }
    }
}

/// The whole application state.
pub struct DmxApp {
    pub layers: Vec<Layer>,
    pub active: usize,
    pub view: View2D,
    pub analysis: AnalysisPanel,
    pub isovist: Option<Isovist>,
    pub log: Vec<String>,
    pub status: String,
    /// Directory the user last opened a file from.
    pub dir: PathBuf,
    /// Colour ramp for attribute values.
    pub ramp: Ramp,
    /// A screenshot the user asked for, handled by the canvas once it knows
    /// its size.
    pub shot: Option<Shot>,
    /// Drawing tool state.
    pub draw: Draw,
    /// Set while an analysis is being computed off the UI thread.
    pub job: Option<Job>,
    /// True once the drawing unit has been set by hand, which stops the
    /// automatic detection from overwriting it.
    pub unit_manual: bool,
    pub show_grid: bool,
    pub dirty_view: bool,
    pub selected: Option<i32>,
    /// Fit the view to the scene once the canvas size is known.
    pub pending_fit: bool,
    /// What one drawing unit means, in metres.
    pub units: Scale,
    /// Light or dark chrome.
    pub dark: bool,
    /// Last theme handed to egui, so it is only applied when it changes.
    pub theme_applied: Option<bool>,
    /// Undo and redo stacks; only real edits are recorded, never the view.
    undo_stack: Vec<Snapshot>,
    redo_stack: Vec<Snapshot>,
    /// Crowd simulation settings.
    pub crowd_panel: CrowdPanel,
    /// The last finished crowd run and its animation state.
    pub crowd: Option<CrowdRun>,
    /// Show the 3D view instead of the 2D plan.
    pub view3d: bool,
    /// Orbit camera of the 3D view.
    pub cam3d: View3D,
    /// 3D mesh loaded from an OBJ (3D view + 3D crowd).
    pub mesh: Option<MeshScene>,
    /// Eye-level viewpoints loaded from an x,y,z CSV (3D crowd).
    pub viewpoints: Option<(String, Vec<[f64; 3]>)>,
    /// Armed placement mode of the next click on the 2D plan.
    pub pick: Option<Pick>,
    /// First landing of a vertical transport being drawn: (storey A, storey
    /// B, x, y). The next click places its landing on storey B.
    pub transport_start: Option<(u16, u16, f64, f64)>,
    /// Stairs / escalators / lifts drawn on the plan.
    pub transports: Vec<Transport>,
}

impl Default for DmxApp {
    fn default() -> Self {
        DmxApp {
            layers: Vec::new(),
            active: 0,
            view: View2D::default(),
            analysis: AnalysisPanel::default(),
            isovist: None,
            log: Vec::new(),
            status: String::from("Open a .graph, .dxf or .csv/.tsv line table to begin."),
            dir: std::env::current_dir().unwrap_or_else(|_| PathBuf::from(".")),
            ramp: Ramp::Heat,
            shot: None,
            draw: Draw::default(),
            job: None,
            unit_manual: false,
            show_grid: true,
            dirty_view: true,
            selected: None,
            pending_fit: true,
            units: Scale::metre(),
            dark: true,
            theme_applied: None,
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
            crowd_panel: CrowdPanel::default(),
            crowd: None,
            view3d: false,
            cam3d: View3D::default(),
            mesh: None,
            viewpoints: None,
            pick: None,
            transport_start: None,
            transports: Vec::new(),
        }
    }
}

/// Load a triangle mesh OBJ for the 3D view and the 3D crowd.
fn load_mesh_scene(path: &Path) -> Result<MeshScene, String> {
    let name = path.file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default();
    let p = path.to_str().ok_or("path is not valid UTF-8")?;
    let mesh = Mesh3d::from_obj_file(p)?;
    if mesh.tri_count() == 0 {
        return Err("the OBJ has no triangles".into());
    }
    let (mut mn, mut mx) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for t in &mesh.tris {
        for q in [t.a, t.b, t.c] {
            let v = [q.x, q.y, q.z];
            for k in 0..3 {
                mn[k] = mn[k].min(v[k]);
                mx[k] = mx[k].max(v[k]);
            }
        }
    }
    Ok(MeshScene { name, mesh, bbox_min: mn, bbox_max: mx })
}

/// Eye-level viewpoints from a table with `x`, `y` and `z` columns (the
/// `dmx agent3d --points` format); `None` for ordinary line tables.
fn read_viewpoints(path: &Path) -> Option<Vec<[f64; 3]>> {
    let text = std::fs::read_to_string(path).ok()?;
    let mut lines = text.lines().filter(|l| !l.trim().is_empty());
    let header = lines.next()?;
    let delim = if header.contains('\t') && !header.contains(',') { '\t' } else { ',' };
    let cols: Vec<String> = header
        .split(delim)
        .map(|s| s.trim().trim_matches('"').to_ascii_lowercase())
        .collect();
    let find = |name: &str| cols.iter().position(|c| c == name);
    let (ix, iy, iz) = match (find("x"), find("y"), find("z")) {
        (Some(a), Some(b), Some(c)) => (a, b, c),
        _ => return None,
    };
    let need = ix.max(iy).max(iz);
    let mut pts = Vec::new();
    for line in lines {
        let f: Vec<&str> = line.split(delim).collect();
        if f.len() <= need {
            return None;
        }
        let x = f[ix].trim().parse::<f64>().ok()?;
        let y = f[iy].trim().parse::<f64>().ok()?;
        let z = f[iz].trim().parse::<f64>().ok()?;
        if !(x.is_finite() && y.is_finite() && z.is_finite()) {
            return None;
        }
        pts.push([x, y, z]);
    }
    if pts.is_empty() { None } else { Some(pts) }
}

impl DmxApp {
    /// How many undo steps are kept.
    pub const HISTORY_LIMIT: usize = 16;

    /// Axial maps above this many lines run on a worker thread.
    pub const AXIAL_BACKGROUND_LINES: usize = 2500;

    /// Segment maps built from more lines than this run on a worker thread.
    pub const SEGMENT_BACKGROUND_LINES: usize = 800;

    /// Rough wall clock guess for an axial run over `lines` lines.
    pub fn estimate_axial_seconds(lines: usize) -> f64 {
        let k = lines as f64 / 1000.0;
        0.2 * k * k + 0.05
    }

    /// Rough wall clock guess for building and analysing a segment map.
    pub fn estimate_segment_seconds(lines: usize) -> f64 {
        let k = lines as f64 / 1000.0;
        0.6 * k * k + 0.1
    }

    /// Points above which the grid is coarsened automatically. A visibility
    /// graph is quadratic, so this keeps an interactive wait near half a minute.
    pub const MAX_INTERACTIVE_POINTS: usize = 8000;

    /// How much coarser the grid has to be to bring `points` down to `max`.
    /// The point count falls with the square of the spacing, hence the root.
    pub fn coarsen_ratio(points: usize, max: usize) -> f64 {
        if max == 0 || points <= max {
            return 1.0;
        }
        (points as f64 / max as f64).sqrt().max(1.2)
    }

    /// Rough wall clock guess for a visibility graph of `points` points.
    pub fn estimate_seconds(points: usize) -> f64 {
        let k = points as f64 / 1000.0;
        0.36 * k * k
    }

    // ------------------------------------------------------------- history

    fn snapshot(&self) -> Snapshot {
        Snapshot {
            layers: self.layers.iter().map(Layer::history_copy).collect(),
            active: self.active,
            selected: self.selected,
            isovist: self.isovist.clone(),
        }
    }

    fn restore(&mut self, s: Snapshot) {
        self.layers = s.layers;
        self.active = s.active.min(self.layers.len().saturating_sub(1));
        self.selected = s.selected;
        self.isovist = s.isovist;
        self.dirty_view = true;
    }

    /// Record the current state before an edit.
    pub fn mark(&mut self) {
        self.undo_stack.push(self.snapshot());
        if self.undo_stack.len() > Self::HISTORY_LIMIT {
            self.undo_stack.remove(0);
        }
        self.redo_stack.clear();
    }

    /// Drop the last mark, for an edit that failed before changing anything.
    pub fn unmark(&mut self) {
        self.undo_stack.pop();
    }

    pub fn can_undo(&self) -> bool {
        !self.undo_stack.is_empty()
    }

    pub fn can_redo(&self) -> bool {
        !self.redo_stack.is_empty()
    }

    /// Step back; returns false when there is nothing to undo.
    pub fn undo(&mut self) -> bool {
        match self.undo_stack.pop() {
            Some(previous) => {
                let now = self.snapshot();
                self.redo_stack.push(now);
                self.restore(previous);
                true
            }
            None => false,
        }
    }

    /// Step forward again after an undo.
    pub fn redo(&mut self) -> bool {
        match self.redo_stack.pop() {
            Some(next) => {
                let now = self.snapshot();
                self.undo_stack.push(now);
                self.restore(next);
                true
            }
            None => false,
        }
    }

    // ------------------------------------------------------------ painting

    /// The colour an unanalysed layer of this kind is drawn in.
    pub fn layer_rgb(kind: MapKind) -> [u8; 3] {
        match kind {
            MapKind::Axial => [120, 170, 255],
            MapKind::Segment => [255, 180, 90],
            MapKind::Drawing => [160, 160, 160],
            MapKind::Convex => [120, 220, 160],
            MapKind::Other => [200, 140, 220],
        }
    }

    /// Render the visible view into a raster of `dpi` dots per inch.
    ///
    /// `viewport` is the on-screen size of the canvas: the same piece of the
    /// map is drawn, only with more pixels, so a 300 dpi shot prints at the
    /// size the user sees rather than at 3x that size.
    pub fn render_view(
        &self,
        viewport: [f32; 2],
        dpi: u32,
        background: [u8; 3],
        grid_colour: [u8; 3],
    ) -> Raster {
        let factor = (dpi as f32 / 96.0).max(1.0);
        let width = (viewport[0] * factor).round().max(1.0) as usize;
        let height = (viewport[1] * factor).round().max(1.0) as usize;
        let mut raster = Raster::new(width, height, background);

        let scale = self.view.scale * factor as f64;
        let centre = self.view.centre;
        let to_px = |p: Point2f| {
            (
                width as f32 * 0.5 + ((p.x - centre.x) * scale) as f32,
                height as f32 * 0.5 - ((p.y - centre.y) * scale) as f32,
            )
        };

        // the grid, at the same world step the screen uses
        if self.show_grid {
            let step = Self::grid_step(self.view.scale);
            if step > 0.0 {
                let world_w = width as f64 / scale;
                let world_h = height as f64 / scale;
                let left = centre.x - world_w * 0.5;
                let top = centre.y + world_h * 0.5;
                let columns = (world_w / step).ceil() as i64 + 2;
                let rows = (world_h / step).ceil() as i64 + 2;
                let mut i = (left / step).floor() as i64;
                for _ in 0..columns {
                    let x = to_px(Point2f::new(i as f64 * step, centre.y)).0;
                    raster.line((x, 0.0), (x, height as f32), grid_colour, 1.0);
                    i += 1;
                }
                let mut j = ((top - world_h) / step).ceil() as i64;
                for _ in 0..rows {
                    let y = to_px(Point2f::new(centre.x, j as f64 * step)).1;
                    raster.line((0.0, y), (width as f32, y), grid_colour, 1.0);
                    j += 1;
                }
            }
        }

        let line_width = (1.4 * factor).max(1.0);
        for layer in &self.layers {
            if !layer.visible() {
                continue;
            }
            match layer {
                Layer::Shapes(s) => {
                    let (min, max) = match s.color_attr {
                        Some(column) => {
                            let stats = s.map.attributes.stats(column);
                            (stats.min, if stats.max > stats.min { stats.max } else { stats.min + 1.0 })
                        }
                        None => (0.0, 1.0),
                    };
                    for shape in s.map.shapes.values() {
                        if !shape.is_line() {
                            continue;
                        }
                        let line = shape.get_line();
                        raster.line(to_px(line.a), to_px(line.b), Self::layer_rgb(s.kind), line_width);
                    }
                    if let Some(column) = s.color_attr {
                        for (key, shape) in &s.map.shapes {
                            if !shape.is_line() {
                                continue;
                            }
                            let value = s.map.attributes.get(*key, column);
                            if value.is_none() {
                                continue;
                            }
                            let t = ((value.as_f64() - min) / (max - min)) as f32;
                            let line = shape.get_line();
                            raster.line(to_px(line.a), to_px(line.b), self.ramp.color(t), line_width);
                        }
                    }
                }
                Layer::Points(l) => {
                    let (min, max) = match l.color_attr {
                        Some(column) => {
                            let stats = l.map.attributes.stats(column);
                            (stats.min, if stats.max > stats.min { stats.max } else { stats.min + 1.0 })
                        }
                        None => (0.0, 1.0),
                    };
                    let radius = (2.0 * factor).max(1.0);
                    for index in l.map.filled_indices() {
                        let (column, row) = l.map.col_row(index);
                        let at = to_px(l.map.point_location(column, row));
                        let colour = match l.color_attr {
                            Some(idx) => {
                                let value = l.map.attributes.get(index as i32, idx);
                                let t = ((value.as_f64() - min) / (max - min)) as f32;
                                self.ramp.color(t)
                            }
                            None => [200, 200, 120],
                        };
                        raster.dot(at.0, at.1, radius, colour);
                    }
                }
            }
        }

        if let Some(iso) = &self.isovist {
            for pair in iso.polygon.windows(2) {
                raster.line(to_px(pair[0]), to_px(pair[1]), [255, 120, 220], line_width);
            }
        }
        if let Some(region) = self.analysis.vga_region {
            raster.rect_outline(
                to_px(region.bottom_left),
                to_px(region.top_right),
                [255, 205, 80],
                line_width,
            );
        }
        raster
    }

    // ------------------------------------------------------------- drawing

    /// The grid step the canvas draws, so snapping and rendering agree.
    pub fn grid_step(px_per_unit: f64) -> f64 {
        if !(px_per_unit > 0.0) || !px_per_unit.is_finite() {
            return 0.0;
        }
        let target = 80.0 / px_per_unit;
        if !(target > 0.0) || !target.is_finite() {
            return 0.0;
        }
        let pow = 10f64.powf(target.log10().floor());
        if target / pow >= 5.0 {
            5.0 * pow
        } else if target / pow >= 2.0 {
            2.0 * pow
        } else {
            pow
        }
    }

    /// Start an empty drawing.
    pub fn new_document(&mut self) {
        self.mark();
        self.layers.clear();
        self.active = 0;
        self.selected = None;
        self.isovist = None;
        self.draw = Draw::default();
        self.pending_fit = true;
        self.log_line("new drawing");
    }

    /// Snap a world point to the nearest endpoint, then to a line, then to the
    /// grid. With `ortho`, the point is instead forced onto the horizontal or
    /// vertical through the segment anchor.
    pub fn snap(
        &self,
        world: Point2f,
        tolerance: f64,
        grid_step: f64,
        ortho: bool,
    ) -> (Point2f, SnapKind) {
        if ortho {
            if let Some(anchor) = self.draw.anchor {
                let dx = (world.x - anchor.x).abs();
                let dy = (world.y - anchor.y).abs();
                return if dx >= dy {
                    (Point2f::new(world.x, anchor.y), SnapKind::Ortho)
                } else {
                    (Point2f::new(anchor.x, world.y), SnapKind::Ortho)
                };
            }
        }
        let mut endpoint: Option<(f64, Point2f)> = None;
        let mut edge: Option<(f64, Point2f)> = None;
        for layer in &self.layers {
            if !layer.visible() {
                continue;
            }
            let shapes = match layer {
                Layer::Shapes(s) => &s.map.shapes,
                Layer::Points(_) => continue,
            };
            for shape in shapes.values() {
                if !shape.is_line() {
                    continue;
                }
                let line = shape.get_line();
                for corner in [line.a, line.b] {
                    let d = corner.dist(&world);
                    if d <= tolerance && endpoint.map(|(best, _)| d < best).unwrap_or(true) {
                        endpoint = Some((d, corner));
                    }
                }
                let foot = closest_on_segment(line.a, line.b, world);
                let d = foot.dist(&world);
                if d <= tolerance && edge.map(|(best, _)| d < best).unwrap_or(true) {
                    edge = Some((d, foot));
                }
            }
        }
        if let Some((_, at)) = endpoint {
            return (at, SnapKind::Endpoint);
        }
        if let Some((_, at)) = edge {
            return (at, SnapKind::Edge);
        }
        if grid_step > 0.0 {
            let at = Point2f::new(
                (world.x / grid_step).round() * grid_step,
                (world.y / grid_step).round() * grid_step,
            );
            if at.dist(&world) <= tolerance {
                return (at, SnapKind::Grid);
            }
        }
        (world, SnapKind::None)
    }

    /// One click of the line tool: set the first point, then finish segments.
    /// The chain keeps going from the point just clicked.
    pub fn draw_click(&mut self, world: Point2f) {
        let anchor = match self.draw.anchor {
            Some(a) => a,
            None => {
                self.draw.anchor = Some(world);
                self.log_line("first point set, click again to close the segment");
                return;
            }
        };
        if anchor.dist(&world) < 1e-9 {
            self.log_line("that is the same point, click elsewhere");
            return;
        }
        self.mark();
        let metres = self.units.to_metres(anchor.dist(&world));
        let layer = self.drawing_layer();
        layer.map.make_line_shape(Line::new(anchor, world));
        self.draw.anchor = Some(world);
        self.log_line(format!("line {}", format_length(metres)));
    }

    /// The drawing layer lines go into, created on demand.
    fn drawing_layer(&mut self) -> &mut ShapeLayer {
        let existing = self
            .layers
            .iter()
            .position(|layer| matches!(layer, Layer::Shapes(s) if s.kind == MapKind::Drawing));
        let index = match existing {
            Some(i) => i,
            None => {
                self.layers.push(Layer::Shapes(ShapeLayer {
                    name: "Draft".into(),
                    map: ShapeMap::new("Draft", MapType::Drawing),
                    kind: MapKind::Drawing,
                    visible: true,
                    color_attr: None,
                }));
                self.layers.len() - 1
            }
        };
        if self.active >= self.layers.len() {
            self.active = index;
        }
        match &mut self.layers[index] {
            Layer::Shapes(s) => s,
            Layer::Points(_) => unreachable!("drawing layer was just found by kind"),
        }
    }

    /// The layer an analysis should run on: the active one when it is a vector
    /// map, otherwise the most recently added one. Without this, running VGA
    /// once leaves its point layer active and the next run complains there is
    /// no map to analyse.
    pub fn analysis_layer_index(&self) -> Option<usize> {
        if matches!(self.layers.get(self.active), Some(Layer::Shapes(_))) {
            return Some(self.active);
        }
        self.layers.iter().rposition(|layer| matches!(layer, Layer::Shapes(_)))
    }

    /// Point the active layer at something an analysis can use.
    fn focus_analysis_layer(&mut self) -> Result<(), String> {
        match self.analysis_layer_index() {
            Some(index) => {
                self.active = index;
                Ok(())
            }
            None => Err("no vector map to analyse: open a drawing, axial or segment map first".into()),
        }
    }

    pub fn active_shape(&self) -> Option<&ShapeLayer> {
        match self.layers.get(self.active) {
            Some(Layer::Shapes(l)) => Some(l),
            _ => None,
        }
    }

    pub fn active_shape_mut(&mut self) -> Option<&mut ShapeLayer> {
        match self.layers.get_mut(self.active) {
            Some(Layer::Shapes(l)) => Some(l),
            _ => None,
        }
    }

    pub fn log_line(&mut self, text: impl Into<String>) {
        let text = text.into();
        self.status = text.clone();
        self.log.push(text);
        if self.log.len() > 200 {
            self.log.remove(0);
        }
    }

    /// Region spanned by all visible layers (used for "fit").
    pub fn scene_region(&self) -> Option<Region> {
        let mut region: Option<Region> = None;
        for layer in &self.layers {
            let r = match layer {
                Layer::Shapes(l) => l.map.region,
                Layer::Points(l) => l.map.region,
            };
            region = Some(match region {
                None => r,
                Some(x) => x.union(&r),
            });
        }
        region
    }

    pub fn fit_view(&mut self, viewport: [f32; 2]) {
        if let Some(region) = self.scene_region() {
            if region.width() > 0.0 && region.height() > 0.0 {
                self.view.centre = region.centre();
                let sx = viewport[0] as f64 / region.width();
                let sy = viewport[1] as f64 / region.height();
                self.view.scale = sx.min(sy) * 0.9;
                self.dirty_view = true;
            }
        }
    }

    // ---------------------------------------------------------------- loading

    /// Load a file; the previous state stays reachable with undo.
    pub fn load_path(&mut self, path: &Path) -> Result<(), String> {
        let ext = path.extension().and_then(|e| e.to_str()).unwrap_or("").to_ascii_lowercase();
        let name = path.file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default();
        if ext == "obj" {
            let scene = load_mesh_scene(path)?;
            self.log_line(format!(
                "3D mesh: {} ({} triangles, z {:.1}–{:.1})",
                scene.name,
                scene.mesh.tri_count(),
                scene.bbox_min[2],
                scene.bbox_max[2]
            ));
            self.mesh = Some(scene);
            self.cam3d.fitted = false;
            return Ok(());
        }
        if matches!(ext.as_str(), "csv" | "tsv" | "txt") {
            if let Some(pts) = read_viewpoints(path) {
                let mut zs: Vec<f64> = pts.iter().map(|p| p[2]).collect();
                zs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
                let mut storeys = 0usize;
                let mut last = f64::NEG_INFINITY;
                for z in zs {
                    if z - last > 0.05 {
                        storeys += 1;
                        last = z;
                    }
                }
                self.log_line(format!(
                    "3D viewpoints: {} ({} points, {} storeys)",
                    name,
                    pts.len(),
                    storeys
                ));
                self.viewpoints = Some((name, pts));
                return Ok(());
            }
        }
        self.mark();
        match self.load_path_inner(path) {
            Ok(()) => Ok(()),
            Err(e) => {
                self.unmark();
                Err(e)
            }
        }
    }

    fn load_path_inner(&mut self, path: &Path) -> Result<(), String> {
        let ext = path.extension().and_then(|e| e.to_str()).unwrap_or("").to_ascii_lowercase();
        let name = path.file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default();
        let before = self.layers.len();
        match ext.as_str() {
            "graph" => {
                let doc = read_graph(path.to_str().ok_or("path is not valid UTF-8")?).map_err(|e| e.to_string())?;
                for (i, map) in doc.shape_graphs.into_iter().enumerate() {
                    let kind = match map.map_type {
                        MapType::Axial | MapType::AllLine => MapKind::Axial,
                        MapType::Segment => MapKind::Segment,
                        MapType::Convex => MapKind::Convex,
                        MapType::Drawing => MapKind::Drawing,
                        _ => MapKind::Other,
                    };
                    let label = if map.name.is_empty() { format!("{} #{}", name, i + 1) } else { map.name.clone() };
                    // A .graph holds several maps over the same streets: the
                    // axial map, one or more segment maps, sometimes a drawing
                    // layer. Drawing them all at once looks like one thick
                    // smear, so only the first starts visible.
                    let first = self.layers.is_empty();
                    self.layers.push(Layer::Shapes(ShapeLayer {
                        name: label,
                        map,
                        kind,
                        visible: first,
                        color_attr: None,
                    }));
                }
                for (layer_name, lines) in doc.drawing_layers {
                    if lines.is_empty() {
                        continue;
                    }
                    let mut map = ShapeMap::new(&layer_name, MapType::Drawing);
                    for l in lines {
                        map.make_line_shape(l);
                    }
                    let first = self.layers.is_empty();
                    self.layers.push(Layer::Shapes(ShapeLayer {
                        name: format!("{} [{}]", layer_name, name),
                        map,
                        kind: MapKind::Drawing,
                        visible: first,
                        color_attr: None,
                    }));
                }
            }
            "dxf" => {
                let drawing = read_dxf(path.to_str().ok_or("path is not valid UTF-8")?).map_err(|e| e.to_string())?;
                for (layer_name, dl) in drawing.layers {
                    if dl.lines.is_empty() && dl.points.is_empty() {
                        continue;
                    }
                    let mut map = ShapeMap::new(&layer_name, MapType::Drawing);
                    for l in dl.lines {
                        map.make_line_shape(l);
                    }
                    for p in dl.points {
                        map.make_point_shape(p);
                    }
                    self.layers.push(Layer::Shapes(ShapeLayer {
                        name: layer_name,
                        map,
                        kind: MapKind::Drawing,
                        visible: true,
                        color_attr: None,
                    }));
                }
            }
            "shp" | "geojson" | "json" => {
                let lines = dmx_io::read_gis_lines(path.to_str().ok_or("path is not valid UTF-8")?)
                    .map_err(|e| e.to_string())?;
                let mut map = ShapeMap::new(&name, MapType::Drawing);
                for line in lines {
                    map.make_line_shape(line);
                }
                if map.shape_count() == 0 {
                    return Err("the file has no line or polygon geometry".into());
                }
                self.layers.push(Layer::Shapes(ShapeLayer {
                    name,
                    map,
                    kind: MapKind::Drawing,
                    visible: true,
                    color_attr: None,
                }));
            }
            "csv" | "tsv" | "txt" => {
                let map = read_lines_csv(path.to_str().ok_or("path is not valid UTF-8")?, MapType::Axial)
                    .map_err(|e| e.to_string())?;
                if map.shape_count() == 0 {
                    return Err("the table has no lines".into());
                }
                let conn = map.attributes.column_index("Connectivity");
                self.layers.push(Layer::Shapes(ShapeLayer {
                    name,
                    map,
                    kind: MapKind::Axial,
                    visible: true,
                    color_attr: conn,
                }));
            }
            _ => return Err(format!("unsupported file type: .{}", ext)),
        }
        if self.layers.len() == before {
            return Err("no maps found in this file".into());
        }
        self.active = before;
        self.pending_fit = true;
        // guess the drawing unit from the geometry, unless the user set it
        if !self.unit_manual {
            // Only a drawing layer carries walls. Axial and segment lines span
            // whole streets, so their length says nothing about the unit.
            let lengths: Vec<f64> = self
                .layers
                .iter()
                .filter_map(|layer| match layer {
                    Layer::Shapes(s) if s.kind == MapKind::Drawing => Some(
                        s.map
                            .shapes
                            .values()
                            .filter(|sh| sh.is_line())
                            .map(|sh| sh.get_length())
                            .collect::<Vec<f64>>(),
                    ),
                    _ => None,
                })
                .flatten()
                .collect();
            let (declared, why) = dmx_io::detect_units(path.to_str().unwrap_or(""));
            if let Some(unit) = declared {
                self.units = Scale::new(unit);
                self.log_line(format!("drawing unit from the file: {} ({})", unit.label(), why));
            } else {
                // nothing in the file says it, so fall back to the geometry
                let typical = percentile_length(&lengths, 0.9);
                let mut extent = 0.0f64;
                for layer in &self.layers {
                    if let Layer::Shapes(s) = layer {
                        extent = extent.max(s.map.region.width().max(s.map.region.height()));
                    }
                }
                if extent > 0.0 {
                    let unit = guess_unit(extent, typical);
                    self.units = Scale::new(unit);
                    self.log_line(format!(
                        "drawing unit guessed: {} ({}; extent {}, typical line {})",
                        unit.label(),
                        why,
                        format_length(self.units.to_metres(extent)),
                        format_length(self.units.to_metres(typical))
                    ));
                }
            }
        }

        // remember where the file came from so the next dialog starts there
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                self.dir = parent.to_path_buf();
            }
        }
        self.log_line(format!("loaded {} ({} layers)", path.display(), self.layers.len() - before));
        Ok(())
    }

    // --------------------------------------------------------------- analyses

    fn parse_radii(text: &str) -> Result<Vec<f64>, String> {
        let mut radii = Vec::new();
        for part in text.split(',') {
            let p = part.trim();
            if p.is_empty() {
                continue;
            }
            if p.eq_ignore_ascii_case("n") {
                radii.push(-1.0);
            } else {
                radii.push(p.parse::<f64>().map_err(|_| format!("bad radius: {}", p))?);
            }
        }
        if radii.is_empty() {
            radii.push(-1.0);
        }
        Ok(radii)
    }

    pub fn run_axial(&mut self) -> Result<(), String> {
        self.mark();
        match self.run_axial_inner() {
            Ok(()) => Ok(()),
            Err(e) => {
                self.unmark();
                Err(e)
            }
        }
    }

    fn run_axial_inner(&mut self) -> Result<(), String> {
        self.focus_analysis_layer()?;
        let radii = Self::parse_radii(&self.analysis.radii)?
            .into_iter()
            .map(|r| if r < 0.0 { -1 } else { r as i32 })
            .collect::<Vec<i32>>();
        let opts = AxialOptions {
            radii,
            choice: self.analysis.choice,
            full_output: self.analysis.full,
            simple_version: false,
            local: self.analysis.local,
            weighted_measure_col: None,
        };
        let n = self.active_shape().map(|l| l.map.shape_count()).unwrap_or(0);
        if n == 0 {
            return Err("the active map has no shapes".into());
        }

        // a small map finishes instantly; a big one goes to a worker
        if n <= Self::AXIAL_BACKGROUND_LINES {
            let layer = self.active_shape_mut().ok_or("select a vector map first")?;
            layer.map.make_connections();
            axial_integration(&mut layer.map, &opts);
            layer.color_attr = layer.map.attributes.column_index("Integration [HH]");
            let name = layer.name.clone();
            self.log_line(format!("axial analysis: {} lines ({})", n, name));
            return Ok(());
        }

        let index = self.active;
        let mut map = {
            let layer = self.active_shape().ok_or("select a vector map first")?;
            let mut copy = layer.map.clone();
            copy.make_connections();
            copy
        };
        let (tx, rx) = std::sync::mpsc::channel::<JobMessage>();
        let progress_tx = std::sync::Arc::new(std::sync::Mutex::new(tx.clone()));
        std::thread::spawn(move || {
            let sink = std::sync::Arc::clone(&progress_tx);
            axial_integration_with(&mut map, &opts, move |done, total| {
                if let Ok(channel) = sink.lock() {
                    let _ = channel.send(JobMessage::Progress(0.95 * done as f32 / total.max(1) as f32));
                }
            });
            let _ = tx.send(JobMessage::Done(JobOutcome::Axial(map)));
        });
        self.job = Some(Job {
            rx,
            label: format!("axial {} lines", n),
            kind: JobKind::Axial { layer: index },
            progress: 0.0,
            estimate_s: Self::estimate_axial_seconds(n),
            started: std::time::Instant::now(),
        });
        self.log_line(format!("analysing {} axial lines on a background thread", n));
        Ok(())
    }

    pub fn run_segment(&mut self) -> Result<(), String> {
        self.mark();
        match self.run_segment_inner() {
            Ok(()) => Ok(()),
            Err(e) => {
                self.unmark();
                Err(e)
            }
        }
    }

    fn run_segment_inner(&mut self) -> Result<(), String> {
        self.focus_analysis_layer()?;
        let radii = Self::parse_radii(&self.analysis.radii)?;
        let weight = match self.analysis.seg_weight {
            1 => WeightType::Topological,
            2 => WeightType::Metric,
            _ => WeightType::Angular,
        };
        let mut radii = radii;
        // a metric radius is a distance: metres in the panel, drawing units here
        if weight == WeightType::Metric {
            for r in radii.iter_mut() {
                if *r > 0.0 {
                    *r = self.units.from_metres(*r);
                }
            }
        }
        if weight == WeightType::Angular && self.analysis.degrees {
            for r in radii.iter_mut() {
                if *r > 0.0 {
                    *r /= 90.0;
                }
            }
        }
        let (lines, region) = {
            let layer = self.active_shape().ok_or("select a vector map first")?;
            let lines: Vec<Line> = layer.map.shapes.values().filter(|s| s.is_line()).map(|s| s.get_line()).collect();
            (lines, layer.map.region)
        };
        if lines.is_empty() {
            return Err("the active map has no lines".into());
        }
        let options = SegmentOptions { weight, radii, choice: self.analysis.choice, full_output: true };
        let weight_index = self.analysis.seg_weight;

        // a small map finishes instantly; a big one goes to a worker
        if lines.len() <= Self::SEGMENT_BACKGROUND_LINES {
            let mut seg = make_segment_map(&lines, region, 0.0);
            if seg.shape_count() == 0 {
                return Err("no segments were produced (lines do not intersect)".into());
            }
            segment_analysis(&mut seg, &options);
            self.push_segment_layer(seg, weight_index);
            return Ok(());
        }

        let line_count = lines.len();
        let (tx, rx) = std::sync::mpsc::channel::<JobMessage>();
        let progress_tx = std::sync::Arc::new(std::sync::Mutex::new(tx.clone()));
        std::thread::spawn(move || {
            let mut seg = make_segment_map(&lines, region, 0.0);
            if seg.shape_count() > 0 {
                let sink = std::sync::Arc::clone(&progress_tx);
                segment_analysis_with(&mut seg, &options, move |done, total| {
                    if let Ok(channel) = sink.lock() {
                        // building the map is the first half of the work
                        let fraction = 0.5 + 0.45 * done as f32 / total.max(1) as f32;
                        let _ = channel.send(JobMessage::Progress(fraction));
                    }
                });
            }
            let _ = tx.send(JobMessage::Done(JobOutcome::Segment(seg)));
        });
        self.job = Some(Job {
            rx,
            label: format!("segments from {} lines", line_count),
            kind: JobKind::Segment { weight: weight_index },
            progress: 0.0,
            estimate_s: Self::estimate_segment_seconds(line_count),
            started: std::time::Instant::now(),
        });
        self.log_line(format!("analysing {} lines on a background thread", line_count));
        Ok(())
    }

    /// Add an analysed segment map as the new active layer.
    fn push_segment_layer(&mut self, map: ShapeMap, weight_index: usize) {
        if map.shape_count() == 0 {
            self.log_line("no segments were produced (lines do not intersect)");
            return;
        }
        let mut layer = ShapeLayer {
            name: format!("Segment ({})", self.layers.len() + 1),
            map,
            kind: MapKind::Segment,
            visible: true,
            color_attr: None,
        };
        layer.color_attr = layer.map.attributes.column_index(match weight_index {
            1 => "Topological Mean Depth",
            2 => "Metric Mean Depth",
            _ => "Angular Integration [HH]",
        });
        let n = layer.map.shape_count();
        self.layers.push(Layer::Shapes(layer));
        self.active = self.layers.len() - 1;
        self.log_line(format!("segment analysis: {} segments", n));
    }

    /// Smallest VGA grid the UI accepts, in metres.
    pub const MIN_GRID_M: f64 = 0.1;

    pub fn run_vga(&mut self) -> Result<(), String> {
        self.mark();
        match self.run_vga_inner() {
            Ok(()) => Ok(()),
            Err(e) => {
                self.unmark();
                Err(e)
            }
        }
    }

    /// Walls of every visible drawing layer: a plan split over layers (outer
    /// boundary, shop blocks, escalator blocks) still yields the real walkable
    /// space with its planar obstacles.
    fn visible_wall_lines(&self) -> Option<(Vec<Line>, Region)> {
        let mut lines: Vec<Line> = Vec::new();
        let mut region: Option<Region> = None;
        for layer in &self.layers {
            if !layer.visible() {
                continue;
            }
            let Layer::Shapes(l) = layer else { continue };
            if l.kind != MapKind::Drawing {
                continue;
            }
            for s in l.map.shapes.values() {
                if s.is_line() {
                    lines.push(s.get_line());
                } else if s.points.len() >= 2 {
                    let n = s.points.len();
                    let edges = if s.is_poly() { n } else { n - 1 };
                    for k in 0..edges {
                        let a = s.points[k];
                        let b = s.points[(k + 1) % n];
                        lines.push(Line::from_xy(a.x, a.y, b.x, b.y));
                    }
                }
            }
            if !l.map.region.empty() {
                region = Some(match region {
                    Some(r) => r.union(&l.map.region),
                    None => l.map.region,
                });
            }
        }
        let region = region?;
        if lines.is_empty() { None } else { Some((lines, region)) }
    }

    fn run_vga_inner(&mut self) -> Result<(), String> {
        self.focus_analysis_layer()?;
        let grid_m = self.analysis.grid_m as f64;
        if grid_m < Self::MIN_GRID_M {
            return Err(format!("the VGA grid is at least 0.1 m (now {})", format_length(grid_m)));
        }
        let grid = self.units.from_metres(grid_m);
        let (lines, extent) = match self.visible_wall_lines() {
            Some(v) => v,
            None => {
                let layer = self.active_shape().ok_or("select a vector map first")?;
                let lines: Vec<Line> = layer
                    .map
                    .shapes
                    .values()
                    .filter(|s| s.is_line())
                    .map(|s| s.get_line())
                    .collect();
                (lines, layer.map.region)
            }
        };
        if lines.is_empty() {
            return Err("the active map has no walls".into());
        }
        // a selected rectangle limits the grid to that area
        let region = match self.analysis.vga_region {
            Some(r) if !r.empty() => r,
            _ => extent,
        };
        // Build the grid. If the picked space needs more points than an
        // interactive run can take, coarsen it instead of refusing: the user
        // asked to analyse that space, so fit it rather than fail.
        let mut grid = grid;
        let mut attempts = 0;
        let (mut pm, seeded, snapped, count) = loop {
            let mut candidate = PointMap::new(region, grid, Point2f::default());
            candidate.set_blockers(lines.clone());
            // With a seed, fill only the connected space around it, which is
            // what a click on the plan selects. Otherwise take the largest one.
            let mut snapped_here = false;
            let seeded_here = match self.analysis.vga_seed {
                Some(seed) => {
                    if candidate.make_points_from_seed(seed) {
                        true
                    } else if let Some(near) = Self::nearest_open_cell(&candidate, seed) {
                        // the click landed on a wall: use the space behind it
                        snapped_here = true;
                        self.analysis.vga_seed = Some(near);
                        candidate.make_points_from_seed(near)
                    } else {
                        false
                    }
                }
                None => false,
            };
            if !seeded_here {
                candidate.make_points_largest();
            }
            let filled = candidate.filled_count();
            if filled == 0 || filled <= Self::MAX_INTERACTIVE_POINTS || attempts >= 6 {
                break (candidate, seeded_here, snapped_here, filled);
            }
            grid *= Self::coarsen_ratio(filled, Self::MAX_INTERACTIVE_POINTS);
            attempts += 1;
            self.log_line(format!(
                "{} points is too many for an interactive run, coarsening the grid to {}",
                filled,
                format_length(self.units.to_metres(grid))
            ));
        };
        let grid_m = self.units.to_metres(grid);
        if count == 0 {
            return Err("the grid has no free points (try a finer spacing)".into());
        }
        if seeded {
            self.log_line(format!(
                "filled {} points in the picked space{}",
                count,
                if snapped { " (snapped off a wall)" } else { "" }
            ));
        }
        // A visibility graph is quadratic, so a few thousand points already take
        // minutes. Big runs go to a worker thread and the window stays usable;
        // the cap only exists to keep memory bounded.

        let radius = self.analysis.vga_radius.trim();
        let mode = match self.analysis.vga_mode {
            1 => VgaMode::VisualLocal,
            // a metric radius is a distance in metres, a visual one counts steps
            2 => VgaMode::Metric {
                radius: if radius.eq_ignore_ascii_case("n") {
                    -1.0
                } else {
                    self.units.parse_length(radius).map_err(|e| format!("radius: {}", e))?
                },
            },
            _ => VgaMode::VisualGlobal {
                radius: if radius.eq_ignore_ascii_case("n") {
                    -1
                } else {
                    radius.parse().map_err(|_| "the visual radius counts grid steps")?
                },
            },
        };
        let options = VgaOptions { mode, simple_version: false };
        let mode_index = self.analysis.vga_mode;
        let started = std::time::Instant::now();

        if count <= 1200 {
            // small enough to finish within a frame or two
            pm.build_visibility_graph();
            let graph_ms = started.elapsed().as_millis();
            vga_analysis(&mut pm, &options);
            self.finish_vga(pm, graph_ms, grid_m, count, mode_index);
            return Ok(());
        }

        let (tx, rx) = std::sync::mpsc::channel::<JobMessage>();
        let progress_tx = std::sync::Arc::new(std::sync::Mutex::new(tx.clone()));
        std::thread::spawn(move || {
            let sink = std::sync::Arc::clone(&progress_tx);
            pm.build_visibility_graph_with(move |done, total| {
                if let Ok(channel) = sink.lock() {
                    // the graph is most of the work; leave room for the analysis
                    let fraction = 0.9 * done as f32 / total.max(1) as f32;
                    let _ = channel.send(JobMessage::Progress(fraction));
                }
            });
            let graph_ms = started.elapsed().as_millis();
            let _ = tx.send(JobMessage::Progress(0.95));
            vga_analysis(&mut pm, &options);
            let _ = tx.send(JobMessage::Done(JobOutcome::Points(pm, graph_ms)));
        });
        self.job = Some(Job {
            rx,
            label: format!("VGA {} points at {}", count, format_length(grid_m)),
            kind: JobKind::Vga { grid_m, count, mode: mode_index },
            progress: 0.0,
            estimate_s: Self::estimate_seconds(count),
            started: std::time::Instant::now(),
        });
        self.log_line(format!(
            "analysing {} points on a background thread (about {:.0} s), the window stays usable",
            count,
            Self::estimate_seconds(count)
        ));
        Ok(())
    }

    /// Pick up a finished background analysis. Returns true when one was applied.
    pub fn poll_job(&mut self) -> bool {
        let mut job = match self.job.take() {
            Some(job) => job,
            None => return false,
        };
        loop {
            match job.rx.try_recv() {
                Ok(JobMessage::Progress(fraction)) => {
                    job.progress = fraction.clamp(0.0, 1.0);
                }
                Ok(JobMessage::Done(outcome)) => {
                    self.apply_job(job.kind, outcome);
                    return true;
                }
                Err(std::sync::mpsc::TryRecvError::Empty) => {
                    self.job = Some(job);
                    return false;
                }
                Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                    self.log_line("the analysis worker stopped before it finished");
                    return true;
                }
            }
        }
    }

    fn apply_job(&mut self, kind: JobKind, outcome: JobOutcome) {
        match (kind, outcome) {
            (JobKind::Vga { grid_m, count, mode }, JobOutcome::Points(map, graph_ms)) => {
                self.finish_vga(map, graph_ms, grid_m, count, mode);
            }
            (JobKind::Axial { layer }, JobOutcome::Axial(map)) => {
                let lines = map.shape_count();
                if let Some(Layer::Shapes(target)) = self.layers.get_mut(layer) {
                    target.color_attr = map.attributes.column_index("Integration [HH]");
                    target.map = map;
                }
                self.log_line(format!("axial analysis: {} lines", lines));
            }
            (JobKind::Segment { weight }, JobOutcome::Segment(map)) => {
                self.push_segment_layer(map, weight);
            }
            _ => self.log_line("an analysis finished with an unexpected result"),
        }
    }

    fn finish_vga(&mut self, pm: PointMap, graph_ms: u128, grid_m: f64, count: usize, mode_index: usize) {
        let spacing = pm.spacing;
        let mut layer = PointLayer {
            name: format!("VGA {}", format_length(grid_m)),
            map: pm,
            visible: true,
            color_attr: None,
        };
        layer.color_attr = layer.map.attributes.column_index(match mode_index {
            1 => "Visual Clustering Coefficient",
            2 => "Metric Mean Shortest-Path Distance",
            _ => "Visual Integration [HH]",
        });
        self.layers.push(Layer::Points(layer));
        self.active = self.layers.len() - 1;
        self.log_line(format!(
            "VGA: {} points at spacing {} ({:.4} {}) (visibility graph {} ms)",
            count,
            format_length(grid_m),
            spacing,
            self.units.unit.label(),
            graph_ms
        ));
    }

    /// Eye-level z of every storey of the loaded viewpoints, ascending.
    pub fn storey_eye_z(&self) -> Vec<f64> {
        let Some((_, pts)) = &self.viewpoints else { return Vec::new() };
        let mut zs: Vec<f64> = pts.iter().map(|p| p[2]).collect();
        zs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let mut out: Vec<f64> = Vec::new();
        for z in zs {
            if out.last().map(|&l| (z - l).abs() > 0.05).unwrap_or(true) {
                out.push(z);
            }
        }
        out
    }

    /// Nearest walkable viewpoint of `storey` to the plan point `p`.
    fn nearest_viewpoint(&self, p: Point2f, storey: usize) -> Option<[f64; 3]> {
        let eyes = self.storey_eye_z();
        let target = *eyes.get(storey)?;
        let (_, pts) = self.viewpoints.as_ref()?;
        let mut best: Option<([f64; 3], f64)> = None;
        for q in pts {
            if (q[2] - target).abs() > 0.06 {
                continue;
            }
            let d = (q[0] - p.x).powi(2) + (q[1] - p.y).powi(2);
            if best.map(|(_, bd)| d < bd).unwrap_or(true) {
                best = Some((*q, d));
            }
        }
        best.map(|(q, _)| q)
    }

    /// Nearest walkable 2D cell of the current grid (walls of all visible
    /// drawing layers) to the plan point `p`, within three grid steps.
    fn nearest_walkable_2d(&self, p: Point2f) -> Option<Point2f> {
        let (lines, extent) = self.visible_wall_lines()?;
        let grid_m = self.analysis.grid_m as f64;
        if grid_m < Self::MIN_GRID_M {
            return None;
        }
        let grid = self.units.from_metres(grid_m);
        let region = match self.analysis.vga_region {
            Some(r) if !r.empty() => r,
            _ => extent,
        };
        let mut map = PointMap::new(region, grid, Point2f::default());
        map.set_blockers(lines);
        if let Some(seed) = self.analysis.vga_seed {
            if !map.make_points_from_seed(seed) {
                map.make_points_largest();
            }
        } else {
            map.make_points_largest();
        }
        let mut best: Option<(Point2f, f64)> = None;
        for idx in map.filled_indices() {
            let (c, r) = map.col_row(idx);
            let q = map.point_location(c, r);
            let d = (q.x - p.x).powi(2) + (q.y - p.y).powi(2);
            if best.map(|(_, bd)| d < bd).unwrap_or(true) {
                best = Some((q, d));
            }
        }
        best.filter(|(_, d)| d.sqrt() <= 3.0 * grid).map(|(q, _)| q)
    }

    /// Handle a click on the 2D plan while a crowd placement mode is armed.
    pub fn pick_at(&mut self, world: Point2f) {
        let Some(mode) = self.pick else { return };
        let append = |text: &mut String, item: String| {
            let t = text.trim().trim_end_matches(';').to_string();
            *text = if t.is_empty() { item } else { format!("{};{}", t, item) };
        };
        match mode {
            Pick::Seed2d => match self.nearest_walkable_2d(world) {
                Some(q) => {
                    append(&mut self.crowd_panel.seeds, format!("{:.2},{:.2}", q.x, q.y));
                    self.log_line(format!("crowd door (2D seed) at {:.1}, {:.1}", q.x, q.y));
                }
                None => self.log_line(format!(
                    "no walkable 2D cell near the click at {:.1}, {:.1} (open a drawing first)",
                    world.x, world.y
                )),
            },
            Pick::Seed3d => {
                let storey = self.crowd_panel.storey;
                match self.nearest_viewpoint(world, storey) {
                    Some(q) => {
                        append(&mut self.crowd_panel.seeds3d, format!("{:.2},{:.2},{:.2}", q[0], q[1], q[2]));
                        self.log_line(format!(
                            "crowd door (3D seed, storey {}) at {:.1}, {:.1}, {:.1}",
                            storey + 1,
                            q[0],
                            q[1],
                            q[2]
                        ));
                    }
                    None => self.log_line("no 3D viewpoints loaded on that storey (open the mesh and viewpoints CSV first)"),
                }
            }
            Pick::Transport => {
                let eyes = self.storey_eye_z();
                let pairs = storey_pairs(eyes.len());
                if eyes.is_empty() || pairs.is_empty() {
                    self.log_line("vertical transport needs two different storeys (load the mesh and viewpoints first)");
                    return;
                }
                let (fa, fb) = pairs[self.crowd_panel.pair % pairs.len()];
                let kind = self.crowd_panel.transport_kind.min(2) as u8;
                let radius = self.units.from_metres(1.8);
                let label = ["stair", "escalator", "lift"][kind as usize];
                match self.transport_start {
                    None => {
                        // first click: the landing on the "from" storey
                        let (x, y) = match self.nearest_viewpoint(world, fa) {
                            Some(q) => (q[0], q[1]),
                            None => (world.x, world.y),
                        };
                        self.transport_start = Some((fa as u16, fb as u16, x, y));
                        self.log_line(format!(
                            "{}: landing on storey {} at {:.1}, {:.1}; now click its landing on storey {}",
                            label,
                            fa + 1,
                            x,
                            y,
                            fb + 1
                        ));
                    }
                    Some((fa0, fb0, x, y)) => {
                        // second click: the landing on the "to" storey (may sit
                        // at a different plan position than the first one)
                        let (x2, y2) = match self.nearest_viewpoint(world, fb0 as usize) {
                            Some(q) => (q[0], q[1]),
                            None => (world.x, world.y),
                        };
                        self.transports.push(Transport {
                            kind,
                            x,
                            y,
                            x2,
                            y2,
                            radius,
                            floor_a: fa0,
                            floor_b: fb0,
                        });
                        self.transport_start = None;
                        self.log_line(format!(
                            "{} placed: storey {} at {:.1}, {:.1} <-> storey {} at {:.1}, {:.1}",
                            label,
                            fa0 + 1,
                            x,
                            y,
                            fb0 + 1,
                            x2,
                            y2
                        ));
                    }
                }
            }
        }
    }

    // ------------------------------------------------------------------ crowd

    /// Run the 2D crowd exploration on the active drawing and add a
    /// "Crowd Visits" point layer plus the animation state.
    pub fn run_crowd(&mut self) -> Result<(), String> {
        self.mark();
        match self.run_crowd_inner() {
            Ok(()) => Ok(()),
            Err(e) => {
                self.unmark();
                Err(e)
            }
        }
    }

    fn run_crowd_inner(&mut self) -> Result<(), String> {
        self.focus_analysis_layer()?;
        let grid_m = self.analysis.grid_m as f64;
        if grid_m < Self::MIN_GRID_M {
            return Err(format!("the crowd grid is at least 0.1 m (now {})", format_length(grid_m)));
        }
        let grid_units = self.units.from_metres(grid_m);
        let (lines, extent) = match self.visible_wall_lines() {
            Some(v) => v,
            None => {
                let layer = self.active_shape().ok_or("select a vector map first")?;
                let lines: Vec<Line> = layer
                    .map
                    .shapes
                    .values()
                    .filter(|s| s.is_line())
                    .map(|s| s.get_line())
                    .collect();
                (lines, layer.map.region)
            }
        };
        if lines.is_empty() {
            return Err("the active map has no walls".into());
        }
        let region = match self.analysis.vga_region {
            Some(r) if !r.empty() => r,
            _ => extent,
        };
        // Grid capped like VGA: coarsen instead of refusing a huge drawing.
        let mut grid = grid_units;
        let mut attempts = 0;
        let (map, grid_used, count) = loop {
            let mut candidate = PointMap::new(region, grid, Point2f::default());
            candidate.set_blockers(lines.clone());
            let filled = match self.analysis.vga_seed {
                Some(seed) => {
                    if candidate.make_points_from_seed(seed) {
                        candidate.filled_count()
                    } else {
                        candidate.make_points_largest()
                    }
                }
                None => candidate.make_points_largest(),
            };
            if filled == 0 || filled <= Self::MAX_INTERACTIVE_POINTS || attempts >= 6 {
                break (candidate, grid, filled);
            }
            grid *= Self::coarsen_ratio(filled, Self::MAX_INTERACTIVE_POINTS);
            attempts += 1;
            self.log_line(format!(
                "{} points is too many for an interactive crowd run, coarsening the grid to {}",
                filled,
                format_length(self.units.to_metres(grid))
            ));
        };
        if count == 0 {
            return Err("the grid has no walkable points (try a finer spacing)".into());
        }
        let grid_m_used = self.units.to_metres(grid_used);
        let mut display = map.clone();
        let space = PlanSpace2d::from_filled(map);

        // options from the panel
        let num = |s: &str, name: &str| -> Result<f64, String> {
            s.trim().parse::<f64>().map_err(|_| format!("bad {}: '{}'", name, s))
        };
        let panel = &self.crowd_panel;
        let mut opts = CrowdOptions::default();
        opts.timesteps = num(&panel.timesteps, "timesteps")?.round().max(1.0) as usize;
        opts.release_rate = num(&panel.release_rate, "release rate")?.max(0.0);
        opts.lifetime = num(&panel.lifetime, "lifetime")?.round().max(0.0) as usize;
        opts.rule = [
            VisualRule::Los,
            VisualRule::Standard,
            VisualRule::Occ,
            VisualRule::OccMemory,
        ][panel.rule.min(3)];
        opts.fov_deg = num(&panel.fov, "FOV")?.clamp(1.0, 360.0);
        // panel lengths are metres; the space works in drawing units
        opts.view_max = self.units.from_metres(60.0);
        opts.explore_weight = num(&panel.explore_weight, "explore weight")?.max(0.0);
        opts.explore_horizon = self.units.from_metres(10.0);
        opts.avoid_radius = self.units.from_metres(num(&panel.avoid_radius, "avoid radius")?.max(0.0));
        opts.seed_radius = self.units.from_metres(0.25);
        opts.seed = panel
            .seed
            .trim()
            .parse::<u64>()
            .map_err(|_| "bad PRNG seed (integer expected)".to_string())?;
        opts.record_trails = true;

        // release gates: typed coordinates or four extremal walkable cells
        let snap = 3.0 * grid_used;
        let txt = panel.seeds.trim();
        let mut seeds: Vec<[f64; 3]> = Vec::new();
        if txt.is_empty() {
            let cells = space.cells();
            let mut picks: Vec<usize> = Vec::new();
            for mode in 0..4 {
                let mut best = 0usize;
                let mut bv = f64::INFINITY;
                for (i, c) in cells.iter().enumerate() {
                    let v = match mode {
                        0 => c.pos[0] + c.pos[1],
                        1 => -(c.pos[0] + c.pos[1]),
                        2 => c.pos[0] - c.pos[1],
                        _ => c.pos[1] - c.pos[0],
                    };
                    if v < bv {
                        bv = v;
                        best = i;
                    }
                }
                if !picks.contains(&best) {
                    picks.push(best);
                }
            }
            for p in picks {
                seeds.push(cells[p].pos);
            }
        } else {
            for part in txt.split(';') {
                let p = part.trim();
                if p.is_empty() {
                    continue;
                }
                let vals: Vec<f64> = p
                    .split(',')
                    .map(|t| t.trim().parse::<f64>().map_err(|_| format!("bad seed '{}'", p)))
                    .collect::<std::result::Result<Vec<_>, _>>()?;
                if vals.len() < 2 {
                    return Err(format!("seed '{}' needs x,y", p));
                }
                let sd = [vals[0], vals[1], 0.0];
                match snap_seed(&space, sd, snap) {
                    Some((_, pos)) => seeds.push(pos),
                    None => {
                        return Err(format!(
                            "seed ({:.1}, {:.1}) is not on a walkable cell",
                            sd[0], sd[1]
                        ))
                    }
                }
            }
        }
        opts.seeds = seeds;

        let res = simulate_crowd(&space, &opts);

        // point layer coloured by visits
        let col = display.attributes.insert_or_reset_column("Crowd Visits");
        for (ci, &idx) in display.filled_indices().iter().enumerate() {
            display.attributes.add_row(idx as i32);
            let v = res.visits.get(ci).copied().unwrap_or(0) as f32;
            display.attributes.set(idx as i32, col, Value::Float(v));
        }
        let cells_pos: Vec<[f64; 3]> = space.cells().iter().map(|c| c.pos).collect();
        let coverage = res.coverage_curve.last().copied().unwrap_or(0.0);
        self.layers.push(Layer::Points(PointLayer {
            name: format!("Crowd {}", format_length(grid_m_used)),
            map: display,
            visible: true,
            color_attr: Some(col),
        }));
        self.active = self.layers.len() - 1;
        let run = CrowdRun {
            cells: cells_pos,
            visits: res.visits.clone(),
            trails: res.trails.clone(),
            timesteps: opts.timesteps,
            released: res.released,
            moves: res.moves,
            visits_total: res.visits_total,
            coverage,
            grid_m: grid_m_used,
            play_pos: 0.0,
            playing: true,
            speed: 60.0,
            seeds: opts.seeds.clone(),
            elevated: false,
            portals: Vec::new(),
            floor_z: Vec::new(),
        };
        self.log_line(format!(
            "crowd: {} agents released (Poisson {:.2}/step, lifetime {}), {} moves, {} visits, coverage {:.1}%",
            res.released,
            opts.release_rate,
            opts.lifetime,
            res.moves,
            res.visits_total,
            coverage * 100.0
        ));
        self.crowd = Some(run);
        Ok(())
    }

    /// Run the 3D crowd model (`agent3d`) on the loaded mesh and viewpoints:
    /// storeys, escalator portals, omnidirectional 3D isovist and crowd
    /// avoidance. The result replaces the animation state and switches the
    /// canvas to the 3D view.
    pub fn run_crowd_3d(&mut self) -> Result<(), String> {
        let (mesh, mesh_name) = match &self.mesh {
            Some(m) => (m.mesh.clone(), m.name.clone()),
            None => return Err("open a 3D mesh (.obj) first".into()),
        };
        let viewpoints = match &self.viewpoints {
            Some((_, p)) => p.clone(),
            None => return Err("open the eye-level viewpoints CSV (x, y, z) first".into()),
        };
        let space = MeshSpace3d::new(mesh, &viewpoints)?;
        let storeys = space.floor_count();
        let spacing = space.spacing();
        let num = |s: &str, what: &str| -> Result<f64, String> {
            s.trim().parse::<f64>().map_err(|_| format!("bad {}: '{}'", what, s))
        };
        let panel = &self.crowd_panel;
        let mut opts = CrowdOptions::default();
        opts.timesteps = num(&panel.timesteps, "timesteps")?.round().max(1.0) as usize;
        opts.release_rate = num(&panel.release_rate, "release rate")?.max(0.0);
        opts.lifetime = num(&panel.lifetime, "lifetime")?.round().max(0.0) as usize;
        opts.rule = [
            VisualRule::Los,
            VisualRule::Standard,
            VisualRule::Occ,
            VisualRule::OccMemory,
        ][panel.rule.min(3)];
        opts.fov_deg = num(&panel.fov, "FOV")?.clamp(1.0, 360.0);
        // panel lengths are metres; the mesh works in drawing units
        opts.view_max = self.units.from_metres(60.0);
        opts.explore_weight = num(&panel.explore_weight, "explore weight")?.max(0.0);
        opts.explore_horizon = self.units.from_metres(10.0);
        opts.avoid_radius = self.units.from_metres(num(&panel.avoid_radius, "avoid radius")?.max(0.0));
        opts.seed_radius = self.units.from_metres(0.25);
        opts.seed = panel
            .seed
            .trim()
            .parse::<u64>()
            .map_err(|_| "bad PRNG seed (integer expected)".to_string())?;
        opts.record_trails = true;

        // storey links x,y,radius,from,to (1-based storeys)
        let mut portals: Vec<Portal> = Vec::new();
        for part in panel.portals.split(';') {
            let t = part.trim();
            if t.is_empty() {
                continue;
            }
            let vals: Vec<f64> = t
                .split(',')
                .map(|v| v.trim().parse::<f64>().map_err(|_| format!("bad portal '{}'", t)))
                .collect::<Result<Vec<_>, _>>()?;
            if vals.len() != 5 && vals.len() != 7 {
                return Err(format!(
                    "portal '{}' needs x,y,radius,from_floor,to_floor or ...,x2,y2",
                    t
                ));
            }
            let (fa, fb) = (vals[3].round(), vals[4].round());
            if (vals[3] - fa).abs() > 1e-6
                || (vals[4] - fb).abs() > 1e-6
                || fa < 1.0
                || fb < 1.0
                || fa > storeys as f64
                || fb > storeys as f64
            {
                return Err(format!("portal '{}': storeys are 1..{}", t, storeys));
            }
            if vals[2] <= 0.0 {
                return Err(format!("portal '{}': radius must be positive", t));
            }
            let (x2, y2) = if vals.len() == 7 { (vals[5], vals[6]) } else { (vals[0], vals[1]) };
            portals.push(Portal {
                x: vals[0],
                y: vals[1],
                x2,
                y2,
                radius: vals[2],
                floor_a: fa as u16 - 1,
                floor_b: fb as u16 - 1,
            });
        }
        // stairs / escalators / lifts drawn on the plan are storey portals too
        for m in &self.transports {
            if (m.floor_a as usize) < storeys && (m.floor_b as usize) < storeys && m.floor_a != m.floor_b {
                portals.push(Portal {
                    x: m.x,
                    y: m.y,
                    x2: m.x2,
                    y2: m.y2,
                    radius: m.radius,
                    floor_a: m.floor_a,
                    floor_b: m.floor_b,
                });
            }
        }
        opts.portals = portals;

        // release gates: typed eye-level points or extreme walkable cells
        let snap = self.units.from_metres(5.0).max(2.0 * spacing);
        let mut seeds: Vec<[f64; 3]> = Vec::new();
        let txt = panel.seeds3d.trim();
        if txt.is_empty() {
            let cells = space.cells();
            let mut picks: Vec<usize> = Vec::new();
            for mode in 0..4 {
                let mut best = 0usize;
                let mut bv = f64::INFINITY;
                for (i, c) in cells.iter().enumerate() {
                    let v = match mode {
                        0 => c.pos[0] + c.pos[1],
                        1 => -(c.pos[0] + c.pos[1]),
                        2 => c.pos[0] - c.pos[1],
                        _ => c.pos[1] - c.pos[0],
                    };
                    if v < bv {
                        bv = v;
                        best = i;
                    }
                }
                if !picks.contains(&best) {
                    picks.push(best);
                }
            }
            for p in picks {
                seeds.push(cells[p].pos);
            }
        } else {
            for part in txt.split(';') {
                let t = part.trim();
                if t.is_empty() {
                    continue;
                }
                let vals: Vec<f64> = t
                    .split(',')
                    .map(|v| v.trim().parse::<f64>().map_err(|_| format!("bad seed '{}'", t)))
                    .collect::<Result<Vec<_>, _>>()?;
                if vals.len() < 3 {
                    return Err(format!("3D seed '{}' needs x,y,z (eye level)", t));
                }
                match snap_seed(&space, [vals[0], vals[1], vals[2]], snap) {
                    Some((_, pos)) => seeds.push(pos),
                    None => {
                        return Err(format!(
                            "3D seed ({:.1}, {:.1}, {:.1}) is not on a walkable cell",
                            vals[0], vals[1], vals[2]
                        ))
                    }
                }
            }
        }
        if seeds.is_empty() {
            return Err("no release seeds for the 3D crowd".into());
        }
        opts.seeds = seeds;

        let res = simulate_crowd(&space, &opts);
        let eye = self.units.from_metres(1.6);
        let mut floor_z = vec![f64::NAN; storeys];
        for c in space.cells() {
            let f = c.floor as usize;
            if f < storeys && floor_z[f].is_nan() {
                // eye-level cells minus eye height = slab level of the storey
                floor_z[f] = c.pos[2] - eye;
            }
        }
        for z in floor_z.iter_mut() {
            if z.is_nan() {
                *z = 0.0;
            }
        }
        let coverage = res.coverage_curve.last().copied().unwrap_or(0.0);
        let run = CrowdRun {
            cells: space.cells().iter().map(|c| c.pos).collect(),
            visits: res.visits.clone(),
            trails: res.trails.clone(),
            timesteps: opts.timesteps,
            released: res.released,
            moves: res.moves,
            visits_total: res.visits_total,
            coverage,
            grid_m: self.units.to_metres(spacing),
            play_pos: 0.0,
            playing: true,
            speed: 60.0,
            seeds: opts.seeds.clone(),
            elevated: true,
            portals: opts.portals.clone(),
            floor_z,
        };
        self.log_line(format!(
            "crowd3d [{}]: {} storeys, {} cells, {} agents released, {} moves, {} visits, coverage {:.1}%, {} portals ({} transfers)",
            mesh_name,
            storeys,
            res.cells,
            res.released,
            res.moves,
            res.visits_total,
            coverage * 100.0,
            opts.portals.len(),
            res.portal_transfers.iter().sum::<u64>()
        ));
        self.crowd = Some(run);
        self.view3d = true;
        self.cam3d.fitted = false;
        Ok(())
    }

    pub fn run_isovist(&mut self, point: Point2f) -> Result<(), String> {
        self.mark();
        match self.run_isovist_inner(point) {
            Ok(()) => Ok(()),
            Err(e) => {
                self.unmark();
                Err(e)
            }
        }
    }

    fn run_isovist_inner(&mut self, point: Point2f) -> Result<(), String> {
        self.focus_analysis_layer()?;
        let (lines, region) = {
            let layer = self.active_shape().ok_or("select a vector map first")?;
            let lines: Vec<Line> = layer.map.shapes.values().filter(|s| s.is_line()).map(|s| s.get_line()).collect();
            (lines, layer.map.region)
        };
        if lines.is_empty() {
            return Err("the active map has no walls".into());
        }
        let iso = Isovist::new(point, &lines, region, 0.0, 0.0);
        if iso.polygon.len() < 3 {
            return Err("the point is not enclosed by the drawing".into());
        }
        let area = iso.area;
        let perimeter = iso.perimeter;
        self.isovist = Some(iso.clone());
        let mut map = ShapeMap::new("Isovist", MapType::Data);
        map.make_poly_shape(iso.polygon, false);
        self.layers.push(Layer::Shapes(ShapeLayer {
            name: format!("Isovist ({:.1}, {:.1})", point.x, point.y),
            map,
            kind: MapKind::Other,
            visible: true,
            color_attr: None,
        }));
        let k = self.units.metres_per_unit();
        self.log_line(format!(
            "isovist: area {}, perimeter {}",
            format_area(area * k * k),
            format_length(perimeter * k)
        ));
        Ok(())
    }

    // ---------------------------------------------------------------- exports

    pub fn export_active_csv(&self, path: &Path) -> Result<(), String> {
        let delim = if path.to_string_lossy().to_ascii_lowercase().ends_with(".tsv") {
            Delimiter::Tab
        } else {
            Delimiter::Comma
        };
        match self.layers.get(self.active) {
            Some(Layer::Shapes(l)) => {
                write_shape_map_csv(&l.map, path.to_str().ok_or("bad path")?, delim).map_err(|e| e.to_string())
            }
            Some(Layer::Points(l)) => {
                write_pointmap_csv(&l.map, path.to_str().ok_or("bad path")?, delim).map_err(|e| e.to_string())
            }
            None => Err("nothing to export".into()),
        }
    }

    /// The cell nearest a world point that lies inside the grid and is not
    /// blocked, so a click on a wall still selects the space behind it.
    fn nearest_open_cell(pm: &PointMap, world: Point2f) -> Option<Point2f> {
        if !(pm.spacing > 0.0) || pm.cols == 0 || pm.rows == 0 {
            return None;
        }
        let c0 = ((world.x - pm.bottom_left.x) / pm.spacing).round() as i64;
        let r0 = ((world.y - pm.bottom_left.y) / pm.spacing).round() as i64;
        for radius in 0i64..=6 {
            for dr in -radius..=radius {
                for dc in -radius..=radius {
                    if radius > 0 && dr.abs() != radius && dc.abs() != radius {
                        continue;
                    }
                    let (c, r) = (c0 + dc, r0 + dr);
                    if c < 0 || r < 0 || c as usize >= pm.cols || r as usize >= pm.rows {
                        continue;
                    }
                    let idx = r as usize * pm.cols + c as usize;
                    if let Some(cell) = pm.points.get(idx) {
                        if !cell.blocked {
                            return Some(pm.point_location(c as usize, r as usize));
                        }
                    }
                }
            }
        }
        None
    }

    /// Remember the space the user clicked, so VGA fills only that region.
    pub fn set_vga_seed(&mut self, point: Point2f) {
        self.analysis.vga_seed = Some(point);
        self.analysis.seed_mode = false;
        let k = self.units.metres_per_unit();
        self.log_line(format!(
            "space selected at {:.2}m, {:.2}m",
            point.x * k,
            point.y * k
        ));
    }

    /// Store a picked VGA region and report it in metric units.
    pub fn set_vga_region(&mut self, region: Region) {
        if region.empty() {
            self.log_line("VGA region: pick two different corners");
            return;
        }
        self.analysis.vga_region = Some(region);
        self.analysis.region_mode = false;
        self.analysis.region_anchor = None;
        self.log_line(format!(
            "VGA region: {} x {}",
            format_length(self.units.to_metres(region.width())),
            format_length(self.units.to_metres(region.height()))
        ));
    }

    /// Write the active vector map as a .graph file.
    pub fn save_graph(&self, path: &Path) -> Result<(), String> {
        let layer = self.active_shape().ok_or("select a vector map first")?;
        let mut doc = GraphDocument { version: 440, ..Default::default() };
        doc.properties.insert("program".into(), "depthmapX-rs".into());
        doc.shape_graphs.push(layer.map.clone());
        write_graph(path.to_str().ok_or("path is not valid UTF-8")?, &doc).map_err(|e| e.to_string())
    }

    /// Nearest line to a world point (for click selection).
    pub fn pick_line(&self, world: Point2f, tolerance: f64) -> Option<i32> {
        let layer = self.active_shape()?;
        let mut best: Option<(i32, f64)> = None;
        for (key, shape) in &layer.map.shapes {
            if !shape.is_line() {
                continue;
            }
            let d = dist_point_line(world, &shape.get_line());
            if d < tolerance && best.map(|(_, bd)| d < bd).unwrap_or(true) {
                best = Some((*key, d));
            }
        }
        best.map(|(k, _)| k)
    }

    /// Directories remembered for the file browser.
    /// Start directory for the open dialog and the built-in browser.
    pub fn default_dir(&self) -> PathBuf {
        self.dir.clone()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    /// Vendored reference data inside this workspace, with a fall back to the
    /// sibling C++ checkout so the tests also run from a full source tree.
    /// Wait for a background analysis to land. Big inputs are computed on a
    /// worker thread, so a test has to pump the job queue like the UI does.
    fn finish_jobs(app: &mut DmxApp) {
        for _ in 0..6000 {
            if app.job.is_none() {
                return;
            }
            if app.poll_job() {
                return;
            }
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
    }

    fn testdata(name: &str) -> PathBuf {
        let manifest = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let local = manifest.join("../../testdata").join(name);
        if local.exists() {
            return local;
        }
        manifest.join("../../../testdata").join(name)
    }

    #[test]
    fn loads_graph_and_runs_axial() {
        let path = testdata("barnsbury_axial.graph");
        if !path.exists() {
            return;
        }
        let mut app = DmxApp::default();
        app.load_path(&path).unwrap();
        assert!(!app.layers.is_empty());
        // select the first shape layer
        app.active = 0;
        app.analysis.radii = "n".into();
        app.run_axial().unwrap();
        let layer = app.active_shape().unwrap();
        let col = layer.map.attributes.column_index("Integration [HH]").unwrap();
        let v = layer.map.attributes.get_f64(layer.map.shapes.keys().next().copied().unwrap(), col);
        assert!(v > 0.0, "integration = {}", v);
    }

    #[test]
    fn loads_csv_and_exports() {
        let path = testdata("barnsbury_extended1_axial.csv");
        if !path.exists() {
            return;
        }
        let mut app = DmxApp::default();
        app.load_path(&path).unwrap();
        assert_eq!(app.active_shape().unwrap().map.shape_count(), 1100);
        let out = std::env::temp_dir().join("dmx-gui-test.csv");
        app.export_active_csv(&out).unwrap();
        assert!(out.exists());
        let _ = std::fs::remove_file(&out);
    }

    #[test]
    fn a_300_dpi_shot_is_312_percent_of_the_screen_size() {
        let mut app = DmxApp::default();
        let mut map = ShapeMap::new("draft", MapType::Drawing);
        map.make_line_shape(Line::from_xy(0.0, 0.0, 10.0, 0.0));
        app.layers.push(Layer::Shapes(ShapeLayer {
            name: "draft".into(),
            map,
            kind: MapKind::Drawing,
            visible: true,
            color_attr: None,
        }));
        app.view.centre = Point2f::new(5.0, 0.0);
        app.view.scale = 10.0;
        app.show_grid = false;

        let raster = app.render_view([400.0, 300.0], 300, [0, 0, 0], [40, 40, 40]);
        // 300 dpi over a 96 dpi screen baseline is 3.125x
        assert_eq!(raster.width, 1250);
        assert_eq!(raster.height, 938);
        // the wall has to be in there somewhere
        assert!(
            raster.pixels.chunks_exact(4).any(|p| p[0] > 0 || p[1] > 0 || p[2] > 0),
            "nothing was drawn"
        );
    }

    #[test]
    fn a_point_layer_in_front_still_finds_the_map_to_analyse() {
        let mut app = DmxApp::default();
        let mut map = ShapeMap::new("drawing", MapType::Drawing);
        map.make_line_shape(Line::from_xy(0.0, 0.0, 10.0, 0.0));
        app.layers.push(Layer::Shapes(ShapeLayer {
            name: "drawing".into(),
            map,
            kind: MapKind::Drawing,
            visible: true,
            color_attr: None,
        }));
        app.layers.push(Layer::Points(PointLayer {
            name: "VGA 1 m".into(),
            map: PointMap::new(
                Region::spanning(Point2f::new(0.0, 0.0), Point2f::new(10.0, 10.0)),
                1.0,
                Point2f::default(),
            ),
            visible: true,
            color_attr: None,
        }));
        app.active = 1;
        // the active layer is a point grid, so the analysis has to look back
        assert_eq!(app.analysis_layer_index(), Some(0));
    }

    #[test]
    fn a_crowded_space_is_coarsened_rather_than_refused() {
        // four times as many points needs twice the spacing
        assert!((DmxApp::coarsen_ratio(32000, 8000) - 2.0).abs() < 1e-9);
        // already small enough: no change
        assert!((DmxApp::coarsen_ratio(500, 8000) - 1.0).abs() < 1e-9);
        // tiny changes still move a little, so the loop always makes progress
        assert!(DmxApp::coarsen_ratio(8100, 8000) >= 1.2);
        // the estimate grows with the square of the point count
        assert!((DmxApp::estimate_seconds(2000) - 4.0 * DmxApp::estimate_seconds(1000)).abs() < 1e-9);
    }

    #[test]
    fn drawing_creates_a_draft_layer_and_chains() {
        let mut app = DmxApp::default();
        app.draw.tool = Tool::Draw;
        app.draw_click(Point2f::new(0.0, 0.0));
        assert!(app.layers.is_empty(), "the first click only sets the anchor");

        app.draw_click(Point2f::new(10.0, 0.0));
        assert_eq!(app.layers.len(), 1);
        let layer = app.active_shape().unwrap();
        assert_eq!(layer.kind, MapKind::Drawing);
        assert_eq!(layer.map.shape_count(), 1);

        // the chain continues from the point just placed
        app.draw_click(Point2f::new(10.0, 5.0));
        assert_eq!(app.active_shape().unwrap().map.shape_count(), 2);
        assert!(app.can_undo(), "a drawn line has to be undoable");
    }

    #[test]
    fn snapping_prefers_endpoints_then_edges_then_the_grid() {
        let mut app = DmxApp::default();
        let mut map = ShapeMap::new("draft", MapType::Drawing);
        map.make_line_shape(Line::from_xy(0.0, 0.0, 10.0, 0.0));
        app.layers.push(Layer::Shapes(ShapeLayer {
            name: "draft".into(),
            map,
            kind: MapKind::Drawing,
            visible: true,
            color_attr: None,
        }));

        // a click near an end lands exactly on it
        let (at, kind) = app.snap(Point2f::new(0.3, 0.2), 1.0, 1.0, false);
        assert_eq!(kind, SnapKind::Endpoint);
        assert!(at.dist(&Point2f::new(0.0, 0.0)) < 1e-9);

        // a click near the middle lands on the line
        let (at, kind) = app.snap(Point2f::new(5.2, 0.4), 1.0, 100.0, false);
        assert_eq!(kind, SnapKind::Edge);
        assert!((at.x - 5.2).abs() < 1e-9 && at.y.abs() < 1e-9);

        // far from any geometry it falls back to the grid
        let (at, kind) = app.snap(Point2f::new(20.4, 30.4), 1.0, 5.0, false);
        assert_eq!(kind, SnapKind::Grid);
        assert!((at.x - 20.0).abs() < 1e-9 && (at.y - 30.0).abs() < 1e-9);

        // shift forces the segment onto the anchor axis
        app.draw.anchor = Some(Point2f::new(0.0, 0.0));
        let (at, kind) = app.snap(Point2f::new(10.4, 1.2), 1.0, 1.0, true);
        assert_eq!(kind, SnapKind::Ortho);
        assert!(at.y.abs() < 1e-9);
    }

    #[test]
    fn new_document_empties_the_layers_and_can_be_undone() {
        let mut app = DmxApp::default();
        let mut map = ShapeMap::new("draft", MapType::Drawing);
        map.make_line_shape(Line::from_xy(0.0, 0.0, 1.0, 0.0));
        app.layers.push(Layer::Shapes(ShapeLayer {
            name: "draft".into(),
            map,
            kind: MapKind::Drawing,
            visible: true,
            color_attr: None,
        }));
        app.new_document();
        assert!(app.layers.is_empty());
        assert!(app.undo());
        assert_eq!(app.layers.len(), 1);
    }

    #[test]
    fn saving_a_graph_round_trips_through_the_reader() {
        let path = testdata("barnsbury_extended1_axial.csv");
        if !path.exists() {
            return;
        }
        let mut app = DmxApp::default();
        app.load_path(&path).unwrap();
        app.active = 0;
        let out = std::env::temp_dir().join("dmx-gui-save.graph");
        app.save_graph(&out).unwrap();
        let doc = read_graph(out.to_str().unwrap()).unwrap();
        assert_eq!(doc.version, 440);
        assert_eq!(doc.shape_graphs.len(), 1);
        assert_eq!(doc.shape_graphs[0].shape_count(), 1100);
    }

    #[test]
    fn undo_restores_a_removed_layer() {
        let path = testdata("barnsbury_extended1_axial.csv");
        if !path.exists() {
            return;
        }
        let mut app = DmxApp::default();
        app.load_path(&path).unwrap();
        let loaded = app.layers.len();
        assert!(app.can_undo(), "loading a file has to be undoable");

        app.mark();
        app.layers.clear();
        assert_eq!(app.layers.len(), 0);

        assert!(app.undo());
        assert_eq!(app.layers.len(), loaded);
        assert!(app.can_redo());
        assert!(app.redo());
        assert_eq!(app.layers.len(), 0);
    }

    #[test]
    fn undo_steps_back_through_an_analysis() {
        let path = testdata("barnsbury_extended1_axial.csv");
        if !path.exists() {
            return;
        }
        let mut app = DmxApp::default();
        app.load_path(&path).unwrap();
        app.active = 0;
        app.analysis.radii = "n".into();
        let before = app.layers.len();
        app.run_axial().unwrap();
        // axial edits the active map in place, so the count does not change
        assert_eq!(app.layers.len(), before);
        assert!(app.undo());
        assert!(app.can_redo());
    }

    #[test]
    fn a_picked_space_only_fills_that_room() {
        // two separate rooms, ten metres square, twenty metres apart
        let mut app = DmxApp::default();
        let mut map = ShapeMap::new("plan", MapType::Drawing);
        for (x0, x1) in [(0.0, 10.0), (20.0, 30.0)] {
            map.make_line_shape(Line::from_xy(x0, 0.0, x1, 0.0));
            map.make_line_shape(Line::from_xy(x1, 0.0, x1, 10.0));
            map.make_line_shape(Line::from_xy(x1, 10.0, x0, 10.0));
            map.make_line_shape(Line::from_xy(x0, 10.0, x0, 0.0));
        }
        app.layers.push(Layer::Shapes(ShapeLayer {
            name: "plan".into(),
            map,
            kind: MapKind::Drawing,
            visible: true,
            color_attr: None,
        }));
        app.active = 0;
        app.analysis.grid_m = 1.0;

        // pick the left room: nothing from the right room may be filled
        app.set_vga_seed(Point2f::new(5.0, 5.0));
        app.run_vga().unwrap();
        let points = match app.layers.last().unwrap() {
            Layer::Points(p) => &p.map,
            _ => panic!("expected a point layer"),
        };
        assert!(points.filled_count() > 0, "the picked room has to fill");
        for idx in points.filled_indices() {
            let (c, r) = points.col_row(idx);
            let at = points.point_location(c, r);
            assert!(at.x < 15.0, "point {} at x={} is not in the picked room", idx, at.x);
        }
    }

    #[test]
    fn a_failed_run_leaves_no_undo_step() {
        let mut app = DmxApp::default();
        // nothing is loaded, so this fails before touching any state
        assert!(app.run_vga().is_err());
        assert!(!app.can_undo());
    }

    #[test]
    fn vga_grid_below_one_tenth_of_a_metre_is_rejected() {
        let path = testdata("barnsbury_extended1_axial.csv");
        if !path.exists() {
            return;
        }
        let mut app = DmxApp::default();
        app.load_path(&path).unwrap();
        app.active = 0;
        app.analysis.grid_m = 0.05;
        let err = app.run_vga().unwrap_err();
        assert!(err.contains("0.1"), "unexpected error: {}", err);
    }

    #[test]
    fn vga_only_fills_the_selected_region() {
        let path = testdata("barnsbury_extended1_axial.csv");
        if !path.exists() {
            return;
        }
        let mut app = DmxApp::default();
        app.load_path(&path).unwrap();
        app.active = 0;
        app.analysis.grid_m = 400.0;
        let extent = app.active_shape().unwrap().map.region;
        let region = Region::spanning(
            Point2f::new(
                extent.bottom_left.x + extent.width() * 0.25,
                extent.bottom_left.y + extent.height() * 0.25,
            ),
            Point2f::new(
                extent.bottom_left.x + extent.width() * 0.75,
                extent.bottom_left.y + extent.height() * 0.75,
            ),
        );
        app.set_vga_region(region);
        assert!(app.analysis.vga_region.is_some());
        assert!(!app.analysis.region_mode);
        app.run_vga().unwrap();
        let points = match app.layers.last().unwrap() {
            Layer::Points(p) => &p.map,
            _ => panic!("expected a point layer"),
        };
        assert!(points.region.width() <= region.width() + 1e-6);
        assert!(points.region.height() <= region.height() + 1e-6);
        // the grid sits on a global lattice, so the first row and column can
        // land up to one step outside the requested rectangle
        let step = points.spacing;
        for idx in points.filled_indices() {
            let (c, r) = points.col_row(idx);
            let p = points.point_location(c, r);
            let inside = p.x >= region.bottom_left.x - step - 1e-6
                && p.x <= region.top_right.x + step + 1e-6
                && p.y >= region.bottom_left.y - step - 1e-6
                && p.y <= region.top_right.y + step + 1e-6;
            assert!(
                inside,
                "point {} at ({:.2}, {:.2}) is outside the selection by more than one {:.3} step",
                idx, p.x, p.y, step
            );
        }
    }

    #[test]
    fn runs_segment_from_axial() {
        let path = testdata("barnsbury_extended1_axial.csv");
        if !path.exists() {
            return;
        }
        let mut app = DmxApp::default();
        app.load_path(&path).unwrap();
        app.analysis.seg_weight = 0;
        app.analysis.radii = "n".into();
        app.run_segment().unwrap();
        finish_jobs(&mut app);
        match app.layers.last().unwrap() {
            Layer::Shapes(l) => assert_eq!(l.map.shape_count(), 5459),
            _ => panic!("expected a segment layer"),
        }
    }
    #[test]
    fn crowd_run_adds_visits_layer_trails_and_plays_back() {
        let mut app = DmxApp::default();
        let mut map = ShapeMap::new("box", MapType::Drawing);
        for (a, b) in [
            ((0.0, 0.0), (10.0, 0.0)),
            ((10.0, 0.0), (10.0, 8.0)),
            ((10.0, 8.0), (0.0, 8.0)),
            ((0.0, 8.0), (0.0, 0.0)),
        ] {
            map.make_line_shape(Line::from_xy(a.0, a.1, b.0, b.1));
        }
        map.region = Region::new(Point2f::new(0.0, 0.0), Point2f::new(10.0, 8.0));
        app.layers.push(Layer::Shapes(ShapeLayer {
            name: "box".into(),
            map,
            kind: MapKind::Drawing,
            visible: true,
            color_attr: None,
        }));
        app.active = 0;
        app.crowd_panel.timesteps = "60".into();
        app.crowd_panel.lifetime = "60".into();
        app.crowd_panel.release_rate = "1.5".into();
        app.crowd_panel.seeds = "2,2;8,6".into();
        app.run_crowd().unwrap();
        let run = app.crowd.as_ref().expect("crowd run");
        assert!(run.released > 0 && run.moves > 0, "released {} moves {}", run.released, run.moves);
        assert!(!run.trails.is_empty());
        assert!(run.trails.iter().any(|t| t.len() > 2), "no trail positions recorded");
        // the first released agent exists at t=0 and moves later
        let first = run.trails.iter().position(|t| !t.is_empty()).unwrap();
        let birth = run.trails[first][0].step;
        let p0 = run.position_at(first, birth as f32).expect("position at the release step");
        let p1 = run.position_at(first, (birth + 30) as f32).expect("position 30 steps later");
        assert!(p0 != p1, "agent did not move in the animation");
        assert!(run.position_at(first, -1.0).is_none());
        if birth > 0 {
            assert!(run.position_at(first, (birth - 1) as f32).is_none(), "agent visible before release");
        }
        // a coloured point layer was added with the visits column
        match app.layers.last() {
            Some(Layer::Points(l)) => {
                assert!(l.name.starts_with("Crowd "));
                let col = l.map.attributes.column_index("Crowd Visits").expect("visits column");
                assert_eq!(l.color_attr, Some(col));
                let sum: f64 = l
                    .map
                    .filled_indices()
                    .iter()
                    .map(|&i| l.map.attributes.get_f64(i as i32, col))
                    .sum();
                assert!((sum - run.visits_total as f64).abs() < 1.0, "sum {} vs {}", sum, run.visits_total);
                assert_eq!(l.map.filled_count(), run.cells.len());
            }
            _ => panic!("crowd layer missing"),
        }
        // playback advances while playing and loops
        let mut r = CrowdRun {
            playing: true, speed: 60.0, timesteps: 60, cells: Vec::new(), trails: Vec::new(),
            released: 0, moves: 0, visits_total: 0, coverage: 0.0, grid_m: 1.0, play_pos: 0.0,
            seeds: Vec::new(), elevated: false, visits: Vec::new(), portals: Vec::new(),
            floor_z: Vec::new(),
        };
        r.advance(0.5);
        assert!((r.play_pos - 30.0).abs() < 1e-3);
        r.advance(1.0);
        assert!(r.play_pos < 60.0, "playhead should loop: {}", r.play_pos);
        r.playing = false;
        let pos = r.play_pos;
        r.advance(1.0);
        assert_eq!(r.play_pos, pos);
    }

    #[test]
    fn crowd_respects_obstacles_on_other_visible_drawing_layers() {
        let mut app = DmxApp::default();
        let mut outer = ShapeMap::new("outer", MapType::Drawing);
        for (a, b) in [
            ((0.0, 0.0), (12.0, 0.0)),
            ((12.0, 0.0), (12.0, 10.0)),
            ((12.0, 10.0), (0.0, 10.0)),
            ((0.0, 10.0), (0.0, 0.0)),
        ] {
            outer.make_line_shape(Line::from_xy(a.0, a.1, b.0, b.1));
        }
        outer.region = Region::new(Point2f::new(0.0, 0.0), Point2f::new(12.0, 10.0));
        let mut shop = ShapeMap::new("shop", MapType::Drawing);
        for (a, b) in [
            ((4.0, 3.0), (8.0, 3.0)),
            ((8.0, 3.0), (8.0, 7.0)),
            ((8.0, 7.0), (4.0, 7.0)),
            ((4.0, 7.0), (4.0, 3.0)),
        ] {
            shop.make_line_shape(Line::from_xy(a.0, a.1, b.0, b.1));
        }
        shop.region = Region::new(Point2f::new(4.0, 3.0), Point2f::new(8.0, 7.0));
        app.layers.push(Layer::Shapes(ShapeLayer {
            name: "outer".into(), map: outer, kind: MapKind::Drawing, visible: true, color_attr: None,
        }));
        app.layers.push(Layer::Shapes(ShapeLayer {
            name: "shop".into(), map: shop, kind: MapKind::Drawing, visible: true, color_attr: None,
        }));
        app.active = 0;
        app.crowd_panel.timesteps = "40".into();
        app.crowd_panel.lifetime = "40".into();
        app.crowd_panel.release_rate = "1.0".into();
        app.crowd_panel.seeds = "6,2;6,8".into();
        app.run_crowd().unwrap();
        let inside = |run: &CrowdRun| {
            run.cells.iter().any(|c| c[0] > 4.0 && c[0] < 8.0 && c[1] > 3.0 && c[1] < 7.0)
        };
        assert!(!inside(app.crowd.as_ref().unwrap()), "crowd filled the shop block on another layer");
        assert!(app.crowd.as_ref().unwrap().cells.iter().any(|c| c[0] < 4.0));

        // hiding the obstacle layer turns its block back into open space
        if let Layer::Shapes(l) = &mut app.layers[1] {
            l.visible = false;
        }
        app.run_crowd().unwrap();
        assert!(inside(app.crowd.as_ref().unwrap()), "hidden shop layer should not block the space");
    }

    /// Write a two-storey 10 x 8 m test box as OBJ plus eye-level viewpoints.
    fn write_test_scene(tag: &str) -> (std::path::PathBuf, std::path::PathBuf, std::path::PathBuf) {
        let dir = std::env::temp_dir().join(format!("dmx-gui-scene-{}-{}", std::process::id(), tag));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let mut obj = String::new();
        for (x, y, z) in [
            (0.0, 0.0, 0.0), (10.0, 0.0, 0.0), (10.0, 8.0, 0.0), (0.0, 8.0, 0.0),
            (0.0, 0.0, 5.0), (10.0, 0.0, 5.0), (10.0, 8.0, 5.0), (0.0, 8.0, 5.0),
            (0.0, 0.0, 10.0), (10.0, 0.0, 10.0), (10.0, 8.0, 10.0), (0.0, 8.0, 10.0),
        ] {
            obj.push_str(&format!("v {} {} {}\n", x, y, z));
        }
        for (a, b, c) in [
            (1, 3, 2), (1, 4, 3),
            (5, 6, 7), (5, 7, 8),
            (9, 11, 10), (9, 12, 11),
            (1, 2, 6), (1, 6, 5),
            (2, 3, 7), (2, 7, 6),
            (3, 4, 8), (3, 8, 7),
            (4, 1, 5), (4, 5, 8),
        ] {
            obj.push_str(&format!("f {} {} {}\n", a, b, c));
        }
        let obj_path = dir.join("box.obj");
        std::fs::write(&obj_path, obj).unwrap();
        let mut csv = String::from("x,y,z\n");
        for z in [1.6, 6.6] {
            for yi in 0..4 {
                for xi in 0..5 {
                    csv.push_str(&format!("{},{},{}\n", 1 + xi * 2, 1 + yi * 2, z));
                }
            }
        }
        let csv_path = dir.join("views.csv");
        std::fs::write(&csv_path, csv).unwrap();
        (dir, obj_path, csv_path)
    }

    /// The two-storey test box with every coordinate multiplied by `k`
    /// (e.g. 1000 for a drawing in millimetres).
    fn write_scaled_scene(tag: &str, k: f64) -> (std::path::PathBuf, std::path::PathBuf, std::path::PathBuf) {
        let dir = std::env::temp_dir().join(format!("dmx-gui-scene-{}-{}", std::process::id(), tag));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let mut obj = String::new();
        for (x, y, z) in [
            (0.0, 0.0, 0.0), (10.0, 0.0, 0.0), (10.0, 8.0, 0.0), (0.0, 8.0, 0.0),
            (0.0, 0.0, 5.0), (10.0, 0.0, 5.0), (10.0, 8.0, 5.0), (0.0, 8.0, 5.0),
            (0.0, 0.0, 10.0), (10.0, 0.0, 10.0), (10.0, 8.0, 10.0), (0.0, 8.0, 10.0),
        ] {
            obj.push_str(&format!("v {} {} {}\n", x * k, y * k, z * k));
        }
        for (a, b, c) in [
            (1, 3, 2), (1, 4, 3), (5, 6, 7), (5, 7, 8), (9, 11, 10), (9, 12, 11),
            (1, 2, 6), (1, 6, 5), (2, 3, 7), (2, 7, 6), (3, 4, 8), (3, 8, 7), (4, 1, 5), (4, 5, 8),
        ] {
            obj.push_str(&format!("f {} {} {}\n", a, b, c));
        }
        let obj_path = dir.join("box.obj");
        std::fs::write(&obj_path, obj).unwrap();
        let mut csv = String::from("x,y,z\n");
        for z in [1.6 * k, 6.6 * k] {
            for yi in 0..4 {
                for xi in 0..5 {
                    csv.push_str(&format!("{},{},{}\n", (1 + xi * 2) as f64 * k, (1 + yi * 2) as f64 * k, z));
                }
            }
        }
        let csv_path = dir.join("views.csv");
        std::fs::write(&csv_path, csv).unwrap();
        (dir, obj_path, csv_path)
    }

    #[test]
    fn storey_pairs_cycle_short_connections_first() {
        assert!(storey_pairs(0).is_empty());
        assert!(storey_pairs(1).is_empty());
        assert_eq!(storey_pairs(2), vec![(0, 1), (1, 0)]);
        assert_eq!(
            storey_pairs(3),
            vec![(0, 1), (1, 0), (1, 2), (2, 1), (0, 2), (2, 0)]
        );
        let p4 = storey_pairs(4);
        assert_eq!(p4.len(), 12);
        assert!(p4.iter().all(|&(a, b)| a != b && a < 4 && b < 4));
        assert_eq!(p4.iter().filter(|&&(a, b)| (a as i32 - b as i32).abs() == 1).count(), 6);
    }

    #[test]
    fn vga_uses_walls_of_every_visible_drawing_layer() {
        let mut app = DmxApp::default();
        let mut outer = ShapeMap::new("outer", MapType::Drawing);
        for (a, b) in [
            ((0.0, 0.0), (12.0, 0.0)), ((12.0, 0.0), (12.0, 10.0)),
            ((12.0, 10.0), (0.0, 10.0)), ((0.0, 10.0), (0.0, 0.0)),
        ] {
            outer.make_line_shape(Line::from_xy(a.0, a.1, b.0, b.1));
        }
        outer.region = Region::new(Point2f::new(0.0, 0.0), Point2f::new(12.0, 10.0));
        let mut shop = ShapeMap::new("shop", MapType::Drawing);
        for (a, b) in [
            ((4.0, 3.0), (8.0, 3.0)), ((8.0, 3.0), (8.0, 7.0)),
            ((8.0, 7.0), (4.0, 7.0)), ((4.0, 7.0), (4.0, 3.0)),
        ] {
            shop.make_line_shape(Line::from_xy(a.0, a.1, b.0, b.1));
        }
        shop.region = Region::new(Point2f::new(4.0, 3.0), Point2f::new(8.0, 7.0));
        app.layers.push(Layer::Shapes(ShapeLayer {
            name: "outer".into(), map: outer, kind: MapKind::Drawing, visible: true, color_attr: None,
        }));
        app.layers.push(Layer::Shapes(ShapeLayer {
            name: "shop".into(), map: shop, kind: MapKind::Drawing, visible: true, color_attr: None,
        }));
        app.active = 0;
        app.analysis.grid_m = 1.0;
        let filled_inside = |app: &DmxApp| -> usize {
            let points = match app.layers.last().unwrap() {
                Layer::Points(p) => &p.map,
                _ => panic!("expected a VGA point layer"),
            };
            let mut n = 0;
            for idx in points.filled_indices() {
                let (c, r) = points.col_row(idx);
                let p = points.point_location(c, r);
                if p.x > 4.0 && p.x < 8.0 && p.y > 3.0 && p.y < 7.0 {
                    n += 1;
                }
            }
            n
        };
        app.run_vga().unwrap();
        finish_jobs(&mut app);
        assert_eq!(filled_inside(&app), 0, "VGA filled the shop block on another visible layer");
        let total_blocked = match app.layers.last().unwrap() {
            Layer::Points(p) => p.map.filled_count(),
            _ => 0,
        };
        // hide the shop layer: its block becomes open floor again
        if let Layer::Shapes(l) = &mut app.layers[1] {
            l.visible = false;
        }
        app.active = 0;
        app.run_vga().unwrap();
        finish_jobs(&mut app);
        assert!(filled_inside(&app) > 0, "hidden shop layer should not block VGA");
        let total_open = match app.layers.last().unwrap() {
            Layer::Points(p) => p.map.filled_count(),
            _ => 0,
        };
        assert!(total_open > total_blocked, "{} vs {}", total_open, total_blocked);
    }

    #[test]
    fn gui_3d_crowd_scales_millimetre_drawings_and_parses_split_portals() {
        let (dir, obj, csv) = write_scaled_scene("mm", 1000.0);
        let mut app = DmxApp::default();
        app.units = Scale::new(dmx_core::units::Unit::Millimetre);
        app.load_path(&obj).unwrap();
        app.load_path(&csv).unwrap();
        assert_eq!(app.storey_eye_z().len(), 2);
        let z = app.storey_eye_z();
        assert!((z[0] - 1600.0).abs() < 1.0 && (z[1] - 6600.0).abs() < 1.0, "{:?}", z);
        // a 3D door clicked on storey 2 snaps to a viewpoint in drawing units
        app.crowd_panel.storey = 1;
        app.pick = Some(Pick::Seed3d);
        app.pick_at(Point2f::new(5100.0, 5200.0));
        assert!(app.crowd_panel.seeds3d.ends_with(",6600.00"), "{}", app.crowd_panel.seeds3d);
        app.crowd_panel.seeds3d = "5000,5000,1600".into();
        app.crowd_panel.portals = "5000,5000,2200,1,2,8000,6000".into();
        app.crowd_panel.timesteps = "60".into();
        app.crowd_panel.lifetime = "50".into();
        app.crowd_panel.release_rate = "2.0".into();
        app.run_crowd_3d().unwrap();
        let run = app.crowd.as_ref().expect("3d run");
        assert!(run.elevated && run.released > 0 && run.moves > 0);
        assert_eq!(run.floor_z.len(), 2);
        assert!((run.floor_z[0] - 0.0).abs() < 1.0 && (run.floor_z[1] - 5000.0).abs() < 1.0, "{:?}", run.floor_z);
        assert!((run.grid_m - 2.0).abs() < 1e-6, "grid {} m", run.grid_m);
        assert_eq!(run.portals.len(), 1);
        let pt = run.portals[0];
        assert!((pt.x2 - 8000.0).abs() < 1e-6 && (pt.y2 - 6000.0).abs() < 1e-6, "{:?}", pt);
        let mut first_upper: Vec<[f64; 3]> = Vec::new();
        for trail in &run.trails {
            if let Some(p) = trail.iter().find(|p| (p.pos[2] - 6600.0).abs() < 1.0) {
                first_upper.push(p.pos);
            }
        }
        assert!(!first_upper.is_empty(), "no agent reached storey 2");
        for p in &first_upper {
            let d = ((p[0] - 8000.0).powi(2) + (p[1] - 6000.0).powi(2)).sqrt();
            assert!(d <= 2500.0, "arrival {:?} is {} mm from the storey-2 landing", p, d);
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn one_storey_scene_rejects_transport_placement() {
        let mut app = DmxApp::default();
        app.viewpoints = Some((
            "one".into(),
            vec![[1.0, 1.0, 1.6], [3.0, 1.0, 1.6], [1.0, 3.0, 1.6], [3.0, 3.0, 1.6]],
        ));
        app.pick = Some(Pick::Transport);
        app.pick_at(Point2f::new(1.1, 1.2));
        assert!(app.transports.is_empty());
        assert!(app.transport_start.is_none());
        assert!(
            app.log.last().map(|l| l.contains("two different storeys")).unwrap_or(false),
            "{:?}",
            app.log.last()
        );
        // a 3D door still works on the single storey
        app.pick = Some(Pick::Seed3d);
        app.pick_at(Point2f::new(2.9, 3.1));
        assert!(app.crowd_panel.seeds3d.ends_with(",1.60"), "{}", app.crowd_panel.seeds3d);
    }

    #[test]
    fn mesh_scene_loads_and_runs_3d_crowd_with_a_portal() {
        let dir = std::env::temp_dir().join(format!("dmx-gui-scene-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        // 10 x 8 m box, two 5 m storeys: floor z=0, slab z=5, roof z=10
        let mut obj = String::new();
        for (x, y, z) in [
            (0.0, 0.0, 0.0), (10.0, 0.0, 0.0), (10.0, 8.0, 0.0), (0.0, 8.0, 0.0),
            (0.0, 0.0, 5.0), (10.0, 0.0, 5.0), (10.0, 8.0, 5.0), (0.0, 8.0, 5.0),
            (0.0, 0.0, 10.0), (10.0, 0.0, 10.0), (10.0, 8.0, 10.0), (0.0, 8.0, 10.0),
        ] {
            obj.push_str(&format!("v {} {} {}\n", x, y, z));
        }
        for (a, b, c) in [
            (1, 3, 2), (1, 4, 3),                       // floor
            (5, 6, 7), (5, 7, 8),                       // mid slab
            (9, 11, 10), (9, 12, 11),                   // roof
            (1, 2, 6), (1, 6, 5),                       // walls
            (2, 3, 7), (2, 7, 6),
            (3, 4, 8), (3, 8, 7),
            (4, 1, 5), (4, 5, 8),
        ] {
            obj.push_str(&format!("f {} {} {}\n", a, b, c));
        }
        let obj_path = dir.join("box.obj");
        std::fs::write(&obj_path, obj).unwrap();
        let mut csv = String::from("x,y,z\n");
        for z in [1.6, 6.6] {
            for yi in 0..4 {
                for xi in 0..5 {
                    csv.push_str(&format!("{},{},{}\n", 1 + xi * 2, 1 + yi * 2, z));
                }
            }
        }
        let csv_path = dir.join("views.csv");
        std::fs::write(&csv_path, csv).unwrap();

        let mut app = DmxApp::default();
        app.load_path(&obj_path).unwrap();
        app.load_path(&csv_path).unwrap();
        assert!(app.mesh.is_some(), "mesh not loaded");
        assert_eq!(app.viewpoints.as_ref().unwrap().1.len(), 40);
        app.crowd_panel.timesteps = "48".into();
        app.crowd_panel.lifetime = "40".into();
        app.crowd_panel.release_rate = "1.5".into();
        app.crowd_panel.seeds3d = "5,5,1.6".into();
        app.crowd_panel.portals = "5,5,2.2,1,2".into();
        app.run_crowd_3d().unwrap();
        let run = app.crowd.as_ref().expect("3d crowd run");
        assert!(run.elevated && run.released > 0 && run.moves > 0, "released {} moves {}", run.released, run.moves);
        assert_eq!(run.portals.len(), 1);
        assert_eq!(run.floor_z.len(), 2);
        assert!((run.floor_z[0] - 0.0).abs() < 1e-6 && (run.floor_z[1] - 5.0).abs() < 1e-6, "slabs {:?}", run.floor_z);
        assert!(run.trails.iter().flatten().any(|p| (p.pos[2] - 1.6).abs() < 1e-6));
        assert!(run.trails.iter().flatten().any(|p| (p.pos[2] - 6.6).abs() < 1e-6), "no agent climbed through the portal");
        assert!(app.view3d, "3D crowd should switch to the 3D view");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn clicking_places_doors_and_vertical_transports() {
        let mut app = DmxApp::default();
        let mut map = ShapeMap::new("box", MapType::Drawing);
        for (a, b) in [
            ((0.0, 0.0), (12.0, 0.0)),
            ((12.0, 0.0), (12.0, 10.0)),
            ((12.0, 10.0), (0.0, 10.0)),
            ((0.0, 10.0), (0.0, 0.0)),
        ] {
            map.make_line_shape(Line::from_xy(a.0, a.1, b.0, b.1));
        }
        map.region = Region::new(Point2f::new(0.0, 0.0), Point2f::new(12.0, 10.0));
        app.layers.push(Layer::Shapes(ShapeLayer {
            name: "box".into(), map, kind: MapKind::Drawing, visible: true, color_attr: None,
        }));
        app.active = 0;
        app.crowd_panel.seeds.clear();
        app.pick = Some(Pick::Seed2d);
        app.pick_at(Point2f::new(3.2, 2.8));
        let vals: Vec<f64> = app
            .crowd_panel
            .seeds
            .split(',')
            .map(|t| t.trim().parse::<f64>().unwrap())
            .collect();
        assert!((vals[0] - 3.0).abs() < 1e-6 && (vals[1] - 3.0).abs() < 1e-6, "2D door {}", app.crowd_panel.seeds);
        app.pick_at(Point2f::new(9.1, 7.2));
        assert_eq!(app.crowd_panel.seeds.matches(';').count(), 1, "second door appended");

        // 3D scene: a door on a storey and a drawn escalator
        let (dir, obj, csv) = write_test_scene("pick");
        app.load_path(&obj).unwrap();
        app.load_path(&csv).unwrap();
        assert_eq!(app.storey_eye_z().len(), 2);
        app.crowd_panel.storey = 1;
        app.pick = Some(Pick::Seed3d);
        app.pick_at(Point2f::new(7.1, 6.8));
        assert!(app.crowd_panel.seeds3d.ends_with("6.60"), "3D door {}", app.crowd_panel.seeds3d);
        app.crowd_panel.storey = 1;
        app.crowd_panel.pair = 1; // storey_pairs(2) = [(0, 1), (1, 0)]
        app.crowd_panel.transport_kind = 1;
        app.pick = Some(Pick::Transport);
        // first click: the landing on storey 2 at (5, 5)
        app.pick_at(Point2f::new(5.2, 4.9));
        assert_eq!(app.transports.len(), 0, "one click only sets the first landing");
        assert!(app.transport_start.is_some());
        // second click: a different landing on storey 1 at (3, 3)
        app.pick_at(Point2f::new(3.1, 2.9));
        assert_eq!(app.transports.len(), 1);
        let m = app.transports[0];
        assert_eq!((m.kind, m.floor_a, m.floor_b), (1, 1, 0));
        assert!((m.x - 5.0).abs() < 1e-6 && (m.y - 5.0).abs() < 1e-6, "upper landing {} {}", m.x, m.y);
        assert!((m.x2 - 3.0).abs() < 1e-6 && (m.y2 - 3.0).abs() < 1e-6, "lower landing {} {}", m.x2, m.y2);

        // the drawn escalator feeds the 3D crowd as a storey portal
        app.crowd_panel.timesteps = "48".into();
        app.crowd_panel.lifetime = "40".into();
        app.crowd_panel.release_rate = "1.5".into();
        app.crowd_panel.seeds3d = "5,5,6.6".into();
        app.crowd_panel.portals.clear();
        app.run_crowd_3d().unwrap();
        let run = app.crowd.as_ref().unwrap();
        assert_eq!(run.portals.len(), 1);
        assert!(
            run.trails.iter().flatten().any(|p| (p.pos[2] - 1.6).abs() < 1e-6),
            "no agent took the drawn escalator down"
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn playback_position_is_interpolated_between_steps() {
        let run = CrowdRun {
            cells: Vec::new(), visits: Vec::new(), released: 1, moves: 2, visits_total: 0,
            coverage: 0.0, grid_m: 1.0, play_pos: 0.0, playing: true, speed: 5.0, seeds: Vec::new(),
            elevated: false, portals: Vec::new(), floor_z: Vec::new(),
            timesteps: 20,
            trails: vec![vec![
                TrailPoint { step: 10, pos: [0.0, 0.0, 0.0] },
                TrailPoint { step: 14, pos: [4.0, 2.0, 0.0] },
                TrailPoint { step: 16, pos: [4.0, 2.0, 5.0] },
            ]],
        };
        assert!(run.position_at(0, 9.0).is_none());
        let p = run.position_at(0, 11.0).unwrap();
        assert!((p[0] - 1.0).abs() < 1e-6 && (p[1] - 0.5).abs() < 1e-6, "halfway {:?}", p);
        let p = run.position_at(0, 12.5).unwrap();
        assert!((p[0] - 2.5).abs() < 1e-6, "fractional {:?}", p);
        // a portal jump (z changes by 5 m) is not interpolated across storeys
        let p = run.position_at(0, 15.0).unwrap();
        assert!((p[2] - 0.0).abs() < 1e-6 && (p[0] - 4.0).abs() < 1e-6, "portal jump {:?}", p);
        let p = run.position_at(0, 16.0).unwrap();
        assert!((p[2] - 5.0).abs() < 1e-6);
        assert!(run.position_at(0, 99.0).is_some());
    }
}
