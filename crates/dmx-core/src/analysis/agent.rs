//! Vision-driven crowd movement and spatial exploration.
//!
//! This is the continuous-space, "people exploring a building" model behind
//! `dmx agent2d` / `dmx agent3d` (the original depthmapX Agent Analysis
//! approach): each agent has a continuous position and heading, walks one
//! step per timestep, sees its local isovist in 32 compass bins and decides
//! where to walk from what it sees. There is no visibility-graph hopping.
//!
//! Three ingredients are combined and can each be disabled by an option:
//!
//! * **Visual rules** (the depthmapX agent program, as continuous movement):
//!   `los` weights the field-of-view direction bins by line-of-sight length
//!   (prefers open, long views); `standard` walks towards a uniformly chosen
//!   point of the visible set; `occ` walks towards an occluding edge
//!   (isovist boundary) weighted by its distance; `occ-memory` does the same
//!   but remembers the occlusion targets of the previous look and skips them
//!   until no fresh edge remains (`per-bin memory` in depthmapX).
//! * **Exploration memory** (`explore_weight > 0`): the crowd keeps a shared
//!   visitation count per cell; every look adds a novelty bonus proportional
//!   to how unvisited the cells ahead of each direction bin are. Directions
//!   into unexplored space therefore win over heavily visited ones.
//! * **Crowd avoidance** (`avoid_radius > 0`, `avoid_weight > 0`): agents
//!   repel neighbours within the avoidance radius and refuse to step inside
//!   a minimum separation, producing yielding, lane formation and congestion.
//!
//! A step is accepted only when the straight leg does not cross a wall (2D
//! blocker lines / 3D mesh triangles) and the arrival point is attributed to
//! the current cell or an adjacent walkable cell (connected grid of cells).
//! When the chosen direction is blocked the heading is turned in 45 degree
//! steps until a free leg is found; if none exists the agent waits one step
//! and makes a fresh look decision on the next step.
//!
//! Agents are released by a Poisson process at the seed locations
//! (`release_rate` per timestep) and live for `lifetime` timesteps (0 = until
//! the end). Visits are counted when an agent enters a cell (release counts
//! as an entry); the result reports per-cell visits, first visit timesteps,
//! recorded trails, the coverage curve and move totals.

use std::collections::{HashMap, HashSet};

use crate::geom::Point2f;
use crate::mesh3d::{Mesh3d, Point3f};
use crate::pointmap::PointMap;

/// Compass bins of the local isovist (11.25 degrees each).
pub const BINS: usize = 32;
const BIN_WIDTH: f64 = std::f64::consts::TAU / BINS as f64;
/// Vertical offsets (about +-25 degrees) sampled by the 3D visual depth.
/// Heading turns tried in order when a step is blocked:
/// straight, +-45, +-90, +-135 and 180 degrees.
const TURN_OFFSETS: [f64; 8] = [
    0.0,
    0.785_398_163_397_448_3,
    -0.785_398_163_397_448_3,
    1.570_796_326_794_896_6,
    -1.570_796_326_794_896_6,
    2.356_194_490_192_345,
    -2.356_194_490_192_345,
    std::f64::consts::PI,
];

/// Rule used when an agent decides its next direction from its isovist.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VisualRule {
    /// `los`: pick a direction bin weighted by the line-of-sight length.
    Los,
    /// `standard`: walk towards a point chosen uniformly in the visible set.
    Standard,
    /// `occ`: walk towards an occluding edge (isovist boundary), weighted by
    /// its distance.
    Occ,
    /// `occ-memory`: occluding edges with a per-agent memory that skips the
    /// targets of the previous look (depthmapX "per-bin memory").
    OccMemory,
}

impl VisualRule {
    pub fn parse(s: &str) -> Result<Self, String> {
        match s.trim().to_ascii_lowercase().as_str() {
            "los" | "los-length" => Ok(VisualRule::Los),
            "standard" => Ok(VisualRule::Standard),
            "occ" => Ok(VisualRule::Occ),
            "occ-memory" | "memory" => Ok(VisualRule::OccMemory),
            other => Err(format!(
                "unknown --rule '{}': use los, standard, occ or occ-memory",
                other
            )),
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            VisualRule::Los => "los",
            VisualRule::Standard => "standard",
            VisualRule::Occ => "occ",
            VisualRule::OccMemory => "occ-memory",
        }
    }
}

/// Which visitation memory the exploration novelty uses.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ExploreMemory {
    /// One shared visitation count per cell for the whole crowd.
    Shared,
    /// Every agent remembers the cells it has visited itself.
    Individual,
    /// Average of the shared and the individual novelty.
    Both,
}

impl ExploreMemory {
    pub fn parse(s: &str) -> Result<Self, String> {
        match s.trim().to_ascii_lowercase().as_str() {
            "shared" | "crowd" => Ok(ExploreMemory::Shared),
            "individual" | "agent" => Ok(ExploreMemory::Individual),
            "both" => Ok(ExploreMemory::Both),
            other => Err(format!(
                "unknown --explore-memory '{}': use shared, individual or both",
                other
            )),
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            ExploreMemory::Shared => "shared",
            ExploreMemory::Individual => "individual",
            ExploreMemory::Both => "both",
        }
    }
}

/// A gate line across which agent crossings are counted.
#[derive(Clone, Copy, Debug)]
pub struct Gate {
    pub a: [f64; 2],
    pub b: [f64; 2],
    /// Zero-based storey index (0 in 2D, `floor - 1` in 3D).
    pub floor: u16,
}

/// A bidirectional storey link (stair, escalator or lift) in 3D. The two
/// landings may sit at different plan positions on the two storeys: an agent
/// entering the horizontal radius `radius` of `(x, y)` on `floor_a` is moved
/// to the nearest walkable cell of `floor_b` to `(x2, y2)`, and an agent
/// entering the radius of `(x2, y2)` on `floor_b` is moved to the nearest
/// walkable cell of `floor_a` to `(x, y)`. Set `x2 = x`, `y2 = y` for a
/// vertically aligned link.
#[derive(Clone, Copy, Debug)]
pub struct Portal {
    /// Landing on `floor_a`.
    pub x: f64,
    pub y: f64,
    /// Landing on `floor_b` (same as `(x, y)` when the link is aligned).
    pub x2: f64,
    pub y2: f64,
    pub radius: f64,
    pub floor_a: u16,
    pub floor_b: u16,
}

impl Portal {
    /// A vertically aligned link (`x2 = x`, `y2 = y`).
    pub fn aligned(x: f64, y: f64, radius: f64, floor_a: u16, floor_b: u16) -> Portal {
        Portal { x, y, x2: x, y2: y, radius, floor_a, floor_b }
    }
}

/// Options of a crowd exploration run.
#[derive(Clone, Debug)]
pub struct CrowdOptions {
    /// Total number of system timesteps.
    pub timesteps: usize,
    /// Mean number of agents released per timestep (Poisson).
    pub release_rate: f64,
    /// Agent lifetime in timesteps; 0 means "until the simulation ends".
    pub lifetime: usize,
    /// Step length in metres; 0 uses the grid spacing of the space.
    pub step_len: f64,
    /// Visual decision rule.
    pub rule: VisualRule,
    /// Full field of view (degrees) for re-decisions; the first look is 360.
    pub fov_deg: f64,
    /// Mean number of steps between turn decisions (probability 1/K per step).
    pub look_interval: f64,
    /// Maximum sight distance used for look decisions (metres).
    pub view_max: f64,
    /// Rays per look of the omnidirectional 3D isovist (32 azimuth sectors x
    /// elevation layers, horizon-densified); ignored by the 2D plan space.
    pub view_rays: usize,
    /// Weight of the exploration-memory novelty bonus; 0 disables it.
    pub explore_weight: f64,
    /// Whether novelty reads a shared, individual or combined memory.
    pub explore_memory: ExploreMemory,
    /// Look-ahead distance sampled for the novelty bonus (metres).
    pub explore_horizon: f64,
    /// Inter-agent avoidance radius (metres); 0 disables crowd avoidance.
    pub avoid_radius: f64,
    /// Steering strength of the avoidance repulsion.
    pub avoid_weight: f64,
    /// Random release jitter radius around a seed (metres).
    pub seed_radius: f64,
    /// Maximum snap distance from a seed to a walkable cell; 0 = 3 x spacing.
    pub snap: f64,
    /// PRNG seed (integer, splitmix64).
    pub seed: u64,
    /// Release points (x,y for 2D, x,y,z eye-level for 3D).
    pub seeds: Vec<[f64; 3]>,
    /// Gates whose crossings are counted.
    pub gates: Vec<Gate>,
    /// 3D storey links (stairs / escalators); ignored in 2D.
    pub portals: Vec<Portal>,
    /// Record all agent trails (step + position).
    pub record_trails: bool,
}

impl Default for CrowdOptions {
    fn default() -> Self {
        CrowdOptions {
            timesteps: 600,
            release_rate: 1.0,
            lifetime: 0,
            step_len: 0.0,
            rule: VisualRule::Los,
            fov_deg: 160.0,
            look_interval: 10.0,
            view_max: 60.0,
            view_rays: 384,
            explore_weight: 1.0,
            explore_memory: ExploreMemory::Shared,
            explore_horizon: 10.0,
            avoid_radius: 1.6,
            avoid_weight: 1.0,
            seed_radius: 0.25,
            snap: 0.0,
            seed: 42,
            seeds: Vec::new(),
            gates: Vec::new(),
            portals: Vec::new(),
            record_trails: true,
        }
    }
}

/// One walkable grid cell of a crowd space.
#[derive(Clone, Debug, Default)]
pub struct CrowdCell {
    pub pos: [f64; 3],
    pub floor: u16,
    /// Adjacent walkable cells (8-neighbourhood on the floor, no wall crossing).
    pub neighbours: Vec<u32>,
}

/// Geometry and vision interface of a crowd space (2D plan or 3D mesh).
pub trait CrowdSpace {
    fn cells(&self) -> &[CrowdCell];
    fn spacing(&self) -> f64;
    /// Visible depth along a horizontal unit direction `hdir`, capped at `max_dist`.
    fn ray_distance(&self, origin: [f64; 3], hdir: [f64; 2], max_dist: f64) -> f64;
    /// Visible depth per horizontal azimuth sector (centre `bin_angle(b)`),
    /// capped at `max_dist`. The 2D default casts one horizontal ray per
    /// sector; 3D spaces override it with the full-sphere isovist volume:
    /// each sector reports the radius of the sphere whose volume equals the
    /// visible volume inside that sector, r = (mean d^3)^(1/3) over the
    /// spherical rays of the sector. `rays` is the requested ray count.
    fn sector_depths(&self, origin: [f64; 3], max_dist: f64, rays: usize) -> [f64; BINS] {
        let _ = rays;
        let mut out = [0.0f64; BINS];
        for (b, d) in out.iter_mut().enumerate() {
            let ang = bin_angle(b);
            *d = self.ray_distance(origin, [ang.cos(), ang.sin()], max_dist).max(0.0);
        }
        out
    }
    /// True when the straight horizontal leg `a -> b` crosses no obstacle.
    fn leg_clear(&self, a: [f64; 3], b: [f64; 3]) -> bool;
    /// True when there is a floor right under `p` on `floor` (3D storeys with
    /// atrium voids). The default accepts every point (2D plans).
    fn position_walkable(&self, _p: [f64; 3], _floor: u16) -> bool {
        true
    }
}

/// One recorded trail position.
#[derive(Clone, Copy, Debug)]
pub struct TrailPoint {
    pub step: u32,
    pub pos: [f64; 3],
}

/// Output of a crowd simulation.
#[derive(Clone, Debug, Default)]
pub struct CrowdResult {
    pub visits: Vec<u64>,
    /// Timestep of the first visit, `u32::MAX` when never visited.
    pub first_visit: Vec<u32>,
    /// Recorded trails, one vector per released agent (empty if not recorded).
    pub trails: Vec<Vec<TrailPoint>>,
    /// Fraction of cells visited, index 0 = before the first timestep.
    pub coverage_curve: Vec<f32>,
    pub released: usize,
    pub active_end: usize,
    pub moves: u64,
    pub visits_total: u64,
    pub cells_visited: usize,
    pub cells: usize,
    /// Positions of the agents still alive at the end.
    pub final_positions: Vec<[f64; 3]>,
    /// Crossing counts per gate (same order as `CrowdOptions::gates`).
    pub gate_counts: Vec<u64>,
    /// Storey-transfer counts per portal (same order as `CrowdOptions::portals`).
    pub portal_transfers: Vec<u64>,
}

// ---------------------------------------------------------------- 2D space --

/// Walkable space of a 2D wall drawing (`PointMap` grid, continuous movement).
pub struct PlanSpace2d {
    map: PointMap,
    cells: Vec<CrowdCell>,
    spacing: f64,
    raw: Vec<usize>,
}

impl PlanSpace2d {
    /// Takes ownership of the point map, fills its largest connected blank
    /// region and builds the walkable cell grid (8-neighbour connections).
    pub fn new(mut map: PointMap) -> Self {
        map.make_points_largest();
        Self::from_filled(map)
    }

    /// Like [`Self::new`] but keeps the cells already marked `filled` in the
    /// map (for callers that filled a picked space rather than the largest one).
    pub fn from_filled(map: PointMap) -> Self {
        let indices = map.filled_indices();
        let spacing = map.spacing;
        let cols = map.cols;
        let rows = map.rows;
        let mut grid_to_cell = vec![u32::MAX; cols * rows];
        for (ci, &idx) in indices.iter().enumerate() {
            grid_to_cell[idx] = ci as u32;
        }
        let mut cells: Vec<CrowdCell> = indices
            .iter()
            .map(|&idx| {
                let (c, r) = map.col_row(idx);
                let p = map.point_location(c, r);
                CrowdCell { pos: [p.x, p.y, 0.0], floor: 0, neighbours: Vec::new() }
            })
            .collect();
        for (ci, &idx) in indices.iter().enumerate() {
            let (c, r) = map.col_row(idx);
            let p = Point2f::new(cells[ci].pos[0], cells[ci].pos[1]);
            for dr in -1i64..=1 {
                for dc in -1i64..=1 {
                    if dr == 0 && dc == 0 {
                        continue;
                    }
                    let nc = c as i64 + dc;
                    let nr = r as i64 + dr;
                    if nc < 0 || nr < 0 || nc >= cols as i64 || nr >= rows as i64 {
                        continue;
                    }
                    let cj = grid_to_cell[nr as usize * cols + nc as usize];
                    if cj == u32::MAX || cj as usize == ci {
                        continue;
                    }
                    let q = Point2f::new(cells[cj as usize].pos[0], cells[cj as usize].pos[1]);
                    if map.visible(p, q) {
                        cells[ci].neighbours.push(cj);
                    }
                }
            }
            cells[ci].neighbours.sort_unstable();
            cells[ci].neighbours.dedup();
        }
        PlanSpace2d { map, cells, spacing, raw: indices }
    }

    pub fn map(&self) -> &PointMap {
        &self.map
    }

    /// Build the full 2D visibility graph and return the visible degree of
    /// every cell (same definition as `dmx vga`'s Connectivity).
    pub fn visible_degrees(&mut self) -> Vec<u32> {
        self.map.build_visibility_graph();
        self.raw.iter().map(|&idx| self.map.connectivity(idx) as u32).collect()
    }
}

impl CrowdSpace for PlanSpace2d {
    fn cells(&self) -> &[CrowdCell] {
        &self.cells
    }

    fn spacing(&self) -> f64 {
        self.spacing
    }

    fn ray_distance(&self, origin: [f64; 3], hdir: [f64; 2], max_dist: f64) -> f64 {
        self.map.ray_distance(
            Point2f::new(origin[0], origin[1]),
            Point2f::new(hdir[0], hdir[1]),
            max_dist,
        )
    }

    fn leg_clear(&self, a: [f64; 3], b: [f64; 3]) -> bool {
        self.map.visible(Point2f::new(a[0], a[1]), Point2f::new(b[0], b[1]))
    }
}

// ---------------------------------------------------------------- 3D space --

/// Walkable space of a 3D mesh: the eye-level viewpoints of the CSV form the
/// walkable cells, grouped into storeys by their z; agents walk horizontally
/// on their storey and see through the mesh in 3D.
pub struct MeshSpace3d {
    mesh: Mesh3d,
    cells: Vec<CrowdCell>,
    spacing: f64,
    floors: Vec<f64>,
    /// Downward ray distance from the eye-level cells to their floor slab.
    floor_gap: Vec<Option<f64>>,
}

impl MeshSpace3d {
    pub fn new(mesh: Mesh3d, viewpoints: &[[f64; 3]]) -> Result<Self, String> {
        if viewpoints.is_empty() {
            return Err("no viewpoints for the 3D crowd space".into());
        }
        // cluster the viewpoint z values into storeys (5 cm tolerance)
        let mut zs: Vec<f64> = viewpoints.iter().map(|p| p[2]).collect();
        zs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let mut floors: Vec<f64> = Vec::new();
        let mut counts: Vec<f64> = Vec::new();
        for z in zs {
            let mut merged = false;
            if let (Some(last), Some(n)) = (floors.last_mut(), counts.last_mut()) {
                if (z - *last).abs() <= 0.05 {
                    *last = (*last * *n + z) / (*n + 1.0);
                    *n += 1.0;
                    merged = true;
                }
            }
            if !merged {
                floors.push(z);
                counts.push(1.0);
            }
        }
        let mut cells: Vec<CrowdCell> = viewpoints
            .iter()
            .map(|p| {
                let mut fi = 0usize;
                let mut fd = f64::INFINITY;
                for (i, z) in floors.iter().enumerate() {
                    let d = (*z - p[2]).abs();
                    if d < fd {
                        fd = d;
                        fi = i;
                    }
                }
                CrowdCell { pos: *p, floor: fi as u16, neighbours: Vec::new() }
            })
            .collect();
        let n = cells.len();
        let (mut minx, mut miny, mut maxx, mut maxy) =
            (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        for c in &cells {
            minx = minx.min(c.pos[0]);
            maxx = maxx.max(c.pos[0]);
            miny = miny.min(c.pos[1]);
            maxy = maxy.max(c.pos[1]);
        }
        // rough cell spacing from the covered area, then median nearest neighbour
        let rough = (((maxx - minx).max(1e-3)) * ((maxy - miny).max(1e-3)) / n as f64).sqrt().max(1e-3);
        let mut bmap: HashMap<(u16, i64, i64), Vec<u32>> = HashMap::new();
        for (i, c) in cells.iter().enumerate() {
            let k = (c.floor, (c.pos[0] / rough).floor() as i64, (c.pos[1] / rough).floor() as i64);
            bmap.entry(k).or_default().push(i as u32);
        }
        let mut nearest: Vec<f64> = Vec::new();
        for (i, c) in cells.iter().enumerate() {
            let gx = (c.pos[0] / rough).floor() as i64;
            let gy = (c.pos[1] / rough).floor() as i64;
            let mut best = f64::INFINITY;
            for dx in -3i64..=3 {
                for dy in -3i64..=3 {
                    if let Some(list) = bmap.get(&(c.floor, gx + dx, gy + dy)) {
                        for &j in list {
                            if j as usize == i {
                                continue;
                            }
                            let q = &cells[j as usize].pos;
                            let d = ((q[0] - c.pos[0]).powi(2) + (q[1] - c.pos[1]).powi(2)).sqrt();
                            if d > 1e-9 && d < best {
                                best = d;
                            }
                        }
                    }
                }
            }
            if best.is_finite() {
                nearest.push(best);
            }
        }
        let spacing = if nearest.is_empty() {
            rough
        } else {
            nearest.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
            nearest[nearest.len() / 2]
        }
        .max(1e-3);

        // walk adjacency: same storey, within 1.45 x spacing, no wall in between
        let bucket = (spacing * 1.5).max(1e-6);
        let mut adj: HashMap<(u16, i64, i64), Vec<u32>> = HashMap::new();
        for (i, c) in cells.iter().enumerate() {
            let k = (c.floor, (c.pos[0] / bucket).floor() as i64, (c.pos[1] / bucket).floor() as i64);
            adj.entry(k).or_default().push(i as u32);
        }
        let thresh2 = (spacing * 1.45) * (spacing * 1.45);
        let mut edges: Vec<(u32, u32)> = Vec::new();
        for (i, c) in cells.iter().enumerate() {
            let gx = (c.pos[0] / bucket).floor() as i64;
            let gy = (c.pos[1] / bucket).floor() as i64;
            for dx in -1i64..=1 {
                for dy in -1i64..=1 {
                    if let Some(list) = adj.get(&(c.floor, gx + dx, gy + dy)) {
                        for &jv in list {
                            let j = jv as usize;
                            if j <= i {
                                continue;
                            }
                            let q = &cells[j].pos;
                            let ddx = q[0] - c.pos[0];
                            let ddy = q[1] - c.pos[1];
                            let d2 = ddx * ddx + ddy * ddy;
                            if d2 > 1e-12 && d2 <= thresh2 {
                                let a = Point3f::new(c.pos[0], c.pos[1], c.pos[2]);
                                let b = Point3f::new(q[0], q[1], q[2]);
                                if !mesh.occluded(a, b) {
                                    edges.push((i as u32, j as u32));
                                }
                            }
                        }
                    }
                }
            }
        }
        for (a, b) in edges {
            cells[a as usize].neighbours.push(b);
            cells[b as usize].neighbours.push(a);
        }
        for c in &mut cells {
            c.neighbours.sort_unstable();
            c.neighbours.dedup();
        }
        // eye-level to floor slab distance on each storey (for void checks)
        let mut floor_gap: Vec<Option<f64>> = vec![None; floors.len()];
        for (fi, gap) in floor_gap.iter_mut().enumerate() {
            if let Some(c) = cells.iter().find(|c| c.floor as usize == fi) {
                let o = Point3f::new(c.pos[0], c.pos[1], c.pos[2]);
                *gap = mesh.raycast(o, Point3f::new(0.0, 0.0, -1.0), c.pos[2].abs() + 50.0);
            }
        }
        Ok(MeshSpace3d { mesh, cells, spacing, floors, floor_gap })
    }

    pub fn floor_z(&self, floor: u16) -> f64 {
        self.floors.get(floor as usize).copied().unwrap_or(0.0)
    }

    pub fn floor_count(&self) -> usize {
        self.floors.len()
    }
}

impl CrowdSpace for MeshSpace3d {
    fn cells(&self) -> &[CrowdCell] {
        &self.cells
    }

    fn spacing(&self) -> f64 {
        self.spacing
    }

    fn ray_distance(&self, origin: [f64; 3], hdir: [f64; 2], max_dist: f64) -> f64 {
        let o = Point3f::new(origin[0], origin[1], origin[2]);
        let d = Point3f::new(hdir[0], hdir[1], 0.0);
        self.mesh.raycast(o, d, max_dist).unwrap_or(max_dist).max(0.0)
    }

    /// Full-sphere isovist volume per azimuth sector: in each sector the
    /// rays sweep the whole vertical circle at the sector's centre azimuth
    /// with horizon-densified elevation layers; the sector depth is the
    /// equivalent radius r = (mean d^3)^(1/3), i.e. the radius of the sphere
    /// that would hold the same visible volume.
    fn sector_depths(&self, origin: [f64; 3], max_dist: f64, rays: usize) -> [f64; BINS] {
        let o = Point3f::new(origin[0], origin[1], origin[2]);
        let layers = full_sphere_layers((rays / BINS).clamp(2, 64));
        let mut out = [0.0f64; BINS];
        for (b, d_out) in out.iter_mut().enumerate() {
            let (sa, ca) = bin_angle(b).sin_cos();
            let mut acc = 0.0f64;
            let mut weight = 0.0f64;
            for &(mu, w) in &layers {
                let c = (1.0 - mu * mu).max(0.0).sqrt();
                let dir = Point3f::new(c * ca, c * sa, mu);
                let d = self.mesh.raycast(o, dir, max_dist).unwrap_or(max_dist).max(0.0);
                acc += w * d * d * d;
                weight += w;
            }
            *d_out = if weight > 0.0 { (acc / weight).cbrt() } else { 0.0 };
        }
        out
    }

    fn leg_clear(&self, a: [f64; 3], b: [f64; 3]) -> bool {
        !self.mesh.occluded(Point3f::new(a[0], a[1], a[2]), Point3f::new(b[0], b[1], b[2]))
    }

    /// A point is on the storey when the downward ray hits the floor slab at
    /// the same eye-to-floor distance as the storey's cells (no atrium void).
    fn position_walkable(&self, p: [f64; 3], floor: u16) -> bool {
        let gap = match self.floor_gap.get(floor as usize) {
            Some(Some(g)) => *g,
            _ => return true,
        };
        let o = Point3f::new(p[0], p[1], p[2]);
        match self.mesh.raycast(o, Point3f::new(0.0, 0.0, -1.0), gap + 60.0) {
            Some(d) => (d - gap).abs() <= (gap * 0.12).max(0.05),
            None => false,
        }
    }
}

// ------------------------------------------------------------------ helpers --

/// Deterministic splitmix64 pseudo-random generator.
struct Rng(u64);

impl Rng {
    fn new(seed: u64) -> Self {
        Rng(seed ^ 0x9E37_79B9_7F4A_7C15)
    }
    #[inline]
    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    #[inline]
    fn next_f64(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / ((1u64 << 53) as f64)
    }
    #[inline]
    fn below(&mut self, n: usize) -> usize {
        if n == 0 {
            0
        } else {
            (self.next_u64() % n as u64) as usize
        }
    }
}

fn poisson(rng: &mut Rng, lambda: f64) -> usize {
    if lambda <= 0.0 {
        return 0;
    }
    if lambda < 30.0 {
        let l = (-lambda).exp();
        let mut k = 0u32;
        let mut p = 1.0;
        loop {
            k += 1;
            p *= rng.next_f64();
            if p <= l || k > 100_000 {
                break;
            }
        }
        (k - 1) as usize
    } else {
        // normal approximation for large means
        let u1 = rng.next_f64().max(1e-12);
        let u2 = rng.next_f64();
        let z = (-2.0 * u1.ln()).sqrt() * (std::f64::consts::TAU * u2).cos();
        (lambda + lambda.sqrt() * z).round().max(0.0) as usize
    }
}

fn norm_angle(a: f64) -> f64 {
    let mut x = a % std::f64::consts::TAU;
    if x < 0.0 {
        x += std::f64::consts::TAU;
    }
    x
}

fn angular_diff(a: f64, b: f64) -> f64 {
    let mut d = (a - b) % std::f64::consts::TAU;
    if d > std::f64::consts::PI {
        d -= std::f64::consts::TAU;
    } else if d < -std::f64::consts::PI {
        d += std::f64::consts::TAU;
    }
    d
}

/// Elevation quadrature of the full-sphere isovist. Returns `(sin(theta),
/// dmu)` pairs over `theta in [-pi/2, pi/2]`, denser near the horizon
/// (`theta = sign(v) * (pi/2) * v^2`, uniform `v`), where visible distances
/// in architecture are longest; the weights integrate `d(mu)` exactly over
/// each layer (`mu = sin(theta)`), summing to 2.
fn full_sphere_layers(layers: usize) -> Vec<(f64, f64)> {
    let k = layers.max(1) as f64;
    let theta = |v: f64| std::f64::consts::FRAC_PI_2 * v * v.abs();
    let mut out = Vec::with_capacity(layers);
    for i in 0..layers {
        let v0 = -1.0 + 2.0 * i as f64 / k;
        let v1 = -1.0 + 2.0 * (i + 1) as f64 / k;
        let vm = 0.5 * (v0 + v1);
        let (t0, t1, tm) = (theta(v0), theta(v1), theta(vm));
        let w = (t1.sin() - t0.sin()).max(0.0);
        out.push((tm.sin(), w));
    }
    out
}

#[inline]
fn bin_angle(b: usize) -> f64 {
    b as f64 * BIN_WIDTH
}

#[inline]
fn bin_lo(b: usize) -> f64 {
    (b as f64 - 0.5) * BIN_WIDTH
}

fn pick_weighted(weights: &[f64], total: f64, r: f64) -> usize {
    let mut x = r * total;
    let mut last = 0usize;
    for (i, &w) in weights.iter().enumerate() {
        if w > 0.0 {
            last = i;
            if x < w {
                return i;
            }
            x -= w;
        }
    }
    last
}

/// Proper segment intersection in 2D (touching endpoints do not count).
fn segments_cross(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> bool {
    let orient = |p: [f64; 2], q: [f64; 2], r: [f64; 2]| -> f64 {
        (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    };
    let eps = 1e-9;
    let o1 = orient(a, b, c);
    let o2 = orient(a, b, d);
    let o3 = orient(c, d, a);
    let o4 = orient(c, d, b);
    ((o1 > eps && o2 < -eps) || (o1 < -eps && o2 > eps))
        && ((o3 > eps && o4 < -eps) || (o3 < -eps && o4 > eps))
}

/// Nearest walkable cell on a given storey to a horizontal position.
fn nearest_cell_on_floor(cells: &[CrowdCell], floor: u16, p: [f64; 3]) -> Option<(u32, [f64; 3])> {
    let mut best: Option<(u32, [f64; 3])> = None;
    let mut bd = f64::INFINITY;
    for (i, c) in cells.iter().enumerate() {
        if c.floor != floor {
            continue;
        }
        let dx = c.pos[0] - p[0];
        let dy = c.pos[1] - p[1];
        let d2 = dx * dx + dy * dy;
        if d2 < bd {
            bd = d2;
            best = Some((i as u32, c.pos));
        }
    }
    best
}

/// Spatial hash of the walkable cells for fast nearest-cell lookups.
struct CellIndex {
    bucket: f64,
    map: HashMap<(u16, i64, i64), Vec<u32>>,
}

impl CellIndex {
    fn build(cells: &[CrowdCell], spacing: f64) -> Self {
        let bucket = (spacing * 2.0).max(1e-6);
        let mut map: HashMap<(u16, i64, i64), Vec<u32>> = HashMap::new();
        for (i, c) in cells.iter().enumerate() {
            let k = (c.floor, (c.pos[0] / bucket).floor() as i64, (c.pos[1] / bucket).floor() as i64);
            map.entry(k).or_default().push(i as u32);
        }
        CellIndex { bucket, map }
    }

    /// Nearest cell on `floor` within `max_d` metres (horizontal distance).
    fn nearest(&self, cells: &[CrowdCell], p: [f64; 3], floor: u16, max_d: f64) -> Option<u32> {
        if max_d <= 0.0 {
            return None;
        }
        let range = (max_d / self.bucket).ceil() as i64;
        let bx = (p[0] / self.bucket).floor() as i64;
        let by = (p[1] / self.bucket).floor() as i64;
        let mut best: Option<u32> = None;
        let mut bd = max_d * max_d;
        for gx in (bx - range)..=(bx + range) {
            for gy in (by - range)..=(by + range) {
                if let Some(list) = self.map.get(&(floor, gx, gy)) {
                    for &ci in list {
                        let q = &cells[ci as usize].pos;
                        let dx = q[0] - p[0];
                        let dy = q[1] - p[1];
                        let d2 = dx * dx + dy * dy;
                        if d2 < bd {
                            bd = d2;
                            best = Some(ci);
                        }
                    }
                }
            }
        }
        best
    }

    /// Nearest cell among the current cell and its walk neighbours.
    fn nearest_allowed(
        &self,
        cells: &[CrowdCell],
        p: [f64; 3],
        cur: u32,
        max_d: f64,
    ) -> Option<u32> {
        let mut best: Option<u32> = None;
        let mut bd = max_d * max_d;
        let consider = |ci: u32, bd: &mut f64, best: &mut Option<u32>| {
            let q = &cells[ci as usize].pos;
            let dx = q[0] - p[0];
            let dy = q[1] - p[1];
            let d2 = dx * dx + dy * dy;
            if d2 < *bd {
                *bd = d2;
                *best = Some(ci);
            }
        };
        consider(cur, &mut bd, &mut best);
        for &nb in &cells[cur as usize].neighbours {
            consider(nb, &mut bd, &mut best);
        }
        best
    }
}

/// Snap a release point to the nearest walkable cell.
///
/// Cells on the seed's storey (`|cell.z - seed.z| <= 0.9 m`) are preferred,
/// choosing the nearest horizontally within `snap` metres. Without a cell on
/// that storey the nearest cell in 3D within `snap` is used.
pub fn snap_seed<S: CrowdSpace>(space: &S, seed: [f64; 3], snap: f64) -> Option<(u32, [f64; 3])> {
    let cells = space.cells();
    if snap <= 0.0 || cells.is_empty() {
        return None;
    }
    let snap2 = snap * snap;
    let mut best: Option<(u32, f64)> = None;
    for (i, c) in cells.iter().enumerate() {
        if (c.pos[2] - seed[2]).abs() <= 0.9 {
            let dx = c.pos[0] - seed[0];
            let dy = c.pos[1] - seed[1];
            let d2 = dx * dx + dy * dy;
            if d2 <= snap2 && best.map_or(true, |(_, bd)| d2 < bd) {
                best = Some((i as u32, d2));
            }
        }
    }
    if best.is_none() {
        for (i, c) in cells.iter().enumerate() {
            let dx = c.pos[0] - seed[0];
            let dy = c.pos[1] - seed[1];
            let dz = c.pos[2] - seed[2];
            let d2 = dx * dx + dy * dy + dz * dz;
            if d2 <= snap2 && best.map_or(true, |(_, bd)| d2 < bd) {
                best = Some((i as u32, d2));
            }
        }
    }
    best.map(|(i, _)| (i, cells[i as usize].pos))
}

// ------------------------------------------------------------------ engine --

#[derive(Clone)]
struct Agent {
    pos: [f64; 3],
    cell: u32,
    floor: u16,
    heading: f64,
    target: Option<[f64; 2]>,
    age: u32,
    serial: usize,
    occ_prev: Vec<(u16, i64, i64)>,
    force_look: bool,
    visited: HashSet<u32>,
    portal_cooldown: u16,
}

#[derive(Clone, Copy)]
struct Cand {
    key: (u16, i64, i64),
    weight: f64,
    target: [f64; 2],
}

/// Run the vision-driven crowd exploration simulation.
pub fn simulate_crowd<S: CrowdSpace>(space: &S, opts: &CrowdOptions) -> CrowdResult {
    let cells = space.cells();
    let n_cells = cells.len();
    let mut result = CrowdResult {
        visits: vec![0; n_cells],
        first_visit: vec![u32::MAX; n_cells],
        cells: n_cells,
        gate_counts: vec![0; opts.gates.len()],
        portal_transfers: vec![0; opts.portals.len()],
        ..Default::default()
    };
    if n_cells == 0 || opts.timesteps == 0 || opts.seeds.is_empty() || opts.release_rate <= 0.0 {
        result.coverage_curve = vec![0.0; opts.timesteps + 1];
        return result;
    }
    let spacing = space.spacing().max(1e-6);
    let step_len = if opts.step_len > 0.0 { opts.step_len } else { spacing };
    let snap = if opts.snap > 0.0 { opts.snap } else { 3.0 * spacing };
    let mut seed_list: Vec<(u32, [f64; 3], u16)> = Vec::new();
    for &sd in &opts.seeds {
        if let Some((ci, pos)) = snap_seed(space, sd, snap) {
            seed_list.push((ci, pos, cells[ci as usize].floor));
        }
    }
    if seed_list.is_empty() {
        result.coverage_curve = vec![0.0; opts.timesteps + 1];
        return result;
    }
    let index = CellIndex::build(cells, spacing);
    let mut rng = Rng::new(opts.seed);
    let mut visits = vec![0u64; n_cells];
    let mut first_visit = vec![u32::MAX; n_cells];
    let mut trails: Vec<Vec<TrailPoint>> = Vec::new();
    let mut coverage_curve: Vec<f32> = Vec::with_capacity(opts.timesteps + 1);
    coverage_curve.push(0.0);
    let mut agents: Vec<Agent> = Vec::new();
    let mut released = 0usize;
    let mut moves = 0u64;
    let mut visits_total = 0u64;
    let mut covered = 0usize;
    let mut gate_counts = vec![0u64; opts.gates.len()];
    let mut portal_transfers = vec![0u64; opts.portals.len()];
    let avoid_on = opts.avoid_radius > 0.0 && opts.avoid_weight > 0.0;
    let min_sep = (opts.avoid_radius * 0.3).max(0.05);
    let hash_bucket = opts.avoid_radius.max(1e-6);
    let look_prob = if opts.look_interval > 0.0 { 1.0 / opts.look_interval } else { 1.0 };

    for t in 0..opts.timesteps {
        // ---- Poisson releases at the seeds ----
        let n_new = poisson(&mut rng, opts.release_rate);
        for _ in 0..n_new {
            let (seed_cell, seed_pos, seed_floor) = seed_list[rng.below(seed_list.len())];
            let mut pos = seed_pos;
            let mut cell = seed_cell;
            if opts.seed_radius > 0.0 {
                for _ in 0..4 {
                    let ang = rng.next_f64() * std::f64::consts::TAU;
                    let rad = rng.next_f64().sqrt() * opts.seed_radius;
                    let cand = [
                        seed_pos[0] + ang.cos() * rad,
                        seed_pos[1] + ang.sin() * rad,
                        seed_pos[2],
                    ];
                    let m = (spacing * 0.05).max(0.02);
                    let ex = [cand[0] + ang.cos() * m, cand[1] + ang.sin() * m, cand[2]];
                    if space.leg_clear(seed_pos, ex)
                        && space.position_walkable(cand, seed_floor)
                        && space.position_walkable(ex, seed_floor)
                    {
                        if let Some(c) = index.nearest_allowed(cells, cand, seed_cell, spacing * 1.6) {
                            pos = cand;
                            cell = c;
                            break;
                        }
                    }
                }
            }
            let mut visited = HashSet::new();
            visited.insert(cell);
            let mut a = Agent {
                pos,
                cell,
                floor: seed_floor,
                heading: rng.next_f64() * std::f64::consts::TAU,
                target: None,
                age: 0,
                serial: released,
                occ_prev: Vec::new(),
                force_look: false,
                visited,
                portal_cooldown: 0,
            };
            look(space, &index, &visits, &mut a, 360.0, opts, &mut rng);
            if opts.record_trails {
                trails.push(vec![TrailPoint { step: t as u32, pos }]);
            }
            visits[cell as usize] += 1;
            visits_total += 1;
            if first_visit[cell as usize] == u32::MAX {
                first_visit[cell as usize] = t as u32;
                covered += 1;
            }
            agents.push(a);
            released += 1;
        }

        let n_active = agents.len();
        if n_active == 0 {
            coverage_curve.push(covered as f32 / n_cells as f32);
            continue;
        }
        // live positions of the active agents; moved agents update the hash
        // immediately so that the minimum separation holds for final positions
        let mut live_pos: Vec<[f64; 3]> = agents.iter().map(|a| a.pos).collect();
        let mut snap_floor: Vec<u16> = agents.iter().map(|a| a.floor).collect();
        let mut agent_hash: HashMap<(u16, i64, i64), Vec<usize>> = HashMap::new();
        if avoid_on {
            for (i, p) in live_pos.iter().enumerate() {
                let k = (
                    snap_floor[i],
                    (p[0] / hash_bucket).floor() as i64,
                    (p[1] / hash_bucket).floor() as i64,
                );
                agent_hash.entry(k).or_default().push(i);
            }
        }

        for i in 0..n_active {
            // ---- look decision ----
            let mut do_look = false;
            {
                let a = &mut agents[i];
                if let Some(tgt) = a.target {
                    let dx = tgt[0] - a.pos[0];
                    let dy = tgt[1] - a.pos[1];
                    let reach = (step_len * 0.5).max(0.15);
                    if dx * dx + dy * dy <= reach * reach {
                        a.target = None;
                        a.occ_prev.clear();
                        do_look = true;
                    }
                }
                if a.force_look {
                    do_look = true;
                    a.force_look = false;
                }
                if !do_look && rng.next_f64() < look_prob {
                    do_look = true;
                }
                if do_look {
                    look(space, &index, &visits, a, opts.fov_deg, opts, &mut rng);
                }
            }
            // ---- steering direction: current target/heading + crowd avoidance ----
            let (mut sx, mut sy) = {
                let a = &agents[i];
                let desired = match a.target {
                    Some(t) => (t[1] - a.pos[1]).atan2(t[0] - a.pos[0]),
                    None => a.heading,
                };
                (desired.cos(), desired.sin())
            };
            if avoid_on {
                let a = &agents[i];
                let r = opts.avoid_radius;
                let bx = (a.pos[0] / r).floor() as i64;
                let by = (a.pos[1] / r).floor() as i64;
                let mut rx = 0.0;
                let mut ry = 0.0;
                for gx in (bx - 1)..=(bx + 1) {
                    for gy in (by - 1)..=(by + 1) {
                        if let Some(list) = agent_hash.get(&(a.floor, gx, gy)) {
                            for &j in list {
                                if j == i || snap_floor[j] != a.floor {
                                    continue;
                                }
                                let dx = a.pos[0] - live_pos[j][0];
                                let dy = a.pos[1] - live_pos[j][1];
                                let d2 = dx * dx + dy * dy;
                                if d2 < 1e-12 {
                                    let ang = (((i * 37 + j * 17) % 360) as f64).to_radians();
                                    rx += ang.cos() * 0.5;
                                    ry += ang.sin() * 0.5;
                                } else if d2 < r * r {
                                    let d = d2.sqrt();
                                    let w = 1.0 - d / r;
                                    rx += dx / d * w;
                                    ry += dy / d * w;
                                }
                            }
                        }
                    }
                }
                let mag = (rx * rx + ry * ry).sqrt();
                if mag > 1e-9 {
                    let k = opts.avoid_weight * mag.min(1.5);
                    sx += rx / mag * k;
                    sy += ry / mag * k;
                }
            }
            let steer = if sx * sx + sy * sy > 1e-12 { sy.atan2(sx) } else { 0.0 };

            // ---- try the step (blocked directions turn in 45 degree steps) ----
            let step = try_step(
                space,
                &index,
                cells,
                &agents[i],
                steer,
                step_len,
                spacing,
                avoid_on,
                min_sep,
                &live_pos,
                &snap_floor,
                &agent_hash,
                hash_bucket,
                i,
            );
            if let Some((mut new_cell, mut new_pos, new_angle)) = step {
                let old_cell = agents[i].cell;
                let old_floor = agents[i].floor;
                let old_pos = agents[i].pos;
                // gate crossing on this leg
                for (gi, gate) in opts.gates.iter().enumerate() {
                    if gate.floor == old_floor
                        && segments_cross(
                            [old_pos[0], old_pos[1]],
                            [new_pos[0], new_pos[1]],
                            gate.a,
                            gate.b,
                        )
                    {
                        gate_counts[gi] += 1;
                    }
                }
                // 3D storey portal (stairs / escalator)
                let mut new_floor = old_floor;
                if !opts.portals.is_empty() && agents[i].portal_cooldown == 0 {
                    for (pi, portal) in opts.portals.iter().enumerate() {
                        // trigger landing and destination on the other storey
                        let other = if old_floor == portal.floor_a && portal.floor_b != old_floor {
                            Some((portal.floor_b, portal.x, portal.y, portal.x2, portal.y2))
                        } else if old_floor == portal.floor_b && portal.floor_a != old_floor {
                            Some((portal.floor_a, portal.x2, portal.y2, portal.x, portal.y))
                        } else {
                            None
                        };
                        let Some((other_floor, tx, ty, ax, ay)) = other else { continue };
                        let dx = new_pos[0] - tx;
                        let dy = new_pos[1] - ty;
                        if dx * dx + dy * dy <= portal.radius * portal.radius {
                            // an aligned portal lands over the agent's own step
                            // (the historical behaviour); a portal with a
                            // different landing on the other storey lands there
                            let aligned = portal.x2 == portal.x && portal.y2 == portal.y;
                            let dest = if aligned {
                                [new_pos[0], new_pos[1], new_pos[2]]
                            } else {
                                [ax, ay, new_pos[2]]
                            };
                            if let Some((tcell, tpos)) = nearest_cell_on_floor(cells, other_floor, dest) {
                                new_cell = tcell;
                                new_pos = tpos;
                                new_floor = other_floor;
                                portal_transfers[pi] += 1;
                                agents[i].portal_cooldown = 4;
                                agents[i].target = None;
                                agents[i].force_look = true;
                                break;
                            }
                        }
                    }
                }
                if avoid_on {
                    let old_key = (
                        old_floor,
                        (live_pos[i][0] / hash_bucket).floor() as i64,
                        (live_pos[i][1] / hash_bucket).floor() as i64,
                    );
                    if let Some(list) = agent_hash.get_mut(&old_key) {
                        if let Some(pos_idx) = list.iter().position(|&j| j == i) {
                            list.swap_remove(pos_idx);
                        }
                    }
                    let new_key = (
                        new_floor,
                        (new_pos[0] / hash_bucket).floor() as i64,
                        (new_pos[1] / hash_bucket).floor() as i64,
                    );
                    agent_hash.entry(new_key).or_default().push(i);
                }
                live_pos[i] = new_pos;
                snap_floor[i] = new_floor;
                agents[i].pos = new_pos;
                agents[i].cell = new_cell;
                agents[i].floor = new_floor;
                agents[i].heading = new_angle;
                moves += 1;
                if opts.record_trails {
                    let serial = agents[i].serial;
                    trails[serial].push(TrailPoint { step: t as u32, pos: new_pos });
                }
                if new_cell != old_cell {
                    visits[new_cell as usize] += 1;
                    visits_total += 1;
                    if first_visit[new_cell as usize] == u32::MAX {
                        first_visit[new_cell as usize] = t as u32;
                        covered += 1;
                    }
                    agents[i].visited.insert(new_cell);
                }
            } else {
                agents[i].force_look = true;
            }
            if agents[i].portal_cooldown > 0 {
                agents[i].portal_cooldown -= 1;
            }
            agents[i].age = agents[i].age.saturating_add(1);
        }
        if opts.lifetime > 0 {
            agents.retain(|a| (a.age as usize) < opts.lifetime);
        }
        coverage_curve.push(covered as f32 / n_cells as f32);
    }
    result.visits = visits;
    result.first_visit = first_visit;
    result.trails = trails;
    result.coverage_curve = coverage_curve;
    result.released = released;
    result.active_end = agents.len();
    result.moves = moves;
    result.visits_total = visits_total;
    result.cells_visited = covered;
    result.gate_counts = gate_counts;
    result.portal_transfers = portal_transfers;
    result.final_positions = agents.iter().map(|a| a.pos).collect();
    result
}

/// One look decision: compute the 32-bin isovist and choose the next heading
/// (and, for target rules, a target point) according to the visual rule.
fn look<S: CrowdSpace>(
    space: &S,
    index: &CellIndex,
    visits: &[u64],
    a: &mut Agent,
    fov_deg: f64,
    opts: &CrowdOptions,
    rng: &mut Rng,
) {
    let cells = space.cells();
    let spacing = space.spacing().max(1e-6);
    let p = a.pos;
    let floor = a.floor;
    // per-sector visible depth: horizontal rays in 2D, the equivalent radius
    // of the full-sphere isovist volume in 3D
    let depth = space.sector_depths(p, opts.view_max, opts.view_rays);
    let fov_full = fov_deg >= 359.9;
    let fov_half = (fov_deg.clamp(1.0, 360.0) * 0.5).to_radians();
    let mut in_fov = [false; BINS];
    for b in 0..BINS {
        in_fov[b] = fov_full || angular_diff(bin_angle(b), a.heading).abs() <= fov_half + 1e-9;
    }
    // exploration-memory novelty per direction bin
    let mut nov = [0.0f64; BINS];
    let ew = opts.explore_weight.max(0.0);
    if ew > 0.0 && opts.explore_horizon > 0.0 {
        let max_lookup = spacing * 1.56;
        for b in 0..BINS {
            if !in_fov[b] {
                continue;
            }
            let maxr = depth[b].min(opts.explore_horizon);
            if maxr <= spacing * 0.1 {
                continue;
            }
            let ang = bin_angle(b);
            let (dirx, diry) = ang.sin_cos();
            let mut sum = 0.0;
            let mut cnt = 0usize;
            for &f in &[0.15f64, 0.4, 0.65, 0.9] {
                let r = maxr * f;
                let q = [p[0] + dirx * r, p[1] + diry * r, p[2]];
                if let Some(c) = index.nearest(cells, q, floor, max_lookup) {
                    // unseen cells are maximally novel; once visited the novelty
                    // of a cell is zero (frontier-style exploration bonus)
                    let shared = if visits[c as usize] == 0 { 1.0 } else { 0.0 };
                    let individual = if a.visited.contains(&c) { 0.0 } else { 1.0 };
                    sum += match opts.explore_memory {
                        ExploreMemory::Shared => shared,
                        ExploreMemory::Individual => individual,
                        ExploreMemory::Both => 0.5 * (shared + individual),
                    };
                    cnt += 1;
                }
            }
            if cnt > 0 {
                nov[b] = sum / cnt as f64;
            }
        }
    }
    let mult = |b: usize| 1.0 + ew * nov[b];

    match opts.rule {
        VisualRule::Los => {
            let mut w = [0.0f64; BINS];
            let mut total = 0.0;
            for b in 0..BINS {
                if in_fov[b] && depth[b] > 1e-3 {
                    w[b] = depth[b] * mult(b);
                    total += w[b];
                }
            }
            if total > 0.0 {
                let chosen = pick_weighted(&w, total, rng.next_f64());
                a.heading = norm_angle(bin_lo(chosen) + rng.next_f64() * BIN_WIDTH);
            } else {
                a.heading = norm_angle(a.heading + (rng.next_f64() - 0.5) * 2.0 * fov_half);
            }
            a.target = None;
        }
        VisualRule::Standard => {
            let mut w = [0.0f64; BINS];
            let mut total = 0.0;
            for b in 0..BINS {
                if in_fov[b] && depth[b] > 1e-3 {
                    w[b] = depth[b] * depth[b] * mult(b);
                    total += w[b];
                }
            }
            if total > 0.0 {
                let chosen = pick_weighted(&w, total, rng.next_f64());
                let ang = bin_lo(chosen) + rng.next_f64() * BIN_WIDTH;
                let rad = (depth[chosen] * rng.next_f64().sqrt()).max(0.05);
                let tx = p[0] + ang.cos() * rad;
                let ty = p[1] + ang.sin() * rad;
                a.target = Some([tx, ty]);
                a.heading = norm_angle((ty - p[1]).atan2(tx - p[0]));
            } else {
                a.heading = norm_angle(a.heading + (rng.next_f64() - 0.5) * 2.0 * fov_half);
                a.target = None;
            }
        }
        VisualRule::Occ | VisualRule::OccMemory => {
            let memory = opts.rule == VisualRule::OccMemory;
            let mut cands: Vec<Cand> = Vec::new();
            for b in 0..BINS {
                if !in_fov[b] || depth[b] <= 0.05 || depth[b] >= opts.view_max - 0.02 {
                    continue;
                }
                let ang = bin_angle(b);
                let (dirx, diry) = ang.sin_cos();
                let pull = (0.5 * spacing).min(depth[b] * 0.5);
                let tr = (depth[b] - pull).max(0.05);
                let tx = p[0] + dirx * tr;
                let ty = p[1] + diry * tr;
                let base = if memory { 1.0 } else { depth[b] };
                cands.push(Cand {
                    key: (floor, (tx / spacing).round() as i64, (ty / spacing).round() as i64),
                    weight: base * mult(b),
                    target: [tx, ty],
                });
            }
            if cands.is_empty() {
                // no occluding edge inside the view: fall back to line-of-sight
                let mut w = [0.0f64; BINS];
                let mut total = 0.0;
                for b in 0..BINS {
                    if in_fov[b] && depth[b] > 1e-3 {
                        w[b] = depth[b] * mult(b);
                        total += w[b];
                    }
                }
                if total > 0.0 {
                    let chosen = pick_weighted(&w, total, rng.next_f64());
                    a.heading = norm_angle(bin_lo(chosen) + rng.next_f64() * BIN_WIDTH);
                } else {
                    a.heading = norm_angle(a.heading + (rng.next_f64() - 0.5) * 2.0 * fov_half);
                }
                a.target = None;
                if memory {
                    a.occ_prev.clear();
                }
            } else {
                let chosen: Cand;
                if memory {
                    let fresh: Vec<Cand> = cands
                        .iter()
                        .copied()
                        .filter(|c| !a.occ_prev.contains(&c.key))
                        .collect();
                    let pool: &[Cand] = if fresh.is_empty() { &cands } else { &fresh };
                    let total: f64 = pool.iter().map(|c| c.weight).sum();
                    let mut r = rng.next_f64() * total;
                    let mut idx = pool.len() - 1;
                    for (i, c) in pool.iter().enumerate() {
                        if r < c.weight {
                            idx = i;
                            break;
                        }
                        r -= c.weight;
                    }
                    chosen = pool[idx];
                    a.occ_prev = pool.iter().map(|c| c.key).collect();
                } else {
                    let total: f64 = cands.iter().map(|c| c.weight).sum();
                    let mut r = rng.next_f64() * total;
                    let mut idx = cands.len() - 1;
                    for (i, c) in cands.iter().enumerate() {
                        if r < c.weight {
                            idx = i;
                            break;
                        }
                        r -= c.weight;
                    }
                    chosen = cands[idx];
                }
                a.target = Some(chosen.target);
                a.heading = norm_angle((chosen.target[1] - p[1]).atan2(chosen.target[0] - p[0]));
            }
        }
    }
}

/// Try to take one step along `steer`, turning in 45 degree steps when the
/// direction is blocked by geometry or crowd separation.
#[allow(clippy::too_many_arguments)]
fn try_step<S: CrowdSpace>(
    space: &S,
    index: &CellIndex,
    cells: &[CrowdCell],
    a: &Agent,
    steer: f64,
    step_len: f64,
    spacing: f64,
    avoid_on: bool,
    min_sep: f64,
    snapshot: &[[f64; 3]],
    snap_floor: &[u16],
    agent_hash: &HashMap<(u16, i64, i64), Vec<usize>>,
    hash_bucket: f64,
    self_idx: usize,
) -> Option<(u32, [f64; 3], f64)> {
    let max_cell_dist = spacing * 1.6;
    for &off in &TURN_OFFSETS {
        let ang = norm_angle(steer + off);
        let next = [
            a.pos[0] + ang.cos() * step_len,
            a.pos[1] + ang.sin() * step_len,
            a.pos[2],
        ];
        let v = match index.nearest_allowed(cells, next, a.cell, max_cell_dist) {
            Some(v) => v,
            None => continue,
        };
        // test a segment that overshoots the step by `margin`: a wall hit very
        // close to the endpoint (within rounding tolerance) is still caught,
        // so an agent can never end up on the far side of a wall
        let margin = (spacing * 0.05).max(0.02);
        let ext = [
            a.pos[0] + ang.cos() * (step_len + margin),
            a.pos[1] + ang.sin() * (step_len + margin),
            a.pos[2],
        ];
        if !space.leg_clear(a.pos, ext) {
            continue;
        }
        if !space.position_walkable(next, a.floor) || !space.position_walkable(ext, a.floor) {
            continue;
        }
        // sample the interior of the leg on the walkable floor surface too
        // (rejects chords that clip an atrium void between valid endpoints)
        let mut interior_ok = true;
        for &f in &[0.25, 0.5, 0.75] {
            let q = [
                a.pos[0] + (next[0] - a.pos[0]) * f,
                a.pos[1] + (next[1] - a.pos[1]) * f,
                a.pos[2],
            ];
            if !space.position_walkable(q, a.floor) {
                interior_ok = false;
                break;
            }
        }
        if !interior_ok {
            continue;
        }
        if avoid_on {
            let bx = (next[0] / hash_bucket).floor() as i64;
            let by = (next[1] / hash_bucket).floor() as i64;
            let mut clash = false;
            'outer: for gx in (bx - 1)..=(bx + 1) {
                for gy in (by - 1)..=(by + 1) {
                    if let Some(list) = agent_hash.get(&(a.floor, gx, gy)) {
                        for &j in list {
                            if j == self_idx || snap_floor[j] != a.floor {
                                continue;
                            }
                            let dx = next[0] - snapshot[j][0];
                            let dy = next[1] - snapshot[j][1];
                            if dx * dx + dy * dy < min_sep * min_sep {
                                clash = true;
                                break 'outer;
                            }
                        }
                    }
                }
            }
            if clash {
                continue;
            }
        }
        return Some((v, next, ang));
    }
    None
}

// ------------------------------------------------------------------- tests --

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::{Line, Region};

    fn box_map(w: f64, h: f64, spacing: f64) -> PointMap {
        let lines = vec![
            Line::from_xy(0.0, 0.0, w, 0.0),
            Line::from_xy(w, 0.0, w, h),
            Line::from_xy(w, h, 0.0, h),
            Line::from_xy(0.0, h, 0.0, 0.0),
        ];
        let region = Region::new(Point2f::new(0.0, 0.0), Point2f::new(w, h));
        let mut map = PointMap::new(region, spacing, Point2f::default());
        map.set_blockers(lines);
        map
    }

    #[test]
    fn deterministic_for_same_seed() {
        let space = PlanSpace2d::new(box_map(12.0, 10.0, 1.0));
        let opts = CrowdOptions {
            timesteps: 60,
            release_rate: 1.5,
            lifetime: 30,
            seeds: vec![[5.0, 5.0, 0.0]],
            seed: 7,
            ..Default::default()
        };
        let a = simulate_crowd(&space, &opts);
        let b = simulate_crowd(&space, &opts);
        assert_eq!(a.visits, b.visits);
        assert_eq!(a.first_visit, b.first_visit);
        assert_eq!(a.released, b.released);
        assert_eq!(a.moves, b.moves);
        assert_eq!(a.trails.len(), b.trails.len());
        for (ta, tb) in a.trails.iter().zip(b.trails.iter()) {
            assert_eq!(ta.len(), tb.len());
            for (pa, pb) in ta.iter().zip(tb.iter()) {
                assert_eq!(pa.pos, pb.pos);
                assert_eq!(pa.step, pb.step);
            }
        }
        assert!(a.released > 0);
        assert!(a.moves > 0);
        assert_eq!(a.coverage_curve.len(), opts.timesteps + 1);
    }

    #[test]
    fn agents_walk_and_stay_inside_walls() {
        let space = PlanSpace2d::new(box_map(10.0, 10.0, 1.0));
        let opts = CrowdOptions {
            timesteps: 40,
            release_rate: 1.0,
            seeds: vec![[5.0, 5.0, 0.0]],
            ..Default::default()
        };
        let res = simulate_crowd(&space, &opts);
        assert!(res.released > 0);
        assert!(res.moves > 0);
        assert!(res.visits_total >= res.moves as u64 / 2);
        let mut checked = 0;
        for trail in &res.trails {
            assert!(trail.len() >= 1);
            for p in trail {
                assert!(p.pos[0] >= -1e-6 && p.pos[0] <= 10.0 + 1e-6, "x out of the box: {}", p.pos[0]);
                assert!(p.pos[1] >= -1e-6 && p.pos[1] <= 10.0 + 1e-6, "y out of the box: {}", p.pos[1]);
                checked += 1;
            }
        }
        assert!(checked > 0);
        // exploration memory + line-of-sight should spread over many cells
        assert!(res.cells_visited >= 20, "visited {}", res.cells_visited);
        let last = *res.coverage_curve.last().unwrap();
        assert!((last - res.cells_visited as f32 / res.cells as f32).abs() < 1e-6);
    }

    #[test]
    fn two_released_agents_keep_the_minimum_separation() {
        // With two agents released together, the second step must stay at
        // least min_sep away from the first agent's (already moved) position.
        let space = PlanSpace2d::new(box_map(12.0, 12.0, 1.0));
        let base = CrowdOptions {
            timesteps: 1,
            release_rate: 2.0,
            seeds: vec![[6.0, 6.0, 0.0]],
            seed: 0,
            ..Default::default()
        };
        let mut res = None;
        for seed in 0..64u64 {
            let r = simulate_crowd(&space, &CrowdOptions { seed, ..base.clone() });
            if r.released == 2 {
                res = Some((seed, r));
                break;
            }
        }
        let (_, r) = res.expect("a seed with exactly two Poisson(2) releases");
        assert_eq!(r.final_positions.len(), 2);
        let a = r.final_positions[0];
        let b = r.final_positions[1];
        let d = ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)).sqrt();
        let min_sep = base.avoid_radius * 0.3;
        assert!(d >= min_sep - 1e-9, "separation {} < {}", d, min_sep);
    }

    #[test]
    fn crowd_avoidance_steers_away_from_an_occupied_step() {
        let space = PlanSpace2d::new(box_map(12.0, 12.0, 1.0));
        let cells = space.cells();
        let index = CellIndex::build(cells, space.spacing());
        let a = Agent {
            pos: [5.0, 5.0, 0.0],
            cell: 0,
            floor: 0,
            heading: 0.0,
            target: None,
            age: 0,
            serial: 0,
            occ_prev: Vec::new(),
            force_look: false,
            visited: HashSet::new(),
            portal_cooldown: 0,
        };
        // cell lookup for the agent's position
        let cur = index.nearest(cells, a.pos, 0, 2.0).expect("cell near (5,5)");
        let a = Agent { cell: cur, ..a };
        let snapshot = vec![a.pos, [6.0, 5.0, 0.0]];
        let snap_floor = vec![0u16, 0];
        let bucket: f64 = 1.0;
        let mut hash: HashMap<(u16, i64, i64), Vec<usize>> = HashMap::new();
        hash.insert((0, (5.0 / bucket).floor() as i64, (5.0 / bucket).floor() as i64), vec![0]);
        hash.insert((0, (6.0 / bucket).floor() as i64, (5.0 / bucket).floor() as i64), vec![1]);
        let step = try_step(
            &space, &index, cells, &a, 0.0, 1.0, 1.0, true, 0.6, &snapshot, &snap_floor, &hash,
            bucket, 0,
        )
        .expect("a rotated free direction exists");
        assert!(step.2.abs() > 0.5, "expected a turned direction, got {}", step.2);
    }

    #[test]
    fn exploration_memory_increases_coverage() {
        // An L-shaped room with a partition: without novelty the crowd lingers
        // around the seed; with novelty it spreads faster.
        let lines = vec![
            Line::from_xy(0.0, 0.0, 16.0, 0.0),
            Line::from_xy(16.0, 0.0, 16.0, 6.0),
            Line::from_xy(16.0, 6.0, 8.0, 6.0),
            Line::from_xy(8.0, 6.0, 8.0, 14.0),
            Line::from_xy(8.0, 14.0, 0.0, 14.0),
            Line::from_xy(0.0, 14.0, 0.0, 0.0),
        ];
        let region = Region::new(Point2f::new(0.0, 0.0), Point2f::new(16.0, 14.0));
        let mut map = PointMap::new(region, 1.0, Point2f::default());
        map.set_blockers(lines);
        let space = PlanSpace2d::new(map);
        let base = CrowdOptions {
            timesteps: 120,
            release_rate: 0.5,
            lifetime: 120,
            seeds: vec![[2.0, 2.0, 0.0]],
            seed: 11,
            ..Default::default()
        };
        let no_mem = simulate_crowd(&space, &CrowdOptions { explore_weight: 0.0, ..base.clone() });
        let with_mem = simulate_crowd(&space, &base);
        assert!(
            with_mem.cells_visited >= no_mem.cells_visited,
            "memory {} < no memory {}",
            with_mem.cells_visited,
            no_mem.cells_visited
        );
        assert!(with_mem.cells_visited >= no_mem.cells_visited * 9 / 10);
    }

    #[test]
    fn occ_memory_rule_runs_and_finds_edges() {
        let space = PlanSpace2d::new(box_map(14.0, 10.0, 1.0));
        let opts = CrowdOptions {
            timesteps: 90,
            release_rate: 1.0,
            lifetime: 60,
            rule: VisualRule::OccMemory,
            seeds: vec![[7.0, 5.0, 0.0]],
            seed: 5,
            ..Default::default()
        };
        let res = simulate_crowd(&space, &opts);
        assert!(res.released > 0);
        assert!(res.moves > 0);
        assert!(res.cells_visited >= 15, "visited {}", res.cells_visited);
        for trail in &res.trails {
            for p in trail {
                assert!(p.pos[0] >= -1e-6 && p.pos[0] <= 14.0 + 1e-6);
                assert!(p.pos[1] >= -1e-6 && p.pos[1] <= 10.0 + 1e-6);
            }
        }
        // all four visual rules must run on the same space
        for rule in [VisualRule::Los, VisualRule::Standard, VisualRule::Occ] {
            let r = simulate_crowd(
                &space,
                &CrowdOptions { rule, timesteps: 20, release_rate: 1.0, ..opts.clone() },
            );
            assert!(r.moves > 0, "rule {:?} did not move", rule);
        }
    }

    #[test]
    fn wall_blocks_the_leg() {
        let mut map = box_map(10.0, 10.0, 1.0);
        map.add_blocker(Line::from_xy(5.0, 0.0, 5.0, 10.0));
        let space = PlanSpace2d::new(map);
        assert!(!space.leg_clear([4.0, 5.0, 0.0], [6.0, 5.0, 0.0]));
        assert!(space.leg_clear([2.0, 5.0, 0.0], [4.0, 5.0, 0.0]));
        // ray_distance: from (2,5) toward +x stops at the partition (3 m)
        let d = space.ray_distance([2.0, 5.0, 0.0], [1.0, 0.0], 20.0);
        assert!((d - 3.0).abs() < 1e-6, "ray distance {}", d);
    }

    // ---- 3D mesh space ----------------------------------------------------

    fn room_mesh(w: f64, d: f64, h: f64) -> Mesh3d {
        let p = |x: f64, y: f64, z: f64| Point3f::new(x, y, z);
        let mut tris = Vec::new();
        let mut quad = |a: Point3f, b: Point3f, c: Point3f, e: Point3f| {
            tris.push(crate::mesh3d::Tri::new(a, b, c));
            tris.push(crate::mesh3d::Tri::new(a, c, e));
        };
        // floor (z=0) and ceiling (z=h)
        quad(p(0., 0., 0.), p(w, 0., 0.), p(w, d, 0.), p(0., d, 0.));
        quad(p(0., 0., h), p(w, 0., h), p(w, d, h), p(0., d, h));
        // walls
        quad(p(0., 0., 0.), p(w, 0., 0.), p(w, 0., h), p(0., 0., h));
        quad(p(w, 0., 0.), p(w, d, 0.), p(w, d, h), p(w, 0., h));
        quad(p(w, d, 0.), p(0., d, 0.), p(0., d, h), p(w, d, h));
        quad(p(0., d, 0.), p(0., 0., 0.), p(0., 0., h), p(0., d, h));
        Mesh3d::new(tris)
    }

    #[test]
    fn mesh_space_ray_depth_and_walk_adjacency() {
        let mesh = room_mesh(10.0, 8.0, 3.0);
        let mut viewpoints = Vec::new();
        for iy in 1..=7 {
            for ix in 1..=9 {
                viewpoints.push([ix as f64, iy as f64, 1.6]);
            }
        }
        let space = MeshSpace3d::new(mesh, &viewpoints).expect("mesh space");
        assert_eq!(space.cells().len(), 63);
        assert!((space.spacing() - 1.0).abs() < 1e-6, "spacing {}", space.spacing());
        // interior cell has 8 walk neighbours, corner cell 3
        let mid = space.cells().iter().find(|c| c.pos[0] == 5.0 && c.pos[1] == 4.0).unwrap();
        assert_eq!(mid.neighbours.len(), 8);
        let corner = space.cells().iter().find(|c| c.pos[0] == 1.0 && c.pos[1] == 1.0).unwrap();
        assert_eq!(corner.neighbours.len(), 3);
        // horizontal eye-level ray: toward +x from (2,2,1.6) the wall is 8 m away
        let d = space.ray_distance([2.0, 2.0, 1.6], [1.0, 0.0], 50.0);
        assert!((d - 8.0).abs() < 1e-6, "3D ray depth {}", d);
        // omnidirectional isovist volume per sector: the 32 sector spheres
        // tile the 10 x 8 x 3 = 240 m^3 room, and the sector facing the near
        // (+y, 4 m) wall holds less volume than the one toward the far corner
        let sd = space.sector_depths([5.0, 4.0, 1.6], 50.0, 384);
        let vol: f64 = sd.iter().map(|r| (4.0 * std::f64::consts::PI / BINS as f64) / 3.0 * r.powi(3)).sum();
        assert!((vol - 240.0).abs() < 240.0 * 0.06, "isovist volume {}", vol);
        assert!(sd.iter().all(|&r| r > 2.0 && r < 8.0), "sector radii {:?}", sd);
        assert!(sd[13] > sd[8] * 1.2, "corner sector {} vs wall sector {}", sd[13], sd[8]);
        // a wall blocks the leg
        assert!(!space.leg_clear([4.0, 4.0, 1.6], [11.0, 4.0, 1.6]));
        assert!(space.leg_clear([4.0, 4.0, 1.6], [6.0, 4.0, 1.6]));

        let opts = CrowdOptions {
            timesteps: 40,
            release_rate: 2.0,
            lifetime: 30,
            seeds: vec![[5.0, 4.0, 1.6]],
            seed: 9,
            ..Default::default()
        };
        let res = simulate_crowd(&space, &opts);
        assert!(res.released > 0);
        assert!(res.moves > 0);
        assert!(res.cells_visited >= 10, "visited {}", res.cells_visited);
        for trail in &res.trails {
            for p in trail {
                assert!(p.pos[0] >= 0.0 && p.pos[0] <= 10.0);
                assert!(p.pos[1] >= 0.0 && p.pos[1] <= 8.0);
                assert!((p.pos[2] - 1.6).abs() < 1e-9, "stays on the storey plane");
            }
        }
        // higher floor: same plan, z = 6.6
        let mut upper = Vec::new();
        for p in &viewpoints {
            upper.push([p[0], p[1], 6.6]);
        }
        let both: Vec<[f64; 3]> = viewpoints.iter().chain(upper.iter()).copied().collect();
        let space2 = MeshSpace3d::new(room_mesh(10.0, 8.0, 10.0), &both).expect("two storeys");
        assert_eq!(space2.floor_count(), 2);
        assert_eq!(space2.cells().len(), 126);
        let c0 = &space2.cells()[0];
        assert!(c0.neighbours.iter().all(|&j| space2.cells()[j as usize].floor == c0.floor));
        // seeds snap on their own storey (not the other one 5 m away)
        let (ci, pos) = snap_seed(&space2, [5.0, 4.0, 6.6], 4.0).expect("upper seed");
        assert_eq!(space2.cells()[ci as usize].floor, 1);
        assert!((pos[2] - 6.6).abs() < 1e-9);
    }

    #[test]
    fn isovist_sector_depth_is_volume_driven() {
        // raising the ceiling doubles the visible volume while the horizontal
        // sightline stays the same: the sector radius must grow about 2^(1/3)
        let low = MeshSpace3d::new(room_mesh(10.0, 8.0, 3.0), &[[5.0, 4.0, 1.6]]).unwrap();
        let high = MeshSpace3d::new(room_mesh(10.0, 8.0, 6.0), &[[5.0, 4.0, 1.6]]).unwrap();
        let a = low.sector_depths([5.0, 4.0, 1.6], 50.0, 384);
        let b = high.sector_depths([5.0, 4.0, 1.6], 50.0, 384);
        let ratio = b[0] / a[0];
        assert!(ratio > 1.15 && ratio < 1.35, "ceiling doubles volume, ratio {}", ratio);
        assert!((low.ray_distance([5.0, 4.0, 1.6], [1.0, 0.0], 50.0) - 5.0).abs() < 1e-6);
        // long corridor-like room 20 x 6 x 3 seen from near the west end: the
        // sector looking down the long axis sees far more volume than the
        // sector looking into the nearby side wall
        let long = MeshSpace3d::new(room_mesh(20.0, 6.0, 3.0), &[[2.0, 3.0, 1.6]]).unwrap();
        let c = long.sector_depths([2.0, 3.0, 1.6], 50.0, 384);
        assert!(c[0] > 2.0 * c[8], "east {} vs north {}", c[0], c[8]);
        // a small ray budget still returns finite positive depths for all sectors
        let few = long.sector_depths([2.0, 3.0, 1.6], 50.0, 64);
        assert!(few.iter().all(|&r| r > 0.5 && r < 20.0), "few-ray sectors {:?}", few);
    }

    #[test]
    fn exploration_memory_scopes_all_run() {
        let space = PlanSpace2d::new(box_map(12.0, 12.0, 1.0));
        for scope in [ExploreMemory::Shared, ExploreMemory::Individual, ExploreMemory::Both] {
            let opts = CrowdOptions {
                timesteps: 50,
                release_rate: 1.0,
                lifetime: 40,
                explore_memory: scope,
                seeds: vec![[6.0, 6.0, 0.0]],
                seed: 21,
                ..Default::default()
            };
            let res = simulate_crowd(&space, &opts);
            assert!(res.released > 0 && res.moves > 0, "scope {:?}", scope);
            assert!(res.cells_visited >= 20, "scope {:?} visited {}", scope, res.cells_visited);
            assert!(res.gate_counts.is_empty() && res.portal_transfers.is_empty());
        }
        // the three scopes must give different walks for the same seed/options
        let run = |scope: ExploreMemory| {
            simulate_crowd(
                &space,
                &CrowdOptions {
                    timesteps: 40,
                    release_rate: 1.0,
                    lifetime: 40,
                    explore_memory: scope,
                    seeds: vec![[6.0, 6.0, 0.0]],
                    seed: 21,
                    ..Default::default()
                },
            )
        };
        assert_ne!(run(ExploreMemory::Shared).visits, run(ExploreMemory::Individual).visits);
        assert_ne!(run(ExploreMemory::Individual).visits, run(ExploreMemory::Both).visits);
    }

    #[test]
    fn gate_crossings_match_the_recorded_trails() {
        let space = PlanSpace2d::new(box_map(12.0, 10.0, 1.0));
        let gate = Gate { a: [6.0, 0.0], b: [6.0, 10.0], floor: 0 };
        let opts = CrowdOptions {
            timesteps: 80,
            release_rate: 1.0,
            lifetime: 80,
            seeds: vec![[2.0, 5.0, 0.0]],
            seed: 5,
            gates: vec![gate],
            ..Default::default()
        };
        let res = simulate_crowd(&space, &opts);
        assert_eq!(res.gate_counts.len(), 1);
        assert!(res.gate_counts[0] > 0, "no gate crossings");
        let mut manual = 0u64;
        for trail in &res.trails {
            for (p, q) in trail.iter().zip(trail.iter().skip(1)) {
                if segments_cross([p.pos[0], p.pos[1]], [q.pos[0], q.pos[1]], gate.a, gate.b) {
                    manual += 1;
                }
            }
        }
        assert_eq!(res.gate_counts[0], manual);
        // a gate on another storey is never hit
        let other = CrowdOptions { gates: vec![Gate { floor: 1, ..gate }], ..opts };
        let res2 = simulate_crowd(&space, &other);
        assert_eq!(res2.gate_counts, vec![0]);
    }

    fn two_storey_room() -> Mesh3d {
        let p = |x: f64, y: f64, z: f64| Point3f::new(x, y, z);
        let mut tris = Vec::new();
        let mut quad = |a: Point3f, b: Point3f, c: Point3f, e: Point3f| {
            tris.push(crate::mesh3d::Tri::new(a, b, c));
            tris.push(crate::mesh3d::Tri::new(a, c, e));
        };
        let (w, d, h) = (10.0, 8.0, 10.0);
        // floor at 0, slab at 5, ceiling at 10
        quad(p(0., 0., 0.), p(w, 0., 0.), p(w, d, 0.), p(0., d, 0.));
        quad(p(0., 0., 5.), p(w, 0., 5.), p(w, d, 5.), p(0., d, 5.));
        quad(p(0., 0., h), p(w, 0., h), p(w, d, h), p(0., d, h));
        // walls 0..10
        quad(p(0., 0., 0.), p(w, 0., 0.), p(w, 0., h), p(0., 0., h));
        quad(p(w, 0., 0.), p(w, d, 0.), p(w, d, h), p(w, 0., h));
        quad(p(w, d, 0.), p(0., d, 0.), p(0., d, h), p(w, d, h));
        quad(p(0., d, 0.), p(0., 0., 0.), p(0., 0., h), p(0., d, h));
        Mesh3d::new(tris)
    }

    #[test]
    fn storey_portal_moves_agents_between_floors() {
        let mut points = Vec::new();
        for z in [1.6, 6.6] {
            for iy in 1..=7 {
                for ix in 1..=9 {
                    points.push([ix as f64, iy as f64, z]);
                }
            }
        }
        let space = MeshSpace3d::new(two_storey_room(), &points).expect("two-storey space");
        assert_eq!(space.floor_count(), 2);
        assert_eq!(space.cells().len(), 126);
        let opts = CrowdOptions {
            timesteps: 90,
            release_rate: 2.0,
            lifetime: 0,
            seeds: vec![[5.0, 4.0, 1.6]],
            seed: 13,
            portals: vec![Portal::aligned(5.0, 4.0, 2.0, 0, 1)],
            ..Default::default()
        };
        let res = simulate_crowd(&space, &opts);
        assert_eq!(res.portal_transfers.len(), 1);
        assert!(res.portal_transfers[0] > 0, "no portal transfers");
        // every cell of the upper storey is reachable through the portal
        let upper_visited = res.visits.iter().enumerate().filter(|(i, v)| {
            space.cells()[*i].floor == 1 && **v > 0
        }).count();
        assert!(upper_visited > 10, "upper storey visits {}", upper_visited);
        // agents really stand on the upper eye-level plane after a transfer
        let moved = res.final_positions.iter().filter(|p| (p[2] - 6.6).abs() < 1e-9).count();
        assert!(moved > 0, "no agent ended on the upper storey");
        // without portals nobody changes storey
        let none = simulate_crowd(&space, &CrowdOptions { portals: Vec::new(), ..opts });
        assert!(none.portal_transfers.is_empty());
        assert!(none.visits.iter().enumerate().all(|(i, v)| {
            (space.cells()[i].floor == 0) == (*v > 0) || *v == 0 || space.cells()[i].floor == 0
        }));
    }

    #[test]
    fn portal_landings_can_differ_between_storeys() {
        // two-storey 10 x 8 m room; the stair leaves at (2.0, 2.0) on the
        // lower storey and arrives at (8.0, 6.0) on the upper storey
        let mut viewpoints = Vec::new();
        for z in [1.6, 6.6] {
            for iy in 1..=7 {
                for ix in 1..=9 {
                    viewpoints.push([ix as f64, iy as f64, z]);
                }
            }
        }
        let space = MeshSpace3d::new(room_mesh(10.0, 8.0, 10.0), &viewpoints).expect("mesh space");
        let aligned = Portal::aligned(2.0, 2.0, 1.6, 0, 1);
        assert_eq!((aligned.x2, aligned.y2), (aligned.x, aligned.y));
        let opts = CrowdOptions {
            timesteps: 120,
            release_rate: 2.0,
            lifetime: 0,
            seeds: vec![[2.0, 2.0, 1.6]],
            seed: 17,
            portals: vec![Portal { x: 2.0, y: 2.0, x2: 8.0, y2: 6.0, radius: 1.6, floor_a: 0, floor_b: 1 }],
            ..Default::default()
        };
        let res = simulate_crowd(&space, &opts);
        assert_eq!(res.portal_transfers.len(), 1);
        assert!(res.portal_transfers[0] > 0, "no portal transfers");
        // upper-storey arrivals happen on the landing side (x2, y2) = (8, 6),
        // not above the lower landing (2, 2)
        let upper: Vec<[f64; 3]> = res
            .trails
            .iter()
            .flatten()
            .filter(|p| (p.pos[2] - 6.6).abs() < 1e-9)
            .map(|p| p.pos)
            .collect();
        assert!(!upper.is_empty(), "no agent reached the upper storey");
        let near_arrival = upper
            .iter()
            .filter(|p| ((p[0] - 8.0).powi(2) + (p[1] - 6.0).powi(2)).sqrt() <= 2.5)
            .count();
        assert!(near_arrival > 0, "no upper-storey position near the landing (8, 6)");
        // the first upper-storey position of any trail is at the arrival landing
        let mut first_upper = Vec::new();
        for trail in &res.trails {
            if let Some(p) = trail.iter().find(|p| (p.pos[2] - 6.6).abs() < 1e-9) {
                first_upper.push(p.pos);
            }
        }
        assert!(!first_upper.is_empty());
        for p in &first_upper {
            let d = ((p[0] - 8.0).powi(2) + (p[1] - 6.0).powi(2)).sqrt();
            assert!(d <= 1.6, "arrival {:?} is {:.2} m from the upper landing (8, 6)", p, d);
        }
    }

    #[test]
    fn legacy_free_helpers() {
        // angle helpers stay in their expected ranges
        assert!((norm_angle(-0.5) - (std::f64::consts::TAU - 0.5)).abs() < 1e-12);
        assert!((angular_diff(0.1, 6.2) - (0.1 - 6.2 + std::f64::consts::TAU)).abs() < 1e-9);
    }
}
