//! Point maps: the raster grid used for visibility graph analysis (VGA).
//!
//! Ported from salalib PointMap / Point / Node.  The C++ implementation stores,
//! for every filled pixel, a set of 32 visibility bins; each bin holds pixel
//! vectors describing the visible run in that direction.  This port keeps the
//! same public behaviour (a visibility graph over grid points) but stores the
//! visible neighbours directly, which is what every VGA module consumes.

use std::collections::HashMap;

use crate::attr::AttributeTable;
use crate::geom::{Line, Point2f, Region};

/// One grid cell.
#[derive(Clone, Debug, Default)]
pub struct Point {
    pub filled: bool,
    pub blocked: bool,
    pub selected: bool,
    /// Visible neighbours: packed index -> metric distance.
    pub neighbours: Vec<(usize, f64)>,
    /// Cached isovist (filled by the isovist module on demand).
    pub iso_area: f64,
}

/// The point map: a regular grid of points over the drawing region.
#[derive(Clone, Debug)]
pub struct PointMap {
    pub name: String,
    pub region: Region,
    pub spacing: f64,
    pub offset: Point2f,
    /// world position of grid cell (0, 0)
    pub bottom_left: Point2f,
    /// drawing bounds expanded by half a cell (which cells get filled)
    pub bounds: Region,
    pub cols: usize,
    pub rows: usize,
    pub points: Vec<Point>,
    pub attributes: AttributeTable,
    /// Drawing lines that block visibility.
    pub blockers: Vec<Line>,
    /// Selected root pixels (for step depth and single-point analyses).
    pub selection: Vec<usize>,
    /// Spatial hash of blockers for fast visibility queries.
    grid: HashMap<(i32, i32), Vec<usize>>,
    grid_cell: f64,
}

impl PointMap {
    /// A copy without the visibility graph, for undo snapshots: the graph is
    /// only needed while an analysis runs, and it is by far the largest part
    /// of a point map.
    pub fn history_copy(&self) -> PointMap {
        let mut copy = self.clone();
        for p in &mut copy.points {
            p.neighbours = Vec::new();
        }
        copy
    }

    pub fn new(region: Region, spacing: f64, offset: Point2f) -> Self {
        // mirror PointMap::setGrid: the grid is anchored to the drawing's lower
        // left corner with a half-cell offset
        let s = spacing;
        let mut xoffset = (region.bottom_left.x + offset.x) % s;
        let mut yoffset = (region.bottom_left.y + offset.y) % s;
        if xoffset < s / 2.0 {
            xoffset += s;
        }
        if xoffset > s / 2.0 {
            xoffset -= s;
        }
        if yoffset < s / 2.0 {
            yoffset += s;
        }
        if yoffset > s / 2.0 {
            yoffset -= s;
        }
        let cols = ((xoffset + region.width()) / s + 0.5).floor() as usize + 1;
        let rows = ((yoffset + region.height()) / s + 0.5).floor() as usize + 1;
        let bottom_left = Point2f::new(region.bottom_left.x - xoffset, region.bottom_left.y - yoffset);
        let bounds = Region::new(
            Point2f::new(bottom_left.x - s / 2.0, bottom_left.y - s / 2.0),
            Point2f::new(
                bottom_left.x + cols as f64 * s - s / 2.0,
                bottom_left.y + rows as f64 * s - s / 2.0,
            ),
        );
        PointMap {
            name: String::from("PointMap"),
            region,
            spacing,
            offset,
            bottom_left,
            bounds,
            cols,
            rows,
            points: vec![Point::default(); cols * rows],
            attributes: AttributeTable::new(),
            blockers: Vec::new(),
            selection: Vec::new(),
            grid: HashMap::new(),
            grid_cell: spacing * 8.0,
        }
    }

    pub fn index(&self, col: usize, row: usize) -> usize {
        row * self.cols + col
    }

    pub fn col_row(&self, index: usize) -> (usize, usize) {
        (index % self.cols, index / self.cols)
    }

    /// World position of a grid cell centre.
    pub fn point_location(&self, col: usize, row: usize) -> Point2f {
        Point2f::new(
            self.bottom_left.x + col as f64 * self.spacing,
            self.bottom_left.y + row as f64 * self.spacing,
        )
    }

    /// Nearest grid cell to a world point.
    pub fn nearest_cell(&self, p: Point2f) -> Option<(usize, usize)> {
        let fx = (p.x - self.bottom_left.x) / self.spacing;
        let fy = (p.y - self.bottom_left.y) / self.spacing;
        if fx < 0.0 || fy < 0.0 {
            return None;
        }
        let col = fx.round() as usize;
        let row = fy.round() as usize;
        if col < self.cols && row < self.rows {
            Some((col, row))
        } else {
            None
        }
    }

    /// Set the drawing lines used as visibility blockers and rebuild the hash.
    pub fn set_blockers(&mut self, lines: Vec<Line>) {
        self.blockers = lines;
        self.rebuild_grid();
    }

    fn rebuild_grid(&mut self) {
        self.grid.clear();
        if self.grid_cell <= 0.0 {
            self.grid_cell = self.spacing * 8.0;
        }
        for (i, l) in self.blockers.iter().enumerate() {
            let r = l.region();
            let x0 = (r.bottom_left.x / self.grid_cell).floor() as i32;
            let x1 = (r.top_right.x / self.grid_cell).floor() as i32;
            let y0 = (r.bottom_left.y / self.grid_cell).floor() as i32;
            let y1 = (r.top_right.y / self.grid_cell).floor() as i32;
            for gx in x0..=x1 {
                for gy in y0..=y1 {
                    self.grid.entry((gx, gy)).or_default().push(i);
                }
            }
        }
    }

    /// Fill the grid with every unblocked cell inside the drawing bounds.
    pub fn make_points(&mut self) {
        for row in 0..self.rows {
            for col in 0..self.cols {
                let p = self.point_location(col, row);
                if !self.bounds.contains(p) {
                    continue;
                }
                let idx = self.index(col, row);
                let blocked = self.blockers.iter().any(|l| {
                    l.region().contains(p) && crate::geom::dist_point_line(p, l) < 1e-9
                });
                self.points[idx].filled = !blocked;
                self.points[idx].blocked = blocked;
            }
        }
    }

    /// Rasterise the drawing lines onto the grid.
    ///
    /// Uses an exact supercover walk (Amanatides-Woo): every cell the wall
    /// crosses is blocked, and a wall passing exactly through a cell corner
    /// blocks the two side cells as well. The result is a 4-connected barrier,
    /// so an 8-connected flood fill cannot leak inside closed buildings.
    pub fn mark_blocked_lines(&mut self) {
        for p in self.points.iter_mut() {
            p.blocked = false;
            p.filled = false;
        }
        let cell = self.spacing.max(1e-9);
        let blockers = self.blockers.clone();
        for line in &blockers {
            let x0 = (line.a.x - self.bottom_left.x) / cell;
            let y0 = (line.a.y - self.bottom_left.y) / cell;
            let x1 = (line.b.x - self.bottom_left.x) / cell;
            let y1 = (line.b.y - self.bottom_left.y) / cell;
            let dx = x1 - x0;
            let dy = y1 - y0;
            let mut cx = x0.floor() as i64;
            let mut cy = y0.floor() as i64;
            let ex = x1.floor() as i64;
            let ey = y1.floor() as i64;
            let step_x: i64 = if dx > 0.0 { 1 } else if dx < 0.0 { -1 } else { 0 };
            let step_y: i64 = if dy > 0.0 { 1 } else if dy < 0.0 { -1 } else { 0 };
            let tdx = if dx != 0.0 { (1.0 / dx).abs() } else { f64::INFINITY };
            let tdy = if dy != 0.0 { (1.0 / dy).abs() } else { f64::INFINITY };
            let mut tx = if dx != 0.0 {
                let next = if step_x > 0 { (cx as f64 + 1.0 - x0) / dx } else { (cx as f64 - x0) / dx };
                next.abs()
            } else {
                f64::INFINITY
            };
            let mut ty = if dy != 0.0 {
                let next = if step_y > 0 { (cy as f64 + 1.0 - y0) / dy } else { (cy as f64 - y0) / dy };
                next.abs()
            } else {
                f64::INFINITY
            };
            self.block_cell(cx, cy);
            let guard = (ex - cx).abs() + (ey - cy).abs() + 4;
            let mut steps = 0i64;
            loop {
                if cx == ex && cy == ey {
                    break;
                }
                if (tx - ty).abs() < 1e-12 && step_x != 0 && step_y != 0 {
                    // exact corner: thicken the barrier so diagonals cannot leak
                    self.block_cell(cx + step_x, cy);
                    self.block_cell(cx, cy + step_y);
                    cx += step_x;
                    cy += step_y;
                    tx += tdx;
                    ty += tdy;
                } else if tx < ty {
                    cx += step_x;
                    tx += tdx;
                } else {
                    cy += step_y;
                    ty += tdy;
                }
                self.block_cell(cx, cy);
                steps += 1;
                if steps > guard {
                    break;
                }
            }
        }
    }

    fn block_cell(&mut self, cx: i64, cy: i64) {
        if cx >= 0 && cy >= 0 && (cx as usize) < self.cols && (cy as usize) < self.rows {
            let idx = self.index(cx as usize, cy as usize);
            self.points[idx].blocked = true;
        }
    }

    /// Fill the largest connected free region (the street/plaza network).
    ///
    /// Buildings are enclosed by rasterised walls, so their interiors form
    /// separate, smaller components and are left empty.
    pub fn make_points_largest(&mut self) -> usize {
        self.mark_blocked_lines();
        let total = self.points.len();
        let mut label = vec![0u32; total];
        let mut best: Vec<usize> = Vec::new();
        let mut next_label = 0u32;
        for start in 0..total {
            if self.points[start].blocked || label[start] != 0 {
                continue;
            }
            next_label += 1;
            let mut stack = vec![start];
            label[start] = next_label;
            let mut comp = Vec::new();
            while let Some(idx) = stack.pop() {
                comp.push(idx);
                let (c, r) = self.col_row(idx);
                for dc in -1i32..=1 {
                    for dr in -1i32..=1 {
                        if dc == 0 && dr == 0 {
                            continue;
                        }
                        let nc = c as i32 + dc;
                        let nr = r as i32 + dr;
                        if nc < 0 || nr < 0 || nc >= self.cols as i32 || nr >= self.rows as i32 {
                            continue;
                        }
                        let nidx = self.index(nc as usize, nr as usize);
                        if self.points[nidx].blocked || label[nidx] != 0 {
                            continue;
                        }
                        label[nidx] = next_label;
                        stack.push(nidx);
                    }
                }
            }
            if comp.len() > best.len() {
                best = comp;
            }
        }
        let count = best.len();
        for idx in best {
            self.points[idx].filled = true;
        }
        count
    }

    /// Port of PointMap::makePoints: flood fill the connected free space from
    /// a seed point (8-connected), honouring the drawing lines as walls.
    pub fn make_points_from_seed(&mut self, seed: Point2f) -> bool {
        self.mark_blocked_lines();
        let (c0, r0) = match self.nearest_cell(seed) {
            Some(c) => c,
            None => return false,
        };
        let idx0 = self.index(c0, r0);
        if self.points[idx0].blocked || !self.bounds.contains(self.point_location(c0, r0)) {
            return false;
        }
        let mut stack = vec![(c0, r0)];
        self.points[idx0].filled = true;
        while let Some((c, r)) = stack.pop() {
            for dc in -1i32..=1 {
                for dr in -1i32..=1 {
                    if dc == 0 && dr == 0 {
                        continue;
                    }
                    let nc = c as i32 + dc;
                    let nr = r as i32 + dr;
                    if nc < 0 || nr < 0 || nc >= self.cols as i32 || nr >= self.rows as i32 {
                        continue;
                    }
                    let idx = self.index(nc as usize, nr as usize);
                    if self.points[idx].filled || self.points[idx].blocked {
                        continue;
                    }
                    let p = self.point_location(nc as usize, nr as usize);
                    if !self.bounds.contains(p) {
                        continue;
                    }
                    self.points[idx].filled = true;
                    stack.push((nc as usize, nr as usize));
                }
            }
        }
        true
    }

    /// Fill a rectangular area of the grid.
    pub fn fill_region(&mut self, r: Region) {
        for row in 0..self.rows {
            for col in 0..self.cols {
                let p = self.point_location(col, row);
                if r.contains(p) {
                    let idx = self.index(col, row);
                    self.points[idx].filled = true;
                }
            }
        }
    }

    pub fn filled_count(&self) -> usize {
        self.points.iter().filter(|p| p.filled).count()
    }

    /// World positions of the filled points, in packed index order.
    pub fn filled_indices(&self) -> Vec<usize> {
        (0..self.points.len()).filter(|i| self.points[*i].filled).collect()
    }

    /// Add a drawing line (also a blocker) to the map.
    pub fn add_blocker(&mut self, line: Line) {
        self.blockers.push(line);
        self.rebuild_grid();
    }

    /// True when the straight segment between two points is not blocked.
    ///
    /// The blocker grid is traversed with the Amanatides-Woo voxel walk, so only
    /// the cells the sight line actually crosses are tested (pixel-precise and
    /// independent of the segment's bounding box).
    pub fn visible(&self, a: Point2f, b: Point2f) -> bool {
        if self.blockers.is_empty() {
            return true;
        }
        let cell = self.grid_cell.max(1e-9);
        let dx = b.x - a.x;
        let dy = b.y - a.y;
        if dx == 0.0 && dy == 0.0 {
            return true;
        }
        let mut cx = (a.x / cell).floor() as i64;
        let mut cy = (a.y / cell).floor() as i64;
        let ex = (b.x / cell).floor() as i64;
        let ey = (b.y / cell).floor() as i64;

        let step_x: i64 = if dx > 0.0 { 1 } else if dx < 0.0 { -1 } else { 0 };
        let step_y: i64 = if dy > 0.0 { 1 } else if dy < 0.0 { -1 } else { 0 };

        let t_delta_x = if dx != 0.0 { (cell / dx).abs() } else { f64::INFINITY };
        let t_delta_y = if dy != 0.0 { (cell / dy).abs() } else { f64::INFINITY };
        let mut t_max_x = if dx != 0.0 {
            let boundary = if step_x > 0 { (cx as f64 + 1.0) * cell } else { cx as f64 * cell };
            ((boundary - a.x) / dx).abs()
        } else {
            f64::INFINITY
        };
        let mut t_max_y = if dy != 0.0 {
            let boundary = if step_y > 0 { (cy as f64 + 1.0) * cell } else { cy as f64 * cell };
            ((boundary - a.y) / dy).abs()
        } else {
            f64::INFINITY
        };

        let guard = (ex - cx).abs() + (ey - cy).abs() + 8;
        let mut steps = 0i64;
        loop {
            if let Some(list) = self.grid.get(&(cx as i32, cy as i32)) {
                for &li in list {
                    let l = self.blockers[li];
                    if !l.region().intersects(&Line::new(a, b).region(), 0.0) {
                        continue;
                    }
                    if crate::geom::intersect_line(&l, &Line::new(a, b), 0.0) {
                        let p = crate::geom::intersection_point(&l, &Line::new(a, b), crate::geom::TOLERANCE_A);
                        if p.dist(&a) > 1e-9 && p.dist(&b) > 1e-9 {
                            return false;
                        }
                    }
                }
            }
            if cx == ex && cy == ey {
                break;
            }
            if t_max_x < t_max_y {
                cx += step_x;
                t_max_x += t_delta_x;
            } else {
                cy += step_y;
                t_max_y += t_delta_y;
            }
            steps += 1;
            if steps > guard {
                break;
            }
        }
        true
    }

    /// Visible distance from `a` along `dir` until the first blocker line,
    /// capped at `max_dist`.
    ///
    /// The blocker grid is walked with the same Amanatides–Woo voxel traversal
    /// as [`Self::visible`]; only lines registered in the traversed cells are
    /// intersected. Returns `max_dist` when nothing blocks the ray.
    pub fn ray_distance(&self, a: Point2f, dir: Point2f, max_dist: f64) -> f64 {
        if self.blockers.is_empty() || max_dist <= 0.0 {
            return max_dist.max(0.0);
        }
        let len = (dir.x * dir.x + dir.y * dir.y).sqrt();
        if len < 1e-12 {
            return max_dist;
        }
        let dx = dir.x / len;
        let dy = dir.y / len;
        let b = Point2f::new(a.x + dx * max_dist, a.y + dy * max_dist);
        let ray_region = Region::spanning(a, b);
        let cell = self.grid_cell.max(1e-9);
        let mut cx = (a.x / cell).floor() as i64;
        let mut cy = (a.y / cell).floor() as i64;
        let ex = (b.x / cell).floor() as i64;
        let ey = (b.y / cell).floor() as i64;
        let step_x: i64 = if dx > 0.0 { 1 } else if dx < 0.0 { -1 } else { 0 };
        let step_y: i64 = if dy > 0.0 { 1 } else if dy < 0.0 { -1 } else { 0 };
        let t_delta_x = if dx != 0.0 { (cell / dx).abs() } else { f64::INFINITY };
        let t_delta_y = if dy != 0.0 { (cell / dy).abs() } else { f64::INFINITY };
        let mut t_max_x = if dx != 0.0 {
            let boundary = if step_x > 0 { (cx as f64 + 1.0) * cell } else { cx as f64 * cell };
            ((boundary - a.x) / dx).abs()
        } else {
            f64::INFINITY
        };
        let mut t_max_y = if dy != 0.0 {
            let boundary = if step_y > 0 { (cy as f64 + 1.0) * cell } else { cy as f64 * cell };
            ((boundary - a.y) / dy).abs()
        } else {
            f64::INFINITY
        };
        let guard = (ex - cx).abs() + (ey - cy).abs() + 8;
        let mut steps = 0i64;
        let mut best = max_dist;
        loop {
            if let Some(list) = self.grid.get(&(cx as i32, cy as i32)) {
                for &li in list {
                    let l = self.blockers[li];
                    if !l.region().intersects(&ray_region, 0.0) {
                        continue;
                    }
                    let elx = l.b.x - l.a.x;
                    let ely = l.b.y - l.a.y;
                    let denom = dx * ely - dy * elx;
                    if denom.abs() < 1e-12 {
                        continue;
                    }
                    let px = l.a.x - a.x;
                    let py = l.a.y - a.y;
                    let t = (px * ely - py * elx) / denom;
                    let u = (px * dy - py * dx) / denom;
                    if t > 1e-7 && t < best && u >= -1e-9 && u <= 1.0 + 1e-9 {
                        best = t;
                    }
                }
            }
            if cx == ex && cy == ey {
                break;
            }
            if t_max_x < t_max_y {
                cx += step_x;
                t_max_x += t_delta_x;
            } else {
                cy += step_y;
                t_max_y += t_delta_y;
            }
            steps += 1;
            if steps > guard {
                break;
            }
        }
        best
    }

    /// Build the visibility graph: every filled point is connected to the filled
    /// points it can see.  Runs the pairwise visibility test in parallel chunks
    /// (std threads only) so pixel-level grids stay usable.
    pub fn build_visibility_graph(&mut self) {
        self.build_visibility_graph_with(|_, _| {});
    }

    /// Same as [`Self::build_visibility_graph`], but calls `progress` with the
    /// number of root points finished so far, which is what a progress bar
    /// needs. The callbacks come from worker threads, so `progress` must cope
    /// with that (a mutex around a channel sender is enough).
    pub fn build_visibility_graph_with<F>(&mut self, progress: F)
    where
        F: Fn(usize, usize) + Sync,
    {
        let indices = self.filled_indices();
        let n = indices.len();
        if n == 0 {
            return;
        }
        let locations: Vec<Point2f> = indices
            .iter()
            .map(|i| {
                let (c, r) = self.col_row(*i);
                self.point_location(c, r)
            })
            .collect();

        let threads = std::thread::available_parallelism().map(|p| p.get()).unwrap_or(4).clamp(1, 16).min(n.max(1));
        let mut edges: Vec<(usize, usize, f64)> = Vec::new();
        {
            let visible = |a: Point2f, b: Point2f| self.visible(a, b);
            let cells = &locations;
            let done = std::sync::atomic::AtomicUsize::new(0);
            let done_ref = &done;
            let progress = &progress;
            let mut parts: Vec<Vec<(usize, usize, f64)>> = (0..threads).map(|_| Vec::new()).collect();
            std::thread::scope(|scope| {
                let mut handles = Vec::new();
                for (t, part) in parts.iter_mut().enumerate() {
                    let vis = &visible;
                    let locs = cells;
                    handles.push(scope.spawn(move || {
                        let mut local = Vec::new();
                        let mut i = t;
                        while i < n {
                            for j in (i + 1)..n {
                                let d = locs[i].dist(&locs[j]);
                                if d > 1e-12 && vis(locs[i], locs[j]) {
                                    local.push((i, j, d));
                                }
                            }
                            i += threads;
                            let finished =
                                done_ref.fetch_add(1, std::sync::atomic::Ordering::Relaxed) + 1;
                            if finished % 32 == 0 || finished == n {
                                progress(finished, n);
                            }
                        }
                        local
                    }));
                    let _ = part;
                }
                for (t, h) in handles.into_iter().enumerate() {
                    if let Ok(local) = h.join() {
                        parts[t] = local;
                    }
                }
            });
            for part in parts {
                edges.extend(part);
            }
        }

        let mut adjacency: Vec<Vec<(usize, f64)>> = vec![Vec::new(); n];
        for (i, j, d) in edges {
            adjacency[i].push((j, d));
            adjacency[j].push((i, d));
        }
        for (k, &idx) in indices.iter().enumerate() {
            adjacency[k].sort_by(|a, b| a.0.cmp(&b.0));
            self.points[idx].neighbours = std::mem::take(&mut adjacency[k]);
        }
    }

    /// Connectivity per point (number of visible neighbours).
    pub fn connectivity(&self, index: usize) -> usize {
        self.points[index].neighbours.len()
    }

    /// Extract the packed visibility graph for analysis modules.
    ///
    /// `Point::neighbours` already stores packed indices (0..n over the filled
    /// points in cell order), which is exactly what `PointGraph` expects, so
    /// the lists are passed through as they are.
    pub fn graph(&self) -> PointGraph {
        let indices = self.filled_indices();
        let neighbours: Vec<Vec<(usize, f64)>> = indices
            .iter()
            .map(|&idx| self.points[idx].neighbours.clone())
            .collect();
        PointGraph { indices, neighbours }
    }
}

/// A visibility graph over the filled points of a point map.
#[derive(Clone, Debug, Default)]
pub struct PointGraph {
    /// Packed index -> point map cell index.
    pub indices: Vec<usize>,
    /// Packed index -> visible neighbours with metric distance.
    pub neighbours: Vec<Vec<(usize, f64)>>,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::Line;

    #[test]
    fn graph_passes_packed_neighbours_through() {
        // 8 x 6 m box with a 1 m grid and an interior wall.
        let lines = vec![
            Line::from_xy(0.0, 0.0, 8.0, 0.0),
            Line::from_xy(8.0, 0.0, 8.0, 6.0),
            Line::from_xy(8.0, 6.0, 0.0, 6.0),
            Line::from_xy(0.0, 6.0, 0.0, 0.0),
            Line::from_xy(4.0, 0.0, 4.0, 4.0),
        ];
        let region = Region::new(Point2f::new(0.0, 0.0), Point2f::new(8.0, 6.0));
        let mut map = PointMap::new(region, 1.0, Point2f::default());
        map.set_blockers(lines);
        let filled = map.make_points_largest();
        assert!(filled >= 20, "filled {}", filled);
        map.build_visibility_graph();
        let graph = map.graph();
        let n = graph.indices.len();
        let mut degrees = vec![0usize; n];
        for (u, list) in graph.neighbours.iter().enumerate() {
            degrees[u] = list.len();
            assert_eq!(degrees[u], map.connectivity(graph.indices[u]));
            for &(v, d) in list {
                assert!(v < n, "neighbour index {} out of range {}", v, n);
                assert_ne!(v, u, "self loop at node {}", u);
                assert!(d > 0.0);
                assert!(
                    graph.neighbours[v].iter().any(|&(w, _)| w == u),
                    "arc {} -> {} is not symmetric",
                    u,
                    v
                );
            }
        }
        // The open box (three points cannot be isolated by one short wall) is
        // one connected component in the visibility graph.
        let mut seen = vec![false; n];
        let mut stack = vec![0usize];
        seen[0] = true;
        let mut reached = 0;
        while let Some(u) = stack.pop() {
            reached += 1;
            for &(v, _) in &graph.neighbours[u] {
                if !seen[v] {
                    seen[v] = true;
                    stack.push(v);
                }
            }
        }
        assert_eq!(reached, n, "visibility graph split into components");
    }

    #[test]
    fn ray_distance_stops_at_the_first_blocker() {
        let lines = vec![
            Line::from_xy(0.0, 0.0, 10.0, 0.0),
            Line::from_xy(10.0, 0.0, 10.0, 10.0),
            Line::from_xy(10.0, 10.0, 0.0, 10.0),
            Line::from_xy(0.0, 10.0, 0.0, 0.0),
            Line::from_xy(6.0, 2.0, 6.0, 8.0),
        ];
        let region = Region::new(Point2f::new(0.0, 0.0), Point2f::new(10.0, 10.0));
        let mut map = PointMap::new(region, 1.0, Point2f::default());
        map.set_blockers(lines);
        // wall at x=6 is 4 m to the east of (2,5); the outer wall is 8 m to the west
        let d = map.ray_distance(Point2f::new(2.5, 5.0), Point2f::new(1.0, 0.0), 50.0);
        assert!((d - 3.5).abs() < 1e-6, "east ray {}", d);
        let d = map.ray_distance(Point2f::new(2.5, 5.0), Point2f::new(-1.0, 0.0), 50.0);
        assert!((d - 2.5).abs() < 1e-6, "west ray {}", d);
        // the partition runs y = 2..8, so a ray from (2.5, 8.5) north hits the outer wall at 1.5
        let d = map.ray_distance(Point2f::new(2.5, 8.5), Point2f::new(0.0, 1.0), 50.0);
        assert!((d - 1.5).abs() < 1e-6, "north ray {}", d);
        // capped at max_dist when the wall is farther away
        let d = map.ray_distance(Point2f::new(2.5, 5.0), Point2f::new(1.0, 0.0), 2.0);
        assert!((d - 2.0).abs() < 1e-6, "capped ray {}", d);
    }
}
