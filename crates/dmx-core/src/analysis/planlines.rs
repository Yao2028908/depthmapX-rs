//! Corridor skeleton extraction: from a 2D wall drawing to a line map that the
//! existing axial and segment analyses can consume.
//!
//! Floor plans (DXF drawings, wall line tables, ...) describe walls, not axial
//! lines. `skeleton_lines` rasterises the largest connected walkable region of
//! the drawing on a [`PointMap`] grid, thins it to a 1-cell centreline
//! (Zhang–Suen), prunes short spurs, traces polylines through the skeleton and
//! simplifies them (Ramer–Douglas–Peucker). The resulting centreline network
//! is the floor's corridor/axial base map: it can be written with
//! `dmx planlines` or fed straight into `dmx axial --skeleton` and
//! `dmx segment --skeleton`.
//!
//! The skeleton is planar (one storey at a time). For the three-storey pilot
//! the same F1 plate is used on B1/F1/F2, so the F1 map represents all three
//! identical retail levels.

use std::collections::HashSet;

use crate::geom::{Line, Point2f, Region};
use crate::pointmap::PointMap;

/// Options for corridor skeleton extraction.
#[derive(Clone, Debug)]
pub struct SkeletonOptions {
    /// Raster grid spacing (drawing units, metres for the pilot).
    pub spacing: f64,
    /// Prune dead-end spurs shorter than this many cells (0 disables pruning).
    pub prune: usize,
    /// Ramer–Douglas–Peucker tolerance in drawing units (0 keeps raw pixels).
    pub simplify: f64,
}

impl Default for SkeletonOptions {
    fn default() -> Self {
        SkeletonOptions { spacing: 1.0, prune: 4, simplify: 0.75 }
    }
}

#[inline]
fn px(img: &[u8], cols: usize, rows: usize, x: isize, y: isize) -> u8 {
    if x < 0 || y < 0 || x >= cols as isize || y >= rows as isize {
        0
    } else {
        img[(y as usize) * cols + x as usize]
    }
}

/// 8-neighbourhood without redundant diagonal shortcuts: a diagonal neighbour
/// is only linked when neither of the two orthogonal stepping stones is on.
fn skeleton_neighbors(img: &[u8], cols: usize, rows: usize, x: usize, y: usize) -> Vec<(usize, usize)> {
    let mut out = Vec::with_capacity(8);
    for dy in -1isize..=1 {
        for dx in -1isize..=1 {
            if dx == 0 && dy == 0 {
                continue;
            }
            let nx = x as isize + dx;
            let ny = y as isize + dy;
            if px(img, cols, rows, nx, ny) == 0 {
                continue;
            }
            if dx != 0 && dy != 0 {
                if px(img, cols, rows, x as isize + dx, y as isize) > 0
                    || px(img, cols, rows, x as isize, y as isize + dy) > 0
                {
                    continue;
                }
            }
            out.push((nx as usize, ny as usize));
        }
    }
    out
}

/// Zhang–Suen thinning of a binary mask (1 = walkable, 0 = outside).
fn thin_zhang_suen(mut img: Vec<u8>, cols: usize, rows: usize) -> Vec<u8> {
    if cols == 0 || rows == 0 {
        return img;
    }
    let mut changed = true;
    let mut guard = 0usize;
    let max_iter = (cols.max(rows) * 4).max(16);
    while changed && guard < max_iter {
        changed = false;
        guard += 1;
        for step in 0..2 {
            let mut del: Vec<usize> = Vec::new();
            for y in 0..rows {
                for x in 0..cols {
                    if img[y * cols + x] == 0 {
                        continue;
                    }
                    let xi = x as isize;
                    let yi = y as isize;
                    // P2=N, P3=NE, P4=E, P5=SE, P6=S, P7=SW, P8=W, P9=NW
                    let p2 = px(&img, cols, rows, xi, yi - 1);
                    let p3 = px(&img, cols, rows, xi + 1, yi - 1);
                    let p4 = px(&img, cols, rows, xi + 1, yi);
                    let p5 = px(&img, cols, rows, xi + 1, yi + 1);
                    let p6 = px(&img, cols, rows, xi, yi + 1);
                    let p7 = px(&img, cols, rows, xi - 1, yi + 1);
                    let p8 = px(&img, cols, rows, xi - 1, yi);
                    let p9 = px(&img, cols, rows, xi - 1, yi - 1);
                    let b = p2 + p3 + p4 + p5 + p6 + p7 + p8 + p9;
                    if !(2..=6).contains(&b) {
                        continue;
                    }
                    let seq = [p2, p3, p4, p5, p6, p7, p8, p9, p2];
                    let mut a = 0u8;
                    for k in 0..8 {
                        if seq[k] == 0 && seq[k + 1] == 1 {
                            a += 1;
                        }
                    }
                    if a != 1 {
                        continue;
                    }
                    let cond = if step == 0 {
                        p2 * p4 * p6 == 0 && p4 * p6 * p8 == 0
                    } else {
                        p2 * p4 * p8 == 0 && p2 * p6 * p8 == 0
                    };
                    if cond {
                        del.push(y * cols + x);
                    }
                }
            }
            if !del.is_empty() {
                changed = true;
                for idx in del {
                    img[idx] = 0;
                }
            }
        }
    }
    img
}

/// Remove dead-end branches shorter than `prune` cells that end at a junction.
fn prune_spurs(mut img: Vec<u8>, cols: usize, rows: usize, prune: usize) -> Vec<u8> {
    if prune == 0 {
        return img;
    }
    let mut guard = 0usize;
    loop {
        guard += 1;
        if guard > 512 {
            break;
        }
        let mut remove: Vec<usize> = Vec::new();
        for y in 0..rows {
            for x in 0..cols {
                if img[y * cols + x] == 0 {
                    continue;
                }
                let nbs = skeleton_neighbors(&img, cols, rows, x, y);
                if nbs.len() != 1 {
                    continue;
                }
                let mut path: Vec<(usize, usize)> = vec![(x, y), nbs[0]];
                let mut prev = (x, y);
                let mut cur = nbs[0];
                let mut short = true;
                loop {
                    let nn = skeleton_neighbors(&img, cols, rows, cur.0, cur.1);
                    if nn.len() != 2 {
                        break;
                    }
                    let next = if nn[0] == prev { nn[1] } else { nn[0] };
                    prev = cur;
                    cur = next;
                    path.push(cur);
                    if path.len() - 1 > prune {
                        short = false;
                        break;
                    }
                }
                let last = *path.last().unwrap();
                let last_deg = skeleton_neighbors(&img, cols, rows, last.0, last.1).len();
                let edges = path.len() - 1;
                if short && edges < prune.max(2) && last_deg >= 3 {
                    for &(px_, py_) in &path[..path.len() - 1] {
                        remove.push(py_ * cols + px_);
                    }
                }
            }
        }
        if remove.is_empty() {
            break;
        }
        remove.sort_unstable();
        remove.dedup();
        for idx in remove {
            img[idx] = 0;
        }
    }
    img
}

fn edge_key(cols: usize, a: (usize, usize), b: (usize, usize)) -> (u32, u32) {
    let ia = (a.1 * cols + a.0) as u32;
    let ib = (b.1 * cols + b.0) as u32;
    if ia < ib {
        (ia, ib)
    } else {
        (ib, ia)
    }
}

/// Trace polylines through the one-cell skeleton. Branches are split at
/// endpoints and junctions; pure cycles are traced separately.
fn trace_polylines(img: &[u8], cols: usize, rows: usize) -> Vec<Vec<(usize, usize)>> {
    let mut out: Vec<Vec<(usize, usize)>> = Vec::new();
    if !img.iter().any(|v| *v > 0) {
        return out;
    }
    let mut deg = vec![0u8; cols * rows];
    for y in 0..rows {
        for x in 0..cols {
            if img[y * cols + x] > 0 {
                deg[y * cols + x] = skeleton_neighbors(img, cols, rows, x, y).len() as u8;
            }
        }
    }
    let mut visited: HashSet<(u32, u32)> = HashSet::new();

    let trace_from = |start: (usize, usize),
                      first: (usize, usize),
                      visited: &mut HashSet<(u32, u32)>|
     -> Vec<(usize, usize)> {
        let mut path = vec![start, first];
        visited.insert(edge_key(cols, start, first));
        let mut prev = start;
        let mut cur = first;
        loop {
            if cur == start {
                break;
            }
            if deg[cur.1 * cols + cur.0] != 2 {
                break;
            }
            let nn = skeleton_neighbors(img, cols, rows, cur.0, cur.1);
            if nn.len() != 2 {
                break;
            }
            let next = if nn[0] == prev { nn[1] } else { nn[0] };
            let key = edge_key(cols, cur, next);
            if visited.contains(&key) {
                break;
            }
            visited.insert(key);
            prev = cur;
            cur = next;
            path.push(cur);
        }
        path
    };

    // 1) branches starting from endpoints / junctions
    for y in 0..rows {
        for x in 0..cols {
            if img[y * cols + x] == 0 {
                continue;
            }
            if deg[y * cols + x] == 2 {
                continue;
            }
            let start = (x, y);
            for nb in skeleton_neighbors(img, cols, rows, x, y) {
                if visited.contains(&edge_key(cols, start, nb)) {
                    continue;
                }
                let path = trace_from(start, nb, &mut visited);
                if path.len() >= 2 {
                    out.push(path);
                }
            }
        }
    }
    // 2) pure cycles left over
    for y in 0..rows {
        for x in 0..cols {
            if img[y * cols + x] == 0 || deg[y * cols + x] != 2 {
                continue;
            }
            let start = (x, y);
            for nb in skeleton_neighbors(img, cols, rows, x, y) {
                if visited.contains(&edge_key(cols, start, nb)) {
                    continue;
                }
                let mut path = trace_from(start, nb, &mut visited);
                // Close the loop when the walk came back to the start.
                if path.len() >= 3 && path.last() != Some(&start) {
                    // the last step is adjacent to start: append start to close
                    if skeleton_neighbors(img, cols, rows, path.last().unwrap().0, path.last().unwrap().1)
                        .contains(&start)
                    {
                        path.push(start);
                    }
                }
                out.push(path);
            }
        }
    }
    out
}

fn point_seg_dist(p: Point2f, a: Point2f, b: Point2f) -> f64 {
    let vx = b.x - a.x;
    let vy = b.y - a.y;
    let len2 = vx * vx + vy * vy;
    if len2 < 1e-18 {
        return ((p.x - a.x).powi(2) + (p.y - a.y).powi(2)).sqrt();
    }
    let mut t = ((p.x - a.x) * vx + (p.y - a.y) * vy) / len2;
    t = t.clamp(0.0, 1.0);
    let cx = a.x + t * vx;
    let cy = a.y + t * vy;
    ((p.x - cx).powi(2) + (p.y - cy).powi(2)).sqrt()
}

/// Ramer–Douglas–Peucker polyline simplification (iterative).
fn rdp(pts: &[Point2f], eps: f64) -> Vec<Point2f> {
    if pts.len() < 3 || eps <= 0.0 {
        return pts.to_vec();
    }
    let n = pts.len();
    let mut keep = vec![false; n];
    keep[0] = true;
    keep[n - 1] = true;
    let mut stack: Vec<(usize, usize)> = vec![(0, n - 1)];
    while let Some((a, b)) = stack.pop() {
        if b <= a + 1 {
            continue;
        }
        let mut maxd = -1.0;
        let mut idx = a;
        for i in (a + 1)..b {
            let d = point_seg_dist(pts[i], pts[a], pts[b]);
            if d > maxd {
                maxd = d;
                idx = i;
            }
        }
        if maxd > eps {
            keep[idx] = true;
            stack.push((a, idx));
            stack.push((idx, b));
        }
    }
    pts.iter().enumerate().filter(|(i, _)| keep[*i]).map(|(_, p)| *p).collect()
}

/// Extract corridor skeleton lines from a wall drawing.
///
/// `lines` are wall segments (barriers). The largest connected open region of
/// the grid inside `region` is the walkable floor; its thinned centreline is
/// returned as straight segments (each consecutive pair of polyline vertices).
pub fn skeleton_lines(lines: &[Line], region: Region, opts: &SkeletonOptions) -> Vec<Line> {
    if lines.is_empty() || opts.spacing <= 0.0 || region.empty() {
        return Vec::new();
    }
    let mut map = PointMap::new(region, opts.spacing, Point2f::default());
    map.set_blockers(lines.to_vec());
    if map.make_points_largest() == 0 {
        return Vec::new();
    }
    let cols = map.cols;
    let rows = map.rows;
    let mut img = vec![0u8; cols * rows];
    for y in 0..rows {
        for x in 0..cols {
            let idx = map.index(x, y);
            if map.points[idx].filled {
                img[y * cols + x] = 1;
            }
        }
    }
    let thinned = thin_zhang_suen(img, cols, rows);
    let pruned = prune_spurs(thinned, cols, rows, opts.prune);
    let polylines = trace_polylines(&pruned, cols, rows);
    let mut out: Vec<Line> = Vec::new();
    for poly in polylines {
        let pts: Vec<Point2f> = poly.iter().map(|(x, y)| map.point_location(*x, *y)).collect();
        let simp = rdp(&pts, opts.simplify.max(0.0));
        for w in simp.windows(2) {
            if w[0].dist(&w[1]) > 1e-9 && w[0].x.is_finite() && w[0].y.is_finite() && w[1].x.is_finite() && w[1].y.is_finite() {
                out.push(Line::new(w[0], w[1]));
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn thinning_of_solid_block_leaves_a_single_line() {
        let cols = 21usize;
        let rows = 11usize;
        let mut img = vec![0u8; cols * rows];
        for y in 2..9 {
            for x in 2..19 {
                img[y * cols + x] = 1;
            }
        }
        let th = thin_zhang_suen(img, cols, rows);
        let remaining = th.iter().filter(|v| **v > 0).count();
        // Zhang-Suen tapers the two ends by about half the block height.
        assert!(remaining >= 8 && remaining <= 25, "remaining {remaining}");
        let polylines = trace_polylines(&th, cols, rows);
        assert_eq!(polylines.len(), 1, "one centreline");
        let pl = &polylines[0];
        assert!(pl.len() >= 8, "line spans the block, len {}", pl.len());
    }

    #[test]
    fn spur_pruning_removes_short_branch_but_keeps_main_line() {
        // Horizontal skeleton line y=5 from x=2..18 with a short upward spur
        // of 2 cells at x=10 (cells (10,4) and (10,3)).
        let cols = 21usize;
        let rows = 11usize;
        let mut img = vec![0u8; cols * rows];
        for x in 2..19 {
            img[5 * cols + x] = 1;
        }
        img[4 * cols + 10] = 1;
        img[3 * cols + 14] = 0;
        // second spur at x=14 of length 2
        img[4 * cols + 14] = 1;
        img[3 * cols + 14] = 1;
        let pruned = prune_spurs(img.clone(), cols, rows, 4);
        assert_eq!(pruned[4 * cols + 10], 0, "2-cell spur removed");
        assert_eq!(pruned[4 * cols + 14], 0, "2-cell spur removed");
        assert_eq!(pruned[5 * cols + 10], 1, "main line kept");
        // A long spur (length 5) must survive.
        let mut img2 = img;
        for k in 0..5 {
            img2[(5 - k) * cols + 8] = 1;
        }
        // (8,5) is on the main line; cells y=4..=0 form a 5-cell spur.
        let pruned2 = prune_spurs(img2, cols, rows, 4);
        assert_eq!(pruned2[1 * cols + 8], 1, "long spur kept");
    }

    #[test]
    fn rdp_simplifies_collinear_points() {
        let pts = vec![
            Point2f::new(0.0, 0.0),
            Point2f::new(1.0, 0.01),
            Point2f::new(2.0, 0.0),
            Point2f::new(3.0, 0.0),
            Point2f::new(3.0, 2.0),
        ];
        let s = rdp(&pts, 0.1);
        assert_eq!(s.len(), 3);
        assert!((s[1].x - 3.0).abs() < 1e-12 && s[1].y.abs() < 1e-12);
    }

    #[test]
    fn skeleton_of_a_corridor_rectangle_is_a_horizontal_line() {
        // Walls of a 20 x 6 rectangle (x 0..20, y 0..6) in metres, 1 m grid.
        let walls = vec![
            Line::from_xy(0.0, 0.0, 20.0, 0.0),
            Line::from_xy(20.0, 0.0, 20.0, 6.0),
            Line::from_xy(20.0, 6.0, 0.0, 6.0),
            Line::from_xy(0.0, 6.0, 0.0, 0.0),
        ];
        let region = Region::spanning(Point2f::new(0.0, 0.0), Point2f::new(20.0, 6.0));
        let opts = SkeletonOptions { spacing: 1.0, prune: 4, simplify: 0.2 };
        let lines = skeleton_lines(&walls, region, &opts);
        assert!(!lines.is_empty(), "skeleton lines produced");
        let total_len: f64 = lines.iter().map(|l| l.a.dist(&l.b)).sum();
        assert!(total_len > 10.0 && total_len < 19.5, "centreline spans the corridor between tapered ends: {total_len}");
        let mut all_y: Vec<f64> = Vec::new();
        for l in &lines {
            all_y.push(l.a.y);
            all_y.push(l.b.y);
        }
        let mean_y = all_y.iter().sum::<f64>() / all_y.len() as f64;
        assert!((mean_y - 3.0).abs() < 1.2, "centreline near y=3, got {mean_y}");
    }
}
