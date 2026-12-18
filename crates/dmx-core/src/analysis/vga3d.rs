//! Three-dimensional visibility analyses on a triangle mesh.
//!
//! Two complementary instruments, mirroring the 2D VGA/isovist family:
//!
//! * [`isovist3d_point`] / [`isovist3d_points`] - 3D isovist of a viewpoint
//!   (volume by spherical quadrature over Fibonacci directions, per-floor
//!   visible volume and visible-floor count when z bands are supplied, radial
//!   statistics).
//! * [`build_visibility_graph_3d`] / [`analyze_visibility_graph_3d`] - the 3D
//!   visibility graph over the viewpoints (an edge joins two viewpoints that
//!   see each other without hitting the mesh) and its 3D VGA integration
//!   metrics: connectivity, node count, mean depth, Integration [HH] /
//!   [P-value] / [Tekl], entropy and relativised entropy.  The normalisation
//!   formulae are the same as the 2D VGA module ([`super::math`]) so 2D and
//!   3D results are directly comparable.
//!
//! The visibility graph is stored as a packed bitset (N rows of ceil(N/64)
//! u64 words). Breadth-first searches then work word-wise, which keeps even
//! several thousand viewpoints fast without external crates.

use crate::analysis::math::{dvalue, pvalue, teklinteg};
use crate::mesh3d::{fibonacci_sphere, Mesh3d, Point3f};

/// A band counts as visible when its visible volume exceeds this value (m³).
/// Kept identical to the Python pilot (`model3d.py`).
pub const VISIBLE_BAND_MIN_VOLUME: f64 = 0.01;

/// Options for the 3D isovist computation.
#[derive(Clone, Debug)]
pub struct Isovist3dOptions {
    /// Number of uniform sphere directions (Fibonacci spiral, quadrature N).
    pub rays: usize,
    /// Z boundaries of the storeys, ascending, e.g. `[0, 5, 10, 15]`.
    /// Empty disables band volumes and visible-floor counts.
    pub bands: Vec<f64>,
    /// Rays that hit nothing are capped at this distance (m).
    pub max_distance: f64,
}

impl Default for Isovist3dOptions {
    fn default() -> Self {
        Isovist3dOptions { rays: 512, bands: Vec::new(), max_distance: 150.0 }
    }
}

/// 3D isovist metrics of one viewpoint.
#[derive(Clone, Debug, Default)]
pub struct Isovist3d {
    /// Isovist volume in m³: V = (4π / 3N) Σ d_i³.
    pub volume: f64,
    /// Visible volume inside each consecutive z band (m³).
    pub band_volumes: Vec<f64>,
    /// Number of bands whose visible volume exceeds `VISIBLE_BAND_MIN_VOLUME`.
    pub visible_floors: usize,
    pub mean_radial: f64,
    pub max_radial: f64,
    pub min_radial: f64,
    /// Rays that escaped the mesh and were capped at `max_distance`.
    pub escaped_rays: usize,
}

/// 3D isovist of a single viewpoint. `dirs` must be unit directions
/// (use [`fibonacci_sphere`]).
pub fn isovist3d_point(
    mesh: &Mesh3d,
    p: Point3f,
    dirs: &[Point3f],
    bands: &[f64],
    max_distance: f64,
) -> Isovist3d {
    let n = dirs.len().max(1);
    let omega = 4.0 * std::f64::consts::PI / n as f64;
    let nb = if bands.len() >= 2 { bands.len() - 1 } else { 0 };
    let mut sum_t = 0.0;
    let mut sum_t3 = 0.0;
    let mut max_rad = 0.0_f64;
    let mut min_rad = f64::INFINITY;
    let mut escaped = 0usize;
    let mut band_sums = vec![0.0_f64; nb];
    for d in dirs {
        let t = match mesh.raycast(p, *d, max_distance) {
            Some(t) => t,
            None => {
                escaped += 1;
                max_distance
            }
        };
        sum_t += t;
        sum_t3 += t * t * t;
        if t > max_rad {
            max_rad = t;
        }
        if t < min_rad {
            min_rad = t;
        }
        if nb > 0 {
            let dz = d.z;
            for b in 0..nb {
                let zlo = bands[b];
                let zhi = bands[b + 1];
                let (lo, hi) = if dz.abs() > 1e-12 {
                    let ta = (zlo - p.z) / dz;
                    let tb = (zhi - p.z) / dz;
                    let lo = ta.min(tb).max(0.0);
                    let hi = ta.max(tb).min(t);
                    (lo, hi)
                } else if p.z >= zlo && p.z < zhi {
                    (0.0, t)
                } else {
                    (0.0, 0.0)
                };
                if hi > lo {
                    band_sums[b] += hi * hi * hi - lo * lo * lo;
                }
            }
        }
    }
    let factor = omega / 3.0;
    let band_volumes: Vec<f64> = band_sums.iter().map(|v| v * factor).collect();
    let visible_floors = band_volumes.iter().filter(|v| **v > VISIBLE_BAND_MIN_VOLUME).count();
    Isovist3d {
        volume: sum_t3 * factor,
        band_volumes,
        visible_floors,
        mean_radial: sum_t / n as f64,
        max_radial: max_rad,
        min_radial: if min_rad.is_finite() { min_rad } else { 0.0 },
        escaped_rays: escaped,
    }
}

/// Isovist for many viewpoints, preserving input order. Uses up to `threads`
/// std threads (no external dependencies).
pub fn isovist3d_points(
    mesh: &Mesh3d,
    points: &[Point3f],
    opts: &Isovist3dOptions,
    threads: usize,
) -> Vec<Isovist3d> {
    let dirs = fibonacci_sphere(opts.rays.max(4));
    let threads = threads.max(1).min(points.len().max(1));
    if threads <= 1 || points.len() < 8 {
        return points
            .iter()
            .map(|p| isovist3d_point(mesh, *p, &dirs, &opts.bands, opts.max_distance))
            .collect();
    }
    let chunk = (points.len() + threads - 1) / threads;
    let parts: Vec<Vec<Isovist3d>> = std::thread::scope(|scope| {
        let mut handles = Vec::new();
        for ch in points.chunks(chunk) {
            let mesh_ref = mesh;
            let dirs_ref = &dirs;
            let bands_ref = &opts.bands;
            let max_distance = opts.max_distance;
            handles.push(scope.spawn(move || {
                ch.iter()
                    .map(|p| isovist3d_point(mesh_ref, *p, dirs_ref, bands_ref, max_distance))
                    .collect::<Vec<_>>()
            }));
        }
        handles.into_iter().map(|h| h.join().expect("isovist worker panicked")).collect()
    });
    let mut out = Vec::with_capacity(points.len());
    for p in parts {
        out.extend(p);
    }
    out
}

/// Packed-bitset visibility graph over N viewpoints.
#[derive(Clone, Debug, Default)]
pub struct VisibilityGraph3d {
    pub n: usize,
    pub words: usize,
    /// Row i starts at `i * words`; bit j is set when i and j see each other.
    pub adj: Vec<u64>,
}

impl VisibilityGraph3d {
    #[inline]
    pub fn connected(&self, i: usize, j: usize) -> bool {
        (self.adj[i * self.words + j / 64] >> (j % 64)) & 1 == 1
    }
    /// Number of mutually visible viewpoint pairs (undirected edges).
    pub fn edge_count(&self) -> usize {
        let mut bits = 0usize;
        for row in 0..self.n {
            for w in 0..self.words {
                bits += self.adj[row * self.words + w].count_ones() as usize;
            }
        }
        bits / 2
    }
}

/// Build the 3D visibility graph: an edge joins two viewpoints when the open
/// segment between them does not intersect any triangle of `mesh`.
pub fn build_visibility_graph_3d(mesh: &Mesh3d, points: &[Point3f], threads: usize) -> VisibilityGraph3d {
    let n = points.len();
    let words = (n + 63) / 64;
    if n == 0 {
        return VisibilityGraph3d { n, words, adj: Vec::new() };
    }
    let threads = threads.max(1).min(n);
    // Each thread computes a strided subset of upper-triangle rows into local
    // buffers; the packed adjacency matrix is assembled afterwards.
    let parts: Vec<Vec<(usize, Vec<u64>)>> = std::thread::scope(|scope| {
        let mut handles = Vec::new();
        for t in 0..threads {
            let mesh_ref = mesh;
            handles.push(scope.spawn(move || {
                let mut rows: Vec<(usize, Vec<u64>)> = Vec::new();
                let mut i = t;
                while i < n {
                    let mut row = vec![0u64; words];
                    let pi = points[i];
                    for j in (i + 1)..n {
                        if !mesh_ref.occluded(pi, points[j]) {
                            row[j >> 6] |= 1u64 << (j & 63);
                        }
                    }
                    rows.push((i, row));
                    i += threads;
                }
                rows
            }));
        }
        handles.into_iter().map(|h| h.join().expect("graph worker panicked")).collect()
    });
    let mut adj = vec![0u64; n * words];
    for (i, row) in parts.into_iter().flatten() {
        adj[i * words..(i + 1) * words].copy_from_slice(&row);
    }
    // Mirror the upper triangle into the lower triangle.
    for i in 0..n {
        for j in (i + 1)..n {
            if (adj[i * words + (j >> 6)] >> (j & 63)) & 1 == 1 {
                adj[j * words + (i >> 6)] |= 1u64 << (i & 63);
            }
        }
    }
    VisibilityGraph3d { n, words, adj }
}

/// Metrics of one viewpoint for one VGA radius.
#[derive(Clone, Debug, Default)]
pub struct RadiusMetrics3d {
    /// Topological radius in visibility-graph steps (`-1` = whole graph).
    pub radius: i32,
    pub node_count: usize,
    pub mean_depth: f64,
    pub integration_hh: f64,
    pub integration_pvalue: f64,
    pub integration_tekl: f64,
    pub entropy: f64,
    pub rel_entropy: f64,
}

#[derive(Clone, Debug, Default)]
pub struct PointMetrics3d {
    /// Number of other viewpoints directly visible (3D connectivity, degree).
    pub connectivity: usize,
    /// One entry per normalised radius.
    pub radii: Vec<RadiusMetrics3d>,
}

/// Finite radii sorted ascending and deduplicated; `-1` (radius n) appended
/// last when present or when no radius was given.
pub fn normalise_radii_3d(radii: &[i32]) -> Vec<i32> {
    let mut out: Vec<i32> = radii.iter().copied().filter(|r| *r >= 0).collect();
    out.sort_unstable();
    out.dedup();
    if radii.iter().any(|r| *r < 0) || out.is_empty() {
        out.push(-1);
    }
    out
}

fn finalize_radius(radius: i32, total_nodes: i64, total_depth: i64, dist: &[i64]) -> RadiusMetrics3d {
    let mut r = RadiusMetrics3d {
        radius,
        node_count: total_nodes.max(0) as usize,
        mean_depth: -1.0,
        integration_hh: -1.0,
        integration_pvalue: -1.0,
        integration_tekl: -1.0,
        entropy: 0.0,
        rel_entropy: 0.0,
    };
    if total_nodes > 1 {
        let mean_depth = total_depth as f64 / (total_nodes - 1) as f64;
        r.mean_depth = mean_depth;
        if total_nodes > 2 && mean_depth > 1.0 {
            let nc = total_nodes as f64;
            let ra = 2.0 * (mean_depth - 1.0) / (total_nodes - 2) as f64;
            let rra_d = ra / dvalue(nc);
            let rra_p = ra / pvalue(nc);
            let tk = teklinteg(nc, total_depth as f64);
            r.integration_hh = 1.0 / rra_d;
            r.integration_pvalue = 1.0 / rra_p;
            r.integration_tekl = if total_depth - total_nodes + 1 > 1 { tk } else { -1.0 };
        }
        let mut entropy = 0.0;
        let mut rel_entropy = 0.0;
        let mut factorial = 1.0;
        for k in 1..dist.len() {
            if dist[k] > 0 {
                let prob = dist[k] as f64 / (total_nodes - 1) as f64;
                entropy -= prob * prob.log2();
                factorial *= (k + 1) as f64;
                let q = mean_depth.powi(k as i32) / factorial * (-mean_depth).exp();
                rel_entropy += prob * (prob / q).log2();
            }
        }
        r.entropy = entropy;
        r.rel_entropy = rel_entropy;
    }
    r
}

/// 3D VGA integration analysis over the visibility graph.
///
/// `radii` is a list of topological radii (`>= 0`) and/or `-1` for radius n.
/// Every root runs a bitset breadth-first search; metrics at a finite radius
/// are snapshotted when that depth is reached, exactly like the progressive
/// search of `analysis::axial`.
pub fn analyze_visibility_graph_3d(
    graph: &VisibilityGraph3d,
    radii: &[i32],
    threads: usize,
) -> Vec<PointMetrics3d> {
    let n = graph.n;
    if n == 0 {
        return Vec::new();
    }
    let radii = normalise_radii_3d(radii);
    let need_full = radii.iter().any(|r| *r < 0);
    let max_finite = radii.iter().copied().filter(|r| *r >= 0).max();
    let words = graph.words;
    let threads = threads.max(1).min(n);
    let root_chunk = ((n + threads - 1) / threads).max(1);
    let all: Vec<(usize, PointMetrics3d)> = std::thread::scope(|scope| {
        let mut handles = Vec::new();
        for start in (0..n).step_by(root_chunk) {
            let end = (start + root_chunk).min(n);
            let radii_ref = &radii;
            handles.push(scope.spawn(move || {
                let mut out: Vec<(usize, PointMetrics3d)> = Vec::with_capacity(end - start);
                let mut visited = vec![0u64; words];
                let mut frontier = vec![0u64; words];
                let mut next = vec![0u64; words];
                for root in start..end {
                    let mut connectivity = 0usize;
                    for w in 0..words {
                        connectivity += graph.adj[root * words + w].count_ones() as usize;
                    }
                    let mut result = PointMetrics3d {
                        connectivity,
                        radii: vec![RadiusMetrics3d::default(); radii_ref.len()],
                    };
                    let mut done = vec![false; radii_ref.len()];
                    for v in visited.iter_mut() {
                        *v = 0;
                    }
                    for v in frontier.iter_mut() {
                        *v = 0;
                    }
                    visited[root >> 6] |= 1u64 << (root & 63);
                    frontier[root >> 6] |= 1u64 << (root & 63);
                    let mut total_nodes: i64 = 1;
                    let mut total_depth: i64 = 0;
                    let mut depth: i32 = 0;
                    let mut dist: Vec<i64> = vec![1];
                    for (ri, rr) in radii_ref.iter().enumerate() {
                        if *rr == 0 {
                            result.radii[ri] = finalize_radius(*rr, total_nodes, total_depth, &dist);
                            done[ri] = true;
                        }
                    }
                    loop {
                        if !need_full {
                            if let Some(mf) = max_finite {
                                if depth >= mf {
                                    break;
                                }
                            }
                        }
                        for v in next.iter_mut() {
                            *v = 0;
                        }
                        // Union the adjacency rows of the current frontier.
                        let mut any_frontier = false;
                        for w in 0..words {
                            let mut bits = frontier[w];
                            if bits == 0 {
                                continue;
                            }
                            any_frontier = true;
                            while bits != 0 {
                                let bit = bits.trailing_zeros() as usize;
                                bits &= bits - 1;
                                let u = (w << 6) + bit;
                                if u >= n {
                                    continue;
                                }
                                let row = &graph.adj[u * words..(u + 1) * words];
                                for k in 0..words {
                                    next[k] |= row[k];
                                }
                            }
                        }
                        if !any_frontier {
                            break;
                        }
                        let mut cnt = 0usize;
                        for k in 0..words {
                            next[k] &= !visited[k];
                            cnt += next[k].count_ones() as usize;
                        }
                        if cnt == 0 {
                            break;
                        }
                        depth += 1;
                        total_depth += depth as i64 * cnt as i64;
                        total_nodes += cnt as i64;
                        dist.push(cnt as i64);
                        for k in 0..words {
                            visited[k] |= next[k];
                            frontier[k] = next[k];
                        }
                        for (ri, rr) in radii_ref.iter().enumerate() {
                            if *rr == depth {
                                result.radii[ri] = finalize_radius(*rr, total_nodes, total_depth, &dist);
                                done[ri] = true;
                            }
                        }
                    }
                    for (ri, rr) in radii_ref.iter().enumerate() {
                        if !done[ri] {
                            result.radii[ri] = finalize_radius(*rr, total_nodes, total_depth, &dist);
                        }
                    }
                    out.push((root, result));
                }
                out
            }));
        }
        let mut merged: Vec<(usize, PointMetrics3d)> = Vec::with_capacity(n);
        for h in handles {
            merged.extend(h.join().expect("vga3d worker panicked"));
        }
        merged.sort_unstable_by_key(|(i, _)| *i);
        merged
    });
    all.into_iter().map(|(_, m)| m).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh3d::Tri;

    fn floor_and_walls() -> Mesh3d {
        // Two parallel walls at x=0 and x=10, a floor at z=0 and a roof at z=5,
        // closed at y=0 and y=20.
        let quads: Vec<[Point3f; 4]> = vec![
            // floor z=0
            [Point3f::new(0., 0., 0.), Point3f::new(10., 0., 0.), Point3f::new(10., 20., 0.), Point3f::new(0., 20., 0.)],
            // roof z=5
            [Point3f::new(0., 0., 5.), Point3f::new(10., 0., 5.), Point3f::new(10., 20., 5.), Point3f::new(0., 20., 5.)],
            // walls
            [Point3f::new(0., 0., 0.), Point3f::new(0., 20., 0.), Point3f::new(0., 20., 5.), Point3f::new(0., 0., 5.)],
            [Point3f::new(10., 0., 0.), Point3f::new(10., 20., 0.), Point3f::new(10., 20., 5.), Point3f::new(10., 0., 5.)],
            [Point3f::new(0., 0., 0.), Point3f::new(10., 0., 0.), Point3f::new(10., 0., 5.), Point3f::new(0., 0., 5.)],
            [Point3f::new(0., 20., 0.), Point3f::new(10., 20., 0.), Point3f::new(10., 20., 5.), Point3f::new(0., 20., 5.)],
        ];
        let mut tris = Vec::new();
        for q in quads {
            tris.push(Tri::new(q[0], q[1], q[2]));
            tris.push(Tri::new(q[0], q[2], q[3]));
        }
        Mesh3d::new(tris)
    }

    #[test]
    fn isovist_volume_of_rectangular_room_with_small_rays() {
        // A 10 x 20 x 5 room seen from its centre: volume of the room is 1000 m³
        // and the isovist from the interior is (almost) the whole room.
        let mesh = floor_and_walls();
        let dirs = fibonacci_sphere(8192);
        let iso = isovist3d_point(&mesh, Point3f::new(5., 10., 2.5), &dirs, &[0.0, 5.0], 100.0);
        let rel_err = (iso.volume - 1000.0).abs() / 1000.0;
        assert!(rel_err < 0.05, "volume {} vs 1000 ({})", iso.volume, rel_err);
        assert_eq!(iso.band_volumes.len(), 1);
        assert!((iso.band_volumes[0] - iso.volume).abs() < 1e-6);
        assert_eq!(iso.visible_floors, 1);
        assert_eq!(iso.escaped_rays, 0);
        assert!(iso.max_radial > iso.mean_radial && iso.mean_radial > iso.min_radial);
    }

    #[test]
    fn visible_floor_count_with_band_volumes() {
        // Two stacked rooms connected by a central opening would see 2 bands;
        // here test the band arithmetic on the single room: bands [0,2.5] and
        // [2.5,5] must both be visible from z = 2.5 (point on the boundary is
        // classified into the upper band by `>= zlo && < zhi`).
        let mesh = floor_and_walls();
        let dirs = fibonacci_sphere(4096);
        let iso = isovist3d_point(&mesh, Point3f::new(5., 10., 2.5), &dirs, &[0.0, 2.5, 5.0], 100.0);
        assert_eq!(iso.visible_floors, 2, "band vols {:?}", iso.band_volumes);
        assert!((iso.band_volumes[0] + iso.band_volumes[1] - iso.volume).abs() < 1e-6);
    }

    #[test]
    fn visibility_graph_and_integration_on_small_room() {
        let mesh = floor_and_walls();
        // All six points see each other inside the closed room: complete graph K6.
        let pts = vec![
            Point3f::new(2., 2., 1.6),
            Point3f::new(8., 2., 1.6),
            Point3f::new(2., 10., 1.6),
            Point3f::new(8., 10., 1.6),
            Point3f::new(5., 18., 1.6),
            Point3f::new(5., 6., 1.6),
        ];
        let g = build_visibility_graph_3d(&mesh, &pts, 2);
        assert_eq!(g.edge_count(), 15, "complete graph K6 has 15 edges");
        for i in 0..6 {
            for j in 0..6 {
                assert_eq!(g.connected(i, j), i != j);
            }
        }
        let m = analyze_visibility_graph_3d(&g, &[-1], 2);
        assert_eq!(m.len(), 6);
        for p in &m {
            assert_eq!(p.connectivity, 5);
            let r = &p.radii[0];
            assert_eq!(r.node_count, 6);
            assert!((r.mean_depth - 1.0).abs() < 1e-12, "mean depth of K6 is 1");
            // K6: mean depth 1 -> integration not defined by RA formula (depth must exceed 1),
            // must remain the -1 sentinel rather than NaN.
            assert_eq!(r.integration_hh, -1.0);
            assert!((r.entropy).abs() < 1e-12);
        }
        // A finite radius snapshots the same clique at radius 1.
        let m1 = analyze_visibility_graph_3d(&g, &[1, -1], 1);
        assert_eq!(m1[0].radii[0].node_count, 6);
        assert_eq!(m1[0].radii[1].node_count, 6);
    }

    #[test]
    fn visibility_graph_respects_blocking_wall() {
        // Two small rooms separated by an interior wall with a doorway gap:
        // points directly across the wall must not see each other.
        let p = |x: f64, y: f64, z: f64| Point3f::new(x, y, z);
        // Wall plane x=5 from y=0..10 at z=0..4 (plus floor/roof), gap y>10 open.
        let quad = |a: Point3f, b: Point3f, c: Point3f, d: Point3f, out: &mut Vec<Tri>| {
            out.push(Tri::new(a, b, c));
            out.push(Tri::new(a, c, d));
        };
        let mut tris = Vec::new();
        quad(p(0., 0., 0.), p(10., 0., 0.), p(10., 12., 0.), p(0., 12., 0.), &mut tris); // floor
        quad(p(0., 0., 4.), p(10., 0., 4.), p(10., 12., 4.), p(0., 12., 4.), &mut tris); // roof
        quad(p(5., 0., 0.), p(5., 8., 0.), p(5., 8., 4.), p(5., 0., 4.), &mut tris); // dividing wall
        // outer walls at x=0, x=10, y=0, y=12 omitted: rays may escape but
        // visibility tests only require that the wall blocks straight paths.
        let mesh = Mesh3d::new(tris);
        let pts = vec![p(2., 2., 1.6), p(8., 2., 1.6), p(2., 11., 1.6), p(8., 11., 1.6)];
        let g = build_visibility_graph_3d(&mesh, &pts, 1);
        assert!(!g.connected(0, 1), "wall must block the direct line");
        assert!(g.connected(0, 2) && g.connected(1, 3));
        assert!(g.connected(2, 3));
    }
}
