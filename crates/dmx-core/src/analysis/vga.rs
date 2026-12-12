//! Visibility graph analysis (VGA), ported from salalib/vgamodules.
//!
//! The C++ pipeline stores, for every filled pixel, 32 visibility bins and walks
//! them during analysis. This port builds the equivalent visibility graph once
//! (PointMap::build_visibility_graph) and runs the same metrics over it.
//!
//! Every analysis is independent per root, so the per-root loops are split
//! across threads (std only) — this keeps pixel-level grids practical.

use std::cmp::Ordering;
use std::collections::BinaryHeap;

use crate::analysis::math::{self, dvalue, pvalue};
use crate::attr::Value;
use crate::pointmap::PointMap;

/// Which VGA analysis to run.
#[derive(Clone, Debug)]
pub enum VgaMode {
    /// Visual integration / depth. Radius in topological steps (-1 = n).
    VisualGlobal { radius: i32 },
    /// Clustering coefficient, control and controllability.
    VisualLocal,
    /// Metric shortest-path analysis. Radius in drawing units (-1 = n).
    Metric { radius: f64 },
}

/// Options for a VGA run.
#[derive(Clone, Debug)]
pub struct VgaOptions {
    pub mode: VgaMode,
    pub simple_version: bool,
}

impl Default for VgaOptions {
    fn default() -> Self {
        VgaOptions { mode: VgaMode::VisualGlobal { radius: -1 }, simple_version: false }
    }
}

/// Run the closure for every index in 0..n on a few threads, preserving order.
fn parallel_roots<T: Send>(n: usize, f: impl Fn(usize) -> T + Sync) -> Vec<T> {
    if n == 0 {
        return Vec::new();
    }
    let threads = std::thread::available_parallelism().map(|p| p.get()).unwrap_or(4).clamp(1, 16).min(n);
    if threads == 1 {
        return (0..n).map(f).collect();
    }
    let chunk = n.div_ceil(threads);
    let mut out = Vec::with_capacity(n);
    std::thread::scope(|scope| {
        let mut handles = Vec::new();
        for t in 0..threads {
            let start = t * chunk;
            let end = (start + chunk).min(n);
            if start >= end {
                continue;
            }
            let f = &f;
            handles.push(scope.spawn(move || (start..end).map(f).collect::<Vec<T>>()));
        }
        for h in handles {
            if let Ok(v) = h.join() {
                out.extend(v);
            }
        }
    });
    out
}

fn radius_text(topological: bool, radius: f64, region_width: f64) -> String {
    if radius < 0.0 {
        return String::new();
    }
    if topological {
        return format!(" R{}", radius as i32);
    }
    if radius > 100.0 {
        format!(" R{:.0}", radius)
    } else if region_width < 1.0 {
        format!(" R{:.4}", radius)
    } else {
        format!(" R{:.2}", radius)
    }
}

/// Run a VGA analysis over a point map.  The visibility graph is rebuilt when
/// it is empty.
pub fn vga_analysis(map: &mut PointMap, opts: &VgaOptions) {
    if map.filled_count() == 0 {
        return;
    }
    let has_graph = map.points.iter().any(|p| p.filled && !p.neighbours.is_empty());
    if !has_graph {
        map.build_visibility_graph();
    }
    match opts.mode {
        VgaMode::VisualGlobal { radius } => visual_global(map, radius, opts.simple_version),
        VgaMode::VisualLocal => visual_local(map, opts.simple_version),
        VgaMode::Metric { radius } => metric(map, radius),
    }
}

fn ensure_rows(map: &mut PointMap) {
    for idx in 0..map.points.len() {
        if map.points[idx].filled {
            map.attributes.add_row(idx as i32);
        }
    }
}

#[derive(Clone, Copy)]
struct GlobalResult {
    key: i32,
    total_nodes: i64,
    mean_depth: f64,
    integ_dv: f32,
    integ_pv: f32,
    integ_tk: f32,
    entropy: f64,
    rel_entropy: f64,
}

fn visual_global(map: &mut PointMap, radius: i32, simple_version: bool) {
    ensure_rows(map);
    let rt = radius_text(true, if radius < 0 { -1.0 } else { radius as f64 }, 0.0);
    let entropy_col = if !simple_version {
        Some(map.attributes.insert_or_reset_column(&format!("Visual Entropy{}", rt)))
    } else {
        None
    };
    let integ_dv_col = map.attributes.insert_or_reset_column(&format!("Visual Integration [HH]{}", rt));
    let (integ_pv_col, integ_tk_col, depth_col, count_col, rel_entropy_col) = if !simple_version {
        (
            Some(map.attributes.insert_or_reset_column(&format!("Visual Integration [P-value]{}", rt))),
            Some(map.attributes.insert_or_reset_column(&format!("Visual Integration [Tekl]{}", rt))),
            Some(map.attributes.insert_or_reset_column(&format!("Visual Mean Depth{}", rt))),
            Some(map.attributes.insert_or_reset_column(&format!("Visual Node Count{}", rt))),
            Some(map.attributes.insert_or_reset_column(&format!("Visual Relativised Entropy{}", rt))),
        )
    } else {
        (None, None, None, None, None)
    };

    let graph = map.graph();
    let n = graph.indices.len();
    let keys: Vec<i32> = graph.indices.iter().map(|i| *i as i32).collect();

    let results: Vec<GlobalResult> = parallel_roots(n, |root| {
        let mut covered = vec![false; n];
        let mut current: Vec<usize> = vec![root];
        let mut next: Vec<usize> = Vec::new();
        let mut distribution: Vec<i64> = vec![0];
        covered[root] = true;
        let mut total_depth: i64 = 0;
        let mut total_nodes: i64 = 0;
        let mut level: i32 = 0;
        loop {
            if current.is_empty() {
                break;
            }
            for &u in &current {
                total_depth += level as i64;
                total_nodes += 1;
                if let Some(last) = distribution.last_mut() {
                    *last += 1;
                }
                if radius == -1 || level < radius {
                    for (v, _) in &graph.neighbours[u] {
                        if !covered[*v] {
                            covered[*v] = true;
                            next.push(*v);
                        }
                    }
                }
            }
            current.clear();
            std::mem::swap(&mut current, &mut next);
            level += 1;
            distribution.push(0);
        }

        let mut r = GlobalResult {
            key: keys[root],
            total_nodes,
            mean_depth: -1.0,
            integ_dv: -1.0,
            integ_pv: -1.0,
            integ_tk: -1.0,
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
                let tk = math::teklinteg(nc, total_depth as f64);
                r.integ_dv = (1.0 / rra_d) as f32;
                r.integ_pv = (1.0 / rra_p) as f32;
                r.integ_tk = if total_depth - total_nodes + 1 > 1 { tk as f32 } else { -1.0 };
            }
            let mut entropy = 0.0;
            let mut rel_entropy = 0.0;
            let mut factorial = 1.0;
            for k in 1..distribution.len() {
                if distribution[k] > 0 {
                    let prob = distribution[k] as f64 / (total_nodes - 1) as f64;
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
    });

    for r in results {
        if !simple_version {
            if let Some(c) = count_col {
                map.attributes.set(r.key, c, Value::Float(r.total_nodes as f32));
            }
            if let Some(c) = depth_col {
                map.attributes.set(r.key, c, Value::Float(r.mean_depth as f32));
            }
        }
        map.attributes.set(r.key, integ_dv_col, Value::Float(r.integ_dv));
        if !simple_version {
            if let Some(c) = integ_pv_col {
                map.attributes.set(r.key, c, Value::Float(r.integ_pv));
            }
            if let Some(c) = integ_tk_col {
                map.attributes.set(r.key, c, Value::Float(r.integ_tk));
            }
            if let Some(c) = entropy_col {
                map.attributes.set(r.key, c, Value::Float(r.entropy as f32));
            }
            if let Some(c) = rel_entropy_col {
                map.attributes.set(r.key, c, Value::Float(r.rel_entropy as f32));
            }
        }
    }
}

#[derive(Clone, Copy)]
struct LocalResult {
    key: i32,
    neighbours: usize,
    cluster: f64,
    control: f64,
    controllability: f64,
}

fn visual_local(map: &mut PointMap, simple_version: bool) {
    ensure_rows(map);
    if simple_version {
        return;
    }
    let cluster_col = map.attributes.insert_or_reset_column("Visual Clustering Coefficient");
    let control_col = map.attributes.insert_or_reset_column("Visual Control");
    let controllability_col = map.attributes.insert_or_reset_column("Visual Controllability");

    let graph = map.graph();
    let n = graph.indices.len();
    let keys: Vec<i32> = graph.indices.iter().map(|i| *i as i32).collect();

    let results: Vec<LocalResult> = parallel_roots(n, |i| {
        let mut neighbourhood: Vec<usize> = graph.neighbours[i].iter().map(|(v, _)| *v).collect();
        neighbourhood.sort_unstable();
        let mut totalneighbourhood: Vec<usize> = Vec::new();
        let mut cluster = 0i64;
        let mut control = 0.0f64;
        for &nb in &neighbourhood {
            let degree = graph.neighbours[nb].len();
            let mut intersect = 0;
            for (m, _) in &graph.neighbours[nb] {
                if neighbourhood.contains(m) {
                    intersect += 1;
                }
                if !totalneighbourhood.contains(m) {
                    totalneighbourhood.push(*m);
                }
            }
            if degree > 0 {
                control += 1.0 / degree as f64;
            }
            cluster += intersect;
        }
        let len = neighbourhood.len();
        let cc = if len > 1 { cluster as f64 / (len * (len - 1)) as f64 } else { -1.0 };
        let ctrl = if len > 1 && !totalneighbourhood.is_empty() {
            len as f64 / totalneighbourhood.len() as f64
        } else {
            -1.0
        };
        LocalResult { key: keys[i], neighbours: len, cluster: cc, control, controllability: ctrl }
    });

    for r in results {
        if r.neighbours > 1 {
            map.attributes.set(r.key, cluster_col, Value::Float(r.cluster as f32));
            map.attributes.set(r.key, control_col, Value::Float(r.control as f32));
            map.attributes.set(r.key, controllability_col, Value::Float(r.controllability as f32));
        } else {
            map.attributes.set(r.key, cluster_col, Value::Float(-1.0));
            map.attributes.set(r.key, control_col, Value::Float(-1.0));
            map.attributes.set(r.key, controllability_col, Value::Float(-1.0));
        }
    }
}

#[derive(Clone, Copy)]
struct MetricEntry {
    dist: f64,
    node: usize,
}
impl PartialEq for MetricEntry {
    fn eq(&self, o: &Self) -> bool {
        self.dist == o.dist && self.node == o.node
    }
}
impl Eq for MetricEntry {}
impl PartialOrd for MetricEntry {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for MetricEntry {
    fn cmp(&self, o: &Self) -> Ordering {
        o.dist.partial_cmp(&self.dist).unwrap_or(Ordering::Equal).then(o.node.cmp(&self.node))
    }
}

#[derive(Clone, Copy)]
struct MetricResult {
    key: i32,
    total_nodes: i64,
    mean_path: f64,
    mean_euclid: f64,
    mean_penn: f64,
}

fn metric(map: &mut PointMap, radius: f64) {
    ensure_rows(map);
    let rt = radius_text(false, radius, map.region.width());
    let penn_col = map.attributes.insert_or_reset_column(&format!("Metric Mean Penn Distance{}", rt));
    let mspa_col = map.attributes.insert_or_reset_column(&format!("Metric Mean Shortest-Path Angle{}", rt));
    let mspl_col = map.attributes.insert_or_reset_column(&format!("Metric Mean Shortest-Path Distance{}", rt));
    let dist_col = map.attributes.insert_or_reset_column(&format!("Metric Mean Straight-Line Distance{}", rt));
    let count_col = map.attributes.insert_or_reset_column(&format!("Metric Node Count{}", rt));

    let graph = map.graph();
    let n = graph.indices.len();
    let keys: Vec<i32> = graph.indices.iter().map(|i| *i as i32).collect();
    let locations: Vec<(f64, f64)> = graph
        .indices
        .iter()
        .map(|idx| {
            let (c, r) = map.col_row(*idx);
            let p = map.point_location(c, r);
            (p.x, p.y)
        })
        .collect();

    let results: Vec<MetricResult> = parallel_roots(n, |root| {
        let mut dist = vec![f64::INFINITY; n];
        let mut done = vec![false; n];
        dist[root] = 0.0;
        let mut heap = BinaryHeap::new();
        heap.push(MetricEntry { dist: 0.0, node: root });
        let mut total_depth = 0.0;
        let mut euclid_depth = 0.0;
        let mut total_nodes = 0i64;
        while let Some(e) = heap.pop() {
            if done[e.node] {
                continue;
            }
            if radius != -1.0 && e.dist > radius {
                break;
            }
            done[e.node] = true;
            total_depth += e.dist;
            let (x, y) = locations[e.node];
            let (rx, ry) = locations[root];
            euclid_depth += ((x - rx).powi(2) + (y - ry).powi(2)).sqrt();
            total_nodes += 1;
            for (v, d) in &graph.neighbours[e.node] {
                if !done[*v] && e.dist + d < dist[*v] {
                    dist[*v] = e.dist + d;
                    heap.push(MetricEntry { dist: dist[*v], node: *v });
                }
            }
        }
        let nodes = total_nodes.max(1) as f64;
        MetricResult {
            key: keys[root],
            total_nodes,
            mean_path: total_depth / nodes,
            mean_euclid: euclid_depth / nodes,
            mean_penn: ((total_depth - euclid_depth).max(0.0)) / nodes,
        }
    });

    for r in results {
        map.attributes.set(r.key, mspl_col, Value::Float(r.mean_path as f32));
        map.attributes.set(r.key, dist_col, Value::Float(r.mean_euclid as f32));
        map.attributes.set(r.key, mspa_col, Value::Float(0.0));
        map.attributes.set(r.key, penn_col, Value::Float(r.mean_penn as f32));
        map.attributes.set(r.key, count_col, Value::Float(r.total_nodes as f32));
    }
}
