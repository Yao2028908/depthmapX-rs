//! Segment map generation and angular / topological / metric analysis.
//!
//! Map generation follows salalib/axialmap.cpp (ShapeGraph::makeSegmentMap)
//! step by step: each axial line is split at the intersection points of its
//! connected lines, breaks closer than the overlap distance are merged, and
//! segments of the two lines are wired together with directed forward/backward
//! connections.  That directed model is essential: a segment entered at one end
//! can only be left through the other end (no U-turns), which is what the
//! C++ analysis relies on.
//!
//! Angular weights are 2 * acos(-dot(d1, d2)) / PI, where d1 and d2 point away
//! from the junction, so a straight continuation is 0, a right angle 1 and a
//! reversal 2 (one unit = 90 degrees).

use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap};

use crate::attr::{AttributeTable, Value};
use crate::geom::{Line, Point2f, Region, TOLERANCE_A, TOLERANCE_C};
use crate::shape::{Connector, MapType, ShapeMap};

/// Weight function for segment analysis.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WeightType {
    Angular,
    Topological,
    Metric,
}

/// Options for a segment analysis.
#[derive(Clone, Debug)]
pub struct SegmentOptions {
    pub weight: WeightType,
    /// Radii; angular in 90-degree units, topological in steps, metric in
    /// drawing units. -1 means "radius n".
    pub radii: Vec<f64>,
    pub choice: bool,
    /// Include RA / RRA / Integration [HH] derived from the depths.
    pub full_output: bool,
}

impl Default for SegmentOptions {
    fn default() -> Self {
        SegmentOptions { weight: WeightType::Angular, radii: vec![-1.0], choice: false, full_output: true }
    }
}

impl SegmentOptions {
    pub fn normalised_radii(&self) -> Vec<f64> {
        let mut radii: Vec<f64> = self.radii.iter().copied().filter(|r| *r >= 0.0).collect();
        radii.sort_by(|a, b| a.partial_cmp(b).unwrap());
        radii.dedup_by(|a, b| (*a - *b).abs() < 1e-12);
        if self.radii.iter().any(|r| *r < 0.0) || radii.is_empty() {
            radii.push(-1.0);
        }
        radii
    }
}

fn radius_suffix(weight: WeightType, radius: f64) -> String {
    if radius < 0.0 {
        return String::new();
    }
    match weight {
        WeightType::Angular => {
            let text = if radius > 100.0 {
                format!("{:.0}", radius)
            } else if radius < 0.1 {
                format!("{:.4}", radius)
            } else {
                format!("{:.2}", radius)
            };
            format!(" R{}", text)
        }
        WeightType::Topological | WeightType::Metric => format!(" R{:.0} metric", radius),
    }
}

fn prefix(weight: WeightType) -> &'static str {
    match weight {
        WeightType::Angular => "Angular ",
        WeightType::Topological => "Topological ",
        WeightType::Metric => "Metric ",
    }
}

/// Angular weight of a turn: 2 * acos(-dot) / PI (1 = 90 degrees).
pub fn angular_weight(from: Point2f, to: Point2f) -> f64 {
    let a = from.normalise();
    let b = to.normalise();
    let d = -crate::geom::dot(a, b);
    2.0 * d.clamp(-1.0, 1.0).acos() / std::f64::consts::PI
}

/// Build a segment map from a set of axial/drawing lines.
///
/// This mirrors ShapeGraph::makeSegmentMap, including its handling of very
/// short end stubs and of coincident breaks.
pub fn make_segment_map(lines: &[Line], region: Region, stub_removal: f64) -> ShapeMap {
    let mut map = ShapeMap::new("Segment Map", MapType::Segment);
    map.region = region;

    // the axial connection graph decides which intersections create breaks
    let mut source = ShapeMap::new("source", MapType::Axial);
    for l in lines {
        source.make_line_shape(*l);
    }
    source.make_connections();

    let mut segments: Vec<Line> = Vec::new();
    let mut axial_refs: Vec<usize> = Vec::new();
    // (line i, line j) -> segments of line i on either side of their crossing
    let mut segmentlist: HashMap<(usize, usize), (i32, i32)> = HashMap::new();

    for (i, line) in lines.iter().enumerate() {
        if line.length() < 1e-12 {
            continue;
        }
        let axis = if line.width() >= line.height() { 0 } else { 1 };
        let parity = if axis == 0 { 1.0 } else { line.sign() };
        let extent = if axis == 0 { line.width() } else { line.height() };

        // ---- collect and sort the breaks along the chosen axis -------------
        // The tuple holds (ordering key along the line, real axis coordinate,
        // connected line).  The ordering key is parity-scaled so descending
        // lines still run from their start to their end.
        let mut breaks: Vec<(f64, f64, usize)> = Vec::new();
        let connections = source.connectors.get(i).map(|c| c.connections.clone()).unwrap_or_default();
        for &j in &connections {
            if j == i {
                continue;
            }
            let other = match lines.get(j) {
                Some(o) => o,
                None => continue,
            };
            let p = crate::geom::intersection_point(line, other, TOLERANCE_A);
            if p.x.is_finite() && p.y.is_finite() {
                let coord = if axis == 0 { p.x } else { p.y };
                breaks.push((parity * coord, coord, j));
            }
        }
        breaks.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());

        let neardist = extent * if stub_removal == 0.0 { TOLERANCE_C } else { stub_removal };
        let overlapdist = extent * TOLERANCE_C;
        let start_coord = parity * if axis == 0 { line.start().x } else { line.start().y };
        let end_coord = parity * if axis == 0 { line.end().x } else { line.end().y };

        // ---- walk the breaks, creating segments between them ----------------
        let mut lastpoint = line.start();
        let mut seg_a: i32 = -1;
        let mut idx = 0usize;
        while idx < breaks.len() {
            let group_start = breaks[idx].0;
            let group_coord = breaks[idx].1;
            if seg_a == -1 {
                let thispoint = line.point_on_line(group_coord, axis);
                if (group_start - start_coord).abs() < neardist {
                    seg_a = -1;
                } else {
                    let seg = Line::new(line.start(), thispoint);
                    segments.push(seg);
                    axial_refs.push(i);
                    seg_a = (segments.len() - 1) as i32;
                }
                lastpoint = thispoint;
            }

            // all breaks at (almost) the same place belong to this junction
            let mut keylist: Vec<usize> = Vec::new();
            while idx < breaks.len() && (breaks[idx].0 - group_start).abs() < overlapdist {
                keylist.push(breaks[idx].2);
                idx += 1;
            }

            let seg_b: i32;
            let at_end = idx == breaks.len()
                && (end_coord - breaks[breaks.len() - 1].0).abs() < neardist;
            if at_end {
                seg_b = -1;
            } else {
                let thispoint = if idx < breaks.len() {
                    line.point_on_line(breaks[idx].1, axis)
                } else {
                    line.end()
                };
                let seg = Line::new(lastpoint, thispoint);
                segments.push(seg);
                axial_refs.push(i);
                seg_b = (segments.len() - 1) as i32;
                lastpoint = thispoint;
            }

            // ---- wire this crossing to the earlier line ---------------------
            for &j in &keylist {
                if j < i {
                    if let Some(&(seg_1, seg_2)) = segmentlist.get(&(j, i)) {
                        connect_pair(&mut map.connectors, &segments, seg_a, seg_1, seg_b, seg_2);
                    }
                } else {
                    segmentlist.insert((i, j), (seg_a, seg_b));
                }
            }
            if seg_a != -1 && seg_b != -1 {
                add_directed(&mut map.connectors, seg_a as usize, false, 1, seg_b as usize, 0.0);
                add_directed(&mut map.connectors, seg_b as usize, true, -1, seg_a as usize, 0.0);
            }
            seg_a = seg_b;
        }
    }

    // ---- store the segments and their basic attributes --------------------
    for seg in &segments {
        map.make_line_shape(*seg);
    }
    map.attributes.clear();
    for key in map.shapes.keys() {
        map.attributes.add_row(*key);
    }
    let axial_col = map.attributes.insert_or_reset_locked_column("Axial Line Ref");
    let length_col = map.attributes.insert_or_reset_locked_column("Segment Length");
    let keys: Vec<i32> = map.shapes.keys().copied().collect();
    for (i, key) in keys.iter().enumerate() {
        map.attributes.set(*key, axial_col, Value::Int(axial_refs[i] as i32));
        map.attributes.set(*key, length_col, Value::Float(segments[i].length() as f32));
    }
    while map.connectors.len() < map.shapes.len() {
        map.connectors.push(Connector::default());
    }
    for (i, key) in map.shapes.keys().enumerate() {
        map.connectors[i].ss_weight = map.shapes[key].get_length() as f32;
    }
    // undirected mirror of the directed connections (used by Connectivity,
    // Control and any generic graph consumer)
    for i in 0..map.connectors.len() {
        let mut neigh: Vec<usize> = map.connectors[i]
            .forward_segconns
            .iter()
            .map(|(_, n, _)| *n)
            .chain(map.connectors[i].back_segconns.iter().map(|(_, n, _)| *n))
            .collect();
        neigh.sort_unstable();
        neigh.dedup();
        let mut weights = Vec::with_capacity(neigh.len());
        for n in &neigh {
            let w = map.connectors[i]
                .forward_segconns
                .iter()
                .find(|(_, m, _)| m == n)
                .map(|(_, _, w)| *w)
                .or_else(|| map.connectors[i].back_segconns.iter().find(|(_, m, _)| m == n).map(|(_, _, w)| *w))
                .unwrap_or(0.0);
            weights.push(w);
        }
        map.connectors[i].connections = neigh;
        map.connectors[i].weights = weights;
    }
    map
}

/// Connect the two segments of line i with the two segments of line j at a
/// shared break, with the directions used by makeSegmentMap.
fn connect_pair(
    connectors: &mut Vec<Connector>,
    segments: &[Line],
    seg_a: i32,
    seg_1: i32,
    seg_b: i32,
    seg_2: i32,
) {
    let vec_of = |s: i32, from_start: bool| -> Option<Point2f> {
        if s < 0 {
            return None;
        }
        let l = segments[s as usize];
        Some(if from_start { l.end() - l.start() } else { l.start() - l.end() })
    };
    if let (Some(alpha), Some(seg1)) = (vec_of(seg_a, false), Some(seg_1)) {
        if let Some(beta) = vec_of(seg1, false) {
            add_directed(connectors, seg_a as usize, false, -1, seg1 as usize, angular_weight(alpha, beta));
            add_directed(connectors, seg1 as usize, false, -1, seg_a as usize, angular_weight(alpha, beta));
        }
    }
    if let (Some(alpha), Some(seg2)) = (vec_of(seg_a, false), Some(seg_2)) {
        if let Some(beta) = vec_of(seg2, true) {
            add_directed(connectors, seg_a as usize, false, 1, seg2 as usize, angular_weight(alpha, beta));
            add_directed(connectors, seg2 as usize, true, -1, seg_a as usize, angular_weight(alpha, beta));
        }
    }
    if let (Some(alpha), Some(seg1)) = (vec_of(seg_b, true), Some(seg_1)) {
        if let Some(beta) = vec_of(seg1, false) {
            add_directed(connectors, seg_b as usize, true, -1, seg1 as usize, angular_weight(alpha, beta));
            add_directed(connectors, seg1 as usize, false, 1, seg_b as usize, angular_weight(alpha, beta));
        }
    }
    if let (Some(alpha), Some(seg2)) = (vec_of(seg_b, true), Some(seg_2)) {
        if let Some(beta) = vec_of(seg2, true) {
            add_directed(connectors, seg_b as usize, true, 1, seg2 as usize, angular_weight(alpha, beta));
            add_directed(connectors, seg2 as usize, true, 1, seg_b as usize, angular_weight(alpha, beta));
        }
    }
}

/// Add a directed segment connection. from_start says whether the junction is
/// at the from-segment start (so the connection leaves via its back end).
fn add_directed(
    connectors: &mut Vec<Connector>,
    from: usize,
    from_start: bool,
    dir: i8,
    to: usize,
    weight: f64,
) {
    while connectors.len() <= from.max(to) {
        connectors.push(Connector::default());
    }
    let list = if from_start {
        &mut connectors[from].back_segconns
    } else {
        &mut connectors[from].forward_segconns
    };
    if let Some(pos) = list.iter().position(|(_, n, _)| *n == to) {
        if weight < list[pos].2 {
            list[pos] = (dir, to, weight);
        }
    } else {
        list.push((dir, to, weight));
        list.sort_by_key(|(_, n, _)| *n);
    }
}

/// A Dijkstra queue entry ordered by distance (min-heap via reversed compare).
#[derive(Clone, Copy)]
struct QueueEntry {
    dist: f64,
    node: usize,
    bin: usize,
    /// which end of the segment was entered (+1 / -1, 0 for the root)
    dir: i8,
}

impl PartialEq for QueueEntry {
    fn eq(&self, other: &Self) -> bool {
        self.dist == other.dist && self.node == other.node
    }
}
impl Eq for QueueEntry {}
impl PartialOrd for QueueEntry {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}
impl Ord for QueueEntry {
    fn cmp(&self, other: &Self) -> Ordering {
        other.dist.partial_cmp(&self.dist).unwrap_or(Ordering::Equal).then(other.node.cmp(&self.node))
    }
}

fn edge_weight(connector: &Connector, k: usize, weight: WeightType) -> f64 {
    match weight {
        WeightType::Topological => 1.0,
        WeightType::Metric => connector.ss_weight.max(0.0) as f64,
        WeightType::Angular => connector.weights.get(k).copied().unwrap_or(0.0),
    }
}

fn radius_bin(radii: &[f64], start: usize, dist: f64) -> Option<usize> {
    let mut b = start;
    while b < radii.len() && radii[b] != -1.0 && dist > radii[b] {
        b += 1;
    }
    if b == radii.len() {
        None
    } else {
        Some(b)
    }
}

/// Run a segment analysis. The map must be a segment map built by
/// make_segment_map (or loaded from a segment graph).
pub fn segment_analysis(map: &mut ShapeMap, opts: &SegmentOptions) {
    segment_analysis_with(map, opts, |_, _| {});
}

/// Same as [`segment_analysis`], but reports finished roots for a progress bar.
pub fn segment_analysis_with<F>(map: &mut ShapeMap, opts: &SegmentOptions, progress: F)
where
    F: Fn(usize, usize) + Sync,
{
    let progress = &progress;
    let radii = opts.normalised_radii();
    let n = map.shape_count();
    if n == 0 {
        return;
    }
    let nr = radii.len();
    let keys: Vec<i32> = map.shapes.keys().copied().collect();

    // ---- columns ----------------------------------------------------------
    let mut depth_cols = Vec::with_capacity(nr);
    let mut count_cols = Vec::with_capacity(nr);
    let mut total_cols = Vec::with_capacity(nr);
    let mut choice_cols = Vec::with_capacity(nr);
    let mut integ_cols = Vec::with_capacity(nr);
    // normalised angular choice and integration (NACH / NAIN)
    let mut nach_cols = Vec::with_capacity(nr);
    let mut nain_cols = Vec::with_capacity(nr);
    let count_name = match opts.weight {
        WeightType::Angular => "Node Count",
        _ => "Total Nodes",
    };
    for &radius in &radii {
        let suffix = radius_suffix(opts.weight, radius);
        if opts.choice {
            choice_cols.push(
                map.attributes.insert_or_reset_column(&format!("{}Choice{}", prefix(opts.weight), suffix)),
            );
        }
        depth_cols.push(
            map.attributes
                .insert_or_reset_column(&format!("{}Mean Depth{}", prefix(opts.weight), suffix)),
        );
        count_cols.push(
            map.attributes
                .insert_or_reset_column(&format!("{}{}{}", prefix(opts.weight), count_name, suffix)),
        );
        total_cols.push(
            map.attributes
                .insert_or_reset_column(&format!("{}Total Depth{}", prefix(opts.weight), suffix)),
        );
        if opts.full_output {
            integ_cols.push(
                map.attributes
                    .insert_or_reset_column(&format!("{}Integration [HH]{}", prefix(opts.weight), suffix)),
            );
            nain_cols.push(
                map.attributes
                    .insert_or_reset_column(&format!("{}Integration [NAIN]{}", prefix(opts.weight), suffix)),
            );
        }
        if opts.choice {
            nach_cols.push(
                map.attributes
                    .insert_or_reset_column(&format!("{}Choice [NACH]{}", prefix(opts.weight), suffix)),
            );
        }
    }

    let ShapeMap { attributes, connectors, .. } = map;

    // ---- shortest paths from every root, spread over the cores ------------
    let weight = opts.weight;
    let full_output = opts.full_output;
    let threads = std::thread::available_parallelism()
        .map(|p| p.get())
        .unwrap_or(4)
        .clamp(1, 16)
        .min(n.max(1));

    let want_choice = opts.choice;
    let mut per_root: Vec<(i32, Vec<(usize, f32)>)> = Vec::new();
    let mut choice_parts: Vec<Vec<f64>> = Vec::new();
    std::thread::scope(|scope| {
        let mut handles = Vec::new();
        for thread in 0..threads {
            let connectors = &connectors;
            let keys = &keys;
            let radii = &radii;
            let depth_cols = &depth_cols;
            let count_cols = &count_cols;
            let total_cols = &total_cols;
            let integ_cols = &integ_cols;
            let progress = &progress;
            handles.push(scope.spawn(move || {
                let mut search = Search::new(n, nr);
                let mut out = Vec::new();
                let mut root = thread;
                while root < n {
                    if root % 32 == 0 {
                        progress(root, n);
                    }
                    let values = search.search(
                        root,
                        connectors,
                        radii,
                        weight,
                        full_output,
                        want_choice,
                        depth_cols,
                        count_cols,
                        total_cols,
                        integ_cols,
                    );
                    out.push((keys[root], values));
                    root += threads;
                }
                (out, search.choice)
            }));
        }
        for handle in handles {
            if let Ok((mut part, choice)) = handle.join() {
                per_root.append(&mut part);
                choice_parts.push(choice);
            }
        }
    });
    progress(n, n);

    for (key, values) in per_root.drain(..) {
        for (column, value) in values {
            attributes.set(key, column, Value::Float(value));
        }
    }

    // Every increment above is a whole route, so summing the per-thread
    // accumulators is exact whatever order the threads finished in.
    let mut choice_acc = vec![0.0f64; n * nr];
    for part in &choice_parts {
        for (slot, value) in choice_acc.iter_mut().zip(part.iter()) {
            *slot += *value;
        }
    }

    // ---- choice ------------------------------------------------------------
    if opts.choice {
        for node in 0..n {
            let key = keys[node];
            let mut total_choice = 0.0;
            for r in 0..nr {
                total_choice += choice_acc[node * nr + r];
                let node_count = attributes.get_f64(key, count_cols[r]);
                if node_count > 2.0 {
                    attributes.set(key, choice_cols[r], Value::Float(total_choice as f32));
                } else {
                    attributes.set(key, choice_cols[r], Value::Int(-1));
                }
            }
        }
    }

    write_normalised(
        attributes,
        &keys,
        nr,
        opts.choice,
        opts.full_output,
        &count_cols,
        &total_cols,
        &choice_cols,
        &nain_cols,
        &nach_cols,
    );
}

/// Scratch buffers for one shortest-path search, reused across roots.
struct Search {
    dist: Vec<f64>,
    done: Vec<bool>,
    entry_dir: Vec<i8>,
    node_count: Vec<i64>,
    total_depth: Vec<f64>,
    edges: Vec<(usize, f64, i8)>,
    /// The shortest path tree of the current root.
    parent: Vec<usize>,
    order: Vec<usize>,
    bin_of: Vec<usize>,
    /// Descendants per radius bin while folding the tree back up.
    hist: Vec<i64>,
    /// Choice accumulated over the roots this thread ran, n * nr.
    choice: Vec<f64>,
}

impl Search {
    fn new(n: usize, nr: usize) -> Search {
        Search {
            dist: vec![f64::INFINITY; n],
            done: vec![false; n],
            entry_dir: vec![0i8; n],
            node_count: vec![0i64; nr],
            total_depth: vec![0.0f64; nr],
            edges: Vec::with_capacity(16),
            parent: vec![usize::MAX; n],
            order: Vec::with_capacity(n),
            bin_of: vec![0usize; n],
            hist: vec![0i64; n * nr],
            choice: vec![0.0f64; n * nr],
        }
    }

    /// Dijkstra from `root`, returning the column values for that root.
    #[allow(clippy::too_many_arguments)]
    fn search(
        &mut self,
        root: usize,
        connectors: &[Connector],
        radii: &[f64],
        weight: WeightType,
        full_output: bool,
        want_choice: bool,
        depth_cols: &[usize],
        count_cols: &[usize],
        total_cols: &[usize],
        integ_cols: &[usize],
    ) -> Vec<(usize, f32)> {
        let nr = radii.len();
        self.dist.iter_mut().for_each(|d| *d = f64::INFINITY);
        self.done.iter_mut().for_each(|d| *d = false);
        self.parent.iter_mut().for_each(|p| *p = usize::MAX);
        self.order.clear();
        self.bin_of[root] = 0;
        self.node_count.iter_mut().for_each(|c| *c = 0);
        self.total_depth.iter_mut().for_each(|d| *d = 0.0);

        let mut heap: BinaryHeap<QueueEntry> = BinaryHeap::new();
        self.dist[root] = 0.0;
        heap.push(QueueEntry { dist: 0.0, node: root, bin: 0, dir: 0 });

        while let Some(entry) = heap.pop() {
            let u = entry.node;
            if self.done[u] {
                continue;
            }
            self.done[u] = true;
            let bin = entry.bin;
            self.bin_of[u] = bin;
            self.order.push(u);
            self.node_count[bin] += 1;
            self.total_depth[bin] += entry.dist;

            let conn = &connectors[u];
            self.edges.clear();
            if entry.dir != -1 {
                for &(td, nn, w) in &conn.forward_segconns {
                    self.edges.push((nn, w, td));
                }
            }
            if entry.dir != 1 {
                for &(td, nn, w) in &conn.back_segconns {
                    self.edges.push((nn, w, td));
                }
            }
            if conn.forward_segconns.is_empty() && conn.back_segconns.is_empty() {
                for k in 0..conn.connections.len() {
                    self.edges.push((conn.connections[k], edge_weight(conn, k, weight), 0));
                }
            }
            for &(v, w, ndir) in &self.edges {
                if self.done[v] {
                    continue;
                }
                let w = match weight {
                    WeightType::Angular => w,
                    WeightType::Topological => 1.0,
                    WeightType::Metric => connectors[v].ss_weight as f64,
                };
                let nd = entry.dist + w;
                if nd < self.dist[v] {
                    self.dist[v] = nd;
                    self.parent[v] = u;
                    self.entry_dir[v] = ndir;
                    if let Some(b) = radius_bin(radii, bin, nd) {
                        heap.push(QueueEntry { dist: nd, node: v, bin: b, dir: ndir });
                    }
                }
            }
        }

        // ---- choice: routes through each segment, per radius bin --------
        if want_choice {
            for slot in self.hist.iter_mut() {
                *slot = 0;
            }
            for &u in &self.order {
                self.hist[u * nr + self.bin_of[u]] = 1;
            }
            // children are further away, so walking the visit order backwards
            // means every subtree is complete before it is folded into its parent
            for index in (0..self.order.len()).rev() {
                let u = self.order[index];
                if u == root {
                    continue;
                }
                let parent = self.parent[u];
                if parent == usize::MAX {
                    continue;
                }
                let own_bin = self.bin_of[u];
                for b in 0..nr {
                    let mut count = self.hist[u * nr + b];
                    // a route that ends at u does not pass through it
                    if b == own_bin {
                        count -= 1;
                    }
                    if count > 0 {
                        self.choice[u * nr + b] += count as f64;
                    }
                }
                for b in 0..nr {
                    let add = self.hist[u * nr + b];
                    self.hist[parent * nr + b] += add;
                }
            }
        }

        // the cumulative-radius metrics for this root
        let mut values: Vec<(usize, f32)> = Vec::with_capacity(nr * 4);
        let mut curs_nodes = 0i64;
        let mut curs_total = 0.0;
        for r in 0..nr {
            curs_nodes += self.node_count[r];
            curs_total += self.total_depth[r];
            values.push((count_cols[r], curs_nodes as f32));
            if curs_nodes > 1 {
                let mean_depth = curs_total / (curs_nodes - 1) as f64;
                values.push((depth_cols[r], mean_depth as f32));
                values.push((total_cols[r], curs_total as f32));
                if full_output {
                    if curs_nodes > 2 && mean_depth > 1.0 {
                        let ra = 2.0 * (mean_depth - 1.0) / (curs_nodes - 2) as f64;
                        let rra = ra / crate::analysis::math::dvalue(curs_nodes as f64);
                        values.push((integ_cols[r], (1.0 / rra) as f32));
                    } else {
                        values.push((integ_cols[r], -1.0));
                    }
                }
            } else {
                values.push((depth_cols[r], -1.0));
                values.push((total_cols[r], -1.0));
                if full_output {
                    values.push((integ_cols[r], -1.0));
                }
            }
        }
        values
    }
}

/// Normalise integration and choice after the searches.
///
/// NAIN = 1.2 * TD^-0.53 and NACH = Choice / TD^1.2, the normalised angular
/// integration and choice of the space syntax literature (Hillier / Turner).
/// depthmapX itself does not write these two columns, so they are additions.
fn write_normalised(
    attributes: &mut AttributeTable,
    keys: &[i32],
    nr: usize,
    choice: bool,
    full_output: bool,
    count_cols: &[usize],
    total_cols: &[usize],
    choice_cols: &[usize],
    nain_cols: &[usize],
    nach_cols: &[usize],
) {
    for &key in keys {
        for r in 0..nr {
            let nodes = attributes.get_f64(key, count_cols[r]);
            let total = attributes.get_f64(key, total_cols[r]);
            let usable = nodes > 2.0 && total > 0.0;
            if full_output {
                let value = if usable { (1.2 * total.powf(-0.53)) as f32 } else { -1.0 };
                attributes.set(key, nain_cols[r], Value::Float(value));
            }
            if choice {
                let value = if usable {
                    (attributes.get_f64(key, choice_cols[r]) / total.powf(1.2)) as f32
                } else {
                    -1.0
                };
                attributes.set(key, nach_cols[r], Value::Float(value));
            }
        }
    }
}

/// Convenience wrapper: angular segment analysis (the usual "segment analysis").
pub fn angular_analysis(map: &mut ShapeMap, radii: Vec<f64>, choice: bool) {
    segment_analysis(map, &SegmentOptions { weight: WeightType::Angular, radii, choice, full_output: true });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cross_makes_four_segments_with_correct_turns() {
        let lines = vec![Line::from_xy(0.0, 0.0, 2.0, 0.0), Line::from_xy(1.0, -1.0, 1.0, 1.0)];
        let region = Region::new(Point2f::new(0.0, -1.0), Point2f::new(2.0, 1.0));
        let map = make_segment_map(&lines, region, 0.0);
        assert_eq!(map.shape_count(), 4);
        for i in 0..4 {
            assert_eq!(map.connectivity(i), 3);
        }
        let weights: Vec<f64> = map.connectors[0].weights.clone();
        assert!(weights.contains(&0.0));
        assert_eq!(weights.iter().filter(|w| (**w - 1.0).abs() < 1e-9).count(), 2);
    }

    #[test]
    fn l_shaped_segments_have_one_turn() {
        let lines = vec![Line::from_xy(1.0, 1.0, 1.0, 0.0), Line::from_xy(1.0, 0.0, 2.0, 0.0)];
        let region = Region::new(Point2f::new(1.0, 0.0), Point2f::new(2.0, 1.0));
        let mut map = make_segment_map(&lines, region, 0.0);
        assert_eq!(map.shape_count(), 2);
        assert_eq!(map.connectivity(0), 1);
        assert!((map.connectors[0].weights[0] - 1.0).abs() < 1e-9);

        segment_analysis(&mut map, &SegmentOptions { radii: vec![-1.0], ..Default::default() });
        let md = map.attributes.column_index("Angular Mean Depth").unwrap();
        assert!((map.attributes.get_f64(0, md) - 1.0).abs() < 1e-6);
    }

    #[test]
    fn choice_counts_routes_through_each_segment() {
        // a straight chain of five segments: the number of (origin, target)
        // routes passing through each one is known by hand. Both directions
        // count, because every segment is used as a search origin once, so a
        // route 0->4 and its reverse 4->0 are two routes.
        let mut lines = Vec::new();
        for i in 0..5 {
            lines.push(Line::from_xy(i as f64, 0.0, i as f64 + 1.0, 0.0));
        }
        let region = Region::new(Point2f::new(0.0, 0.0), Point2f::new(5.0, 1.0));
        let mut map = make_segment_map(&lines, region, 0.0);
        assert_eq!(map.shape_count(), 5);

        segment_analysis(
            &mut map,
            &SegmentOptions { weight: WeightType::Angular, radii: vec![-1.0], choice: true, full_output: true },
        );

        let choice_col = map.attributes.column_index("Angular Choice").expect("choice column");
        let values: Vec<f64> = map
            .shapes
            .keys()
            .map(|key| map.attributes.get_f64(*key, choice_col))
            .collect();
        assert_eq!(values, vec![0.0, 6.0, 8.0, 6.0, 0.0], "choice = {:?}", values);

        // a straight chain has zero angular depth, so integration stays at the
        // -1 marker: depth 0 means "not enough turning to measure", as in the
        // reference implementation
        let nain = map.attributes.column_index("Angular Integration [NAIN]").expect("NAIN");
        let middle = *map.shapes.keys().nth(2).unwrap();
        assert_eq!(map.attributes.get_f64(middle, nain), -1.0);
    }

    #[test]
    fn normalised_columns_follow_the_depth() {
        // a three by three grid has real turning, so depth and the normalised
        // columns are all defined
        let mut lines = Vec::new();
        for y in [0.0, 5.0, 10.0] {
            lines.push(Line::from_xy(0.0, y, 10.0, y));
        }
        for x in [0.0, 5.0, 10.0] {
            lines.push(Line::from_xy(x, 0.0, x, 10.0));
        }
        let region = Region::new(Point2f::new(0.0, 0.0), Point2f::new(10.0, 10.0));
        let mut map = make_segment_map(&lines, region, 0.0);
        segment_analysis(
            &mut map,
            &SegmentOptions { weight: WeightType::Angular, radii: vec![-1.0], choice: true, full_output: true },
        );

        let td = map.attributes.column_index("Angular Total Depth").expect("TD");
        let nain = map.attributes.column_index("Angular Integration [NAIN]").expect("NAIN");
        let nach = map.attributes.column_index("Angular Choice [NACH]").expect("NACH");
        let mut usable = 0;
        for key in map.shapes.keys() {
            if map.attributes.get_f64(*key, td) > 0.0 {
                assert!(map.attributes.get_f64(*key, nain) > 0.0, "NAIN has to be positive");
                assert!(map.attributes.get_f64(*key, nach) >= 0.0, "NACH cannot be negative");
                usable += 1;
            }
        }
        assert!(usable > 0, "no segment had a usable depth");
    }

    #[test]
    fn straight_split_has_zero_turn() {
        let lines = vec![
            Line::from_xy(0.0, 0.0, 1.0, 0.0),
            Line::from_xy(1.0, 0.0, 2.0, 0.0),
            Line::from_xy(1.0, 0.0, 1.0, 1.0),
        ];
        let region = Region::new(Point2f::new(0.0, 0.0), Point2f::new(2.0, 1.0));
        let map = make_segment_map(&lines, region, 0.0);
        assert_eq!(map.shape_count(), 3);
        let weights = &map.connectors[0].weights;
        assert!(weights.iter().any(|w| w.abs() < 1e-9));
        assert!(weights.iter().any(|w| (*w - 1.0).abs() < 1e-9));
    }

    #[test]
    fn cross_angular_mean_depth() {
        let lines = vec![Line::from_xy(0.0, 0.0, 10.0, 0.0), Line::from_xy(5.0, -5.0, 5.0, 5.0)];
        let region = Region::new(Point2f::new(0.0, -5.0), Point2f::new(10.0, 5.0));
        let mut map = make_segment_map(&lines, region, 0.0);
        segment_analysis(&mut map, &SegmentOptions { radii: vec![-1.0], ..Default::default() });
        let md = map.attributes.column_index("Angular Mean Depth").unwrap();
        for key in map.shapes.keys() {
            assert!((map.attributes.get_f64(*key, md) - 2.0 / 3.0).abs() < 1e-5);
        }
    }
}
