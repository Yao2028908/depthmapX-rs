//! Axial integration / choice, ported from salalib/axialmodules/axialintegration.cpp.
//!
//! The original performs one progressive breadth-first search per root and
//! snapshots the metrics each time a radius boundary is crossed, so a single
//! traversal serves every radius in the list. All output column names match the
//! C++ implementation exactly so exported tables stay comparable.

use crate::analysis::math::{dvalue, palmtree, pvalue, teklinteg};
use crate::attr::{AttributeTable, Value};
use crate::shape::ShapeMap;

/// Options for an axial analysis (mirrors mgraph440::Options).
#[derive(Clone, Debug)]
pub struct AxialOptions {
    /// Radii, ascending; -1 means "radius n" (whole graph).
    pub radii: Vec<i32>,
    pub choice: bool,
    /// Include derived measures (RA, RRA, Total Depth, RA [Penn]).
    pub full_output: bool,
    /// Legacy minimal column set (no entropy / p-value / Tekl / harmonics).
    pub simple_version: bool,
    /// Include Control and Controllability.
    pub local: bool,
    /// Column used to weight the measures.
    pub weighted_measure_col: Option<String>,
}

impl Default for AxialOptions {
    fn default() -> Self {
        AxialOptions {
            radii: vec![-1],
            choice: false,
            full_output: false,
            simple_version: false,
            local: false,
            weighted_measure_col: None,
        }
    }
}

impl AxialOptions {
    /// Normalise radii: ascending, with -1 ("radius n") last.
    pub fn normalised_radii(&self) -> Vec<i32> {
        let mut radii: Vec<i32> = self.radii.iter().copied().filter(|r| *r >= 0).collect();
        radii.sort_unstable();
        radii.dedup();
        if self.radii.iter().any(|r| *r < 0) || radii.is_empty() {
            radii.push(-1);
        }
        radii
    }
}

/// The depthmapX linear congruential generator (mgraph440 pafmath.cpp).
///
/// Starting from the default seed 1 makes a single analysis reproduce the
/// original Choice results exactly, including its randomised shortest-path tree.
struct PafRand {
    state: u64,
}

impl PafRand {
    fn new() -> Self {
        PafRand { state: 1 }
    }

    fn next(&mut self) -> u32 {
        self.state = 0x71A7FA85u64.wrapping_mul(self.state).wrapping_add(0xF5E958B9);
        ((self.state >> 32) & 0x0FFF_FFFF) as u32
    }
}

fn radius_text(radius: i32) -> String {
    if radius == -1 { String::new() } else { format!(" R{}", radius) }
}

/// All column indices used by the analysis, in radius order.
#[derive(Default)]
struct Cols {
    choice: Vec<usize>,
    n_choice: Vec<usize>,
    w_choice: Vec<usize>,
    nw_choice: Vec<usize>,
    entropy: Vec<usize>,
    integ_dv: Vec<usize>,
    integ_pv: Vec<usize>,
    integ_tk: Vec<usize>,
    intensity: Vec<usize>,
    depth: Vec<usize>,
    count: Vec<usize>,
    rel_entropy: Vec<usize>,
    w_depth: Vec<usize>,
    total_weight: Vec<usize>,
    ra: Vec<usize>,
    rra: Vec<usize>,
    td: Vec<usize>,
    harmonic: Vec<usize>,
    penn: Vec<usize>,
    control: Option<usize>,
    controllability: Option<usize>,
}

fn create_columns(attrs: &mut AttributeTable, opts: &AxialOptions, radii: &[i32], weighted: bool) -> Cols {
    let mut c = Cols::default();
    let wt = opts.weighted_measure_col.clone().unwrap_or_default();
    for &radius in radii {
        let rt = radius_text(radius);
        if opts.choice {
            c.choice.push(attrs.insert_or_reset_column(&format!("Choice{}", rt)));
            c.n_choice.push(attrs.insert_or_reset_column(&format!("Choice [Norm]{}", rt)));
            if weighted {
                c.w_choice.push(attrs.insert_or_reset_column(&format!("Choice [{} Wgt]{}", wt, rt)));
                c.nw_choice.push(attrs.insert_or_reset_column(&format!("Choice [{} Wgt][Norm]{}", wt, rt)));
            }
        }
        if !opts.simple_version {
            c.entropy.push(attrs.insert_or_reset_column(&format!("Entropy{}", rt)));
        }
        c.integ_dv.push(attrs.insert_or_reset_column(&format!("Integration [HH]{}", rt)));
        if !opts.simple_version {
            c.integ_pv.push(attrs.insert_or_reset_column(&format!("Integration [P-value]{}", rt)));
            c.integ_tk.push(attrs.insert_or_reset_column(&format!("Integration [Tekl]{}", rt)));
            c.intensity.push(attrs.insert_or_reset_column(&format!("Intensity{}", rt)));
            c.harmonic.push(attrs.insert_or_reset_column(&format!("Harmonic Mean Depth{}", rt)));
        }
        c.depth.push(attrs.insert_or_reset_column(&format!("Mean Depth{}", rt)));
        c.count.push(attrs.insert_or_reset_column(&format!("Node Count{}", rt)));
        if !opts.simple_version {
            c.rel_entropy.push(attrs.insert_or_reset_column(&format!("Relativised Entropy{}", rt)));
        }
        if weighted {
            c.w_depth.push(attrs.insert_or_reset_column(&format!("Mean Depth [{} Wgt]{}", wt, rt)));
            c.total_weight.push(attrs.insert_or_reset_column(&format!("Total {}{}", wt, rt)));
        }
        if opts.full_output {
            if !opts.simple_version {
                c.penn.push(attrs.insert_or_reset_column(&format!("RA [Penn]{}", rt)));
            }
            c.ra.push(attrs.insert_or_reset_column(&format!("RA{}", rt)));
            if !opts.simple_version {
                c.rra.push(attrs.insert_or_reset_column(&format!("RRA{}", rt)));
            }
            c.td.push(attrs.insert_or_reset_column(&format!("Total Depth{}", rt)));
        }
    }
    if opts.local && !opts.simple_version {
        c.control = Some(attrs.insert_or_reset_column("Control"));
        c.controllability = Some(attrs.insert_or_reset_column("Controllability"));
    }
    c
}

/// Run axial integration over the map. The map must already have connections
/// (call ShapeMap::make_connections first).
pub fn axial_integration(map: &mut ShapeMap, opts: &AxialOptions) {
    axial_integration_with(map, opts, |_, _| {});
}

/// Same as [`axial_integration`], but reports how many roots are finished so
/// a UI can show a progress bar.
pub fn axial_integration_with<F>(map: &mut ShapeMap, opts: &AxialOptions, progress: F)
where
    F: Fn(usize, usize) + Sync,
{
    let progress = &progress;
    let radii = opts.normalised_radii();
    let n = map.shape_count();
    if n == 0 {
        return;
    }
    let weighted = opts.weighted_measure_col.is_some();
    let weights: Vec<f64> = match &opts.weighted_measure_col {
        Some(name) => match map.attributes.column_index(name) {
            Some(col) => map.attributes.rows().map(|r| r.get_f64(col)).collect(),
            None => vec![0.0; n],
        },
        None => Vec::new(),
    };
    let keys: Vec<i32> = map.shapes.keys().copied().collect();
    let cols = create_columns(&mut map.attributes, opts, &radii, weighted);

    let ShapeMap { attributes, connectors, .. } = map;
    let nr = radii.len();

    let mut covered = vec![false; n];
    let mut depthcounts: Vec<i64> = Vec::new();
    let mut current: Vec<(usize, i32)> = Vec::new();
    let mut next: Vec<(usize, i32)> = Vec::new();
    let mut previous: Vec<i32> = vec![-1; n];
    let mut audit_choice = vec![0.0f64; n * nr];
    let mut audit_wchoice = vec![0.0f64; n * nr];
    let mut rng = PafRand::new();

    for root in 0..n {
        if root % 32 == 0 {
            progress(root, n);
        }
        covered.iter_mut().for_each(|c| *c = false);
        depthcounts.clear();
        depthcounts.push(0);
        current.clear();
        current.push((root, -1));
        covered[root] = true;
        previous[root] = -1;

        let mut total_depth: i64 = 0;
        let mut depth: i32 = 1;
        let mut max_depth: i32 = 0;
        let mut node_count: i64 = 1;
        let mut total_weight = if weighted { weights[root] } else { 0.0 };
        let mut w_total_depth = 0.0f64;

        // ---- control / controllability (local measures) -------------------
        if let Some(control_col) = cols.control {
            let mut control = 0.0;
            let mut hood: Vec<usize> = Vec::new();
            for &conn in &connectors[root].connections {
                if !hood.contains(&conn) {
                    hood.push(conn);
                }
                let size = connectors[conn].connections.len();
                for &m in &connectors[conn].connections {
                    if !hood.contains(&m) {
                        hood.push(m);
                    }
                }
                if size > 0 {
                    control += 1.0 / size as f64;
                }
            }
            let key = keys[root];
            let conns = connectors[root].connections.len();
            if conns > 0 {
                attributes.set(key, control_col, Value::Float(control as f32));
                if let Some(cc) = cols.controllability {
                    let value = if hood.len() > 1 { conns as f64 / (hood.len() - 1) as f64 } else { -1.0 };
                    attributes.set(key, cc, Value::Float(value as f32));
                }
            } else {
                attributes.set(key, control_col, Value::Float(-1.0));
                if let Some(cc) = cols.controllability {
                    attributes.set(key, cc, Value::Float(-1.0));
                }
            }
        }

        // ---- progressive BFS, snapshotted at every radius ------------------
        for (r, &radius) in radii.iter().enumerate() {
            loop {
                if current.is_empty() {
                    break;
                }
                // node selection follows the C++ engine: a random element when
                // Choice is on, the last element otherwise
                let pos = if opts.choice { (rng.next() as usize) % current.len() } else { current.len() - 1 };
                let (u, parent_of_u) = current[pos];
                previous[u] = parent_of_u;
                for k in 0..connectors[u].connections.len() {
                    let v = connectors[u].connections[k];
                    if covered[v] {
                        continue;
                    }
                    covered[v] = true;
                    next.push((v, u as i32));
                    if weighted {
                        let w = weights[v];
                        total_weight += w;
                        w_total_depth += depth as f64 * w;
                    }
                    if opts.choice {
                        let mut here = u;
                        while here != root {
                            audit_choice[here * nr + r] += 1.0;
                            if weighted {
                                audit_wchoice[here * nr + r] += weights[v] * weights[root];
                            }
                            let p = previous[here];
                            if p < 0 {
                                break;
                            }
                            here = p as usize;
                        }
                        if weighted {
                            let half = 0.5 * weights[v] * weights[root];
                            audit_wchoice[root * nr + r] += half;
                            audit_wchoice[v * nr + r] += half;
                        }
                    }
                    total_depth += depth as i64;
                    max_depth = depth;
                    node_count += 1;
                    if let Some(last) = depthcounts.last_mut() {
                        *last += 1;
                    }
                }
                current.remove(pos);
                if current.is_empty() {
                    std::mem::swap(&mut current, &mut next);
                    depth += 1;
                    depthcounts.push(0);
                    if radius != -1 && depth > radius {
                        break;
                    }
                }
            }

            // ---- snapshot -------------------------------------------------
            let key = keys[root];
            attributes.set(key, cols.count[r], Value::Float(node_count as f32));
            if weighted {
                attributes.set(key, cols.total_weight[r], Value::Float(total_weight as f32));
            }
            if node_count > 1 {
                let mean_depth = total_depth as f64 / (node_count - 1) as f64;
                attributes.set(key, cols.depth[r], Value::Float(mean_depth as f32));
                if weighted {
                    let wmd = if total_weight > 0.0 { w_total_depth / total_weight } else { 0.0 };
                    attributes.set(key, cols.w_depth[r], Value::Float(wmd as f32));
                }
                if node_count > 2 && mean_depth > 1.0 {
                    let nc = node_count as f64;
                    let ra = 2.0 * (mean_depth - 1.0) / (node_count - 2) as f64;
                    let rra_d = ra / dvalue(nc);
                    let rra_p = ra / pvalue(nc);
                    let integ_tk = teklinteg(nc, total_depth as f64);
                    attributes.set(key, cols.integ_dv[r], Value::Float((1.0 / rra_d) as f32));
                    if !opts.simple_version {
                        attributes.set(key, cols.integ_pv[r], Value::Float((1.0 / rra_p) as f32));
                        if total_depth - node_count + 1 > 1 {
                            attributes.set(key, cols.integ_tk[r], Value::Float(integ_tk as f32));
                        } else {
                            attributes.set(key, cols.integ_tk[r], Value::Float(-1.0));
                        }
                    }
                    if opts.full_output {
                        attributes.set(key, cols.ra[r], Value::Float(ra as f32));
                        if !opts.simple_version {
                            attributes.set(key, cols.rra[r], Value::Float(rra_d as f32));
                        }
                        attributes.set(key, cols.td[r], Value::Float(total_depth as f32));
                        if !opts.simple_version {
                            let dmin = (node_count - 1) as f64;
                            let dmax = palmtree(nc, max_depth as f64);
                            if dmax != dmin {
                                let penn = (dmax - total_depth as f64) / (dmax - dmin);
                                attributes.set(key, cols.penn[r], Value::Float(penn as f32));
                            }
                        }
                    }
                } else {
                    attributes.set(key, cols.integ_dv[r], Value::Float(-1.0));
                    if !opts.simple_version {
                        attributes.set(key, cols.integ_pv[r], Value::Float(-1.0));
                        attributes.set(key, cols.integ_tk[r], Value::Float(-1.0));
                    }
                    if opts.full_output {
                        attributes.set(key, cols.ra[r], Value::Float(-1.0));
                        if !opts.simple_version {
                            attributes.set(key, cols.rra[r], Value::Float(-1.0));
                        }
                        attributes.set(key, cols.td[r], Value::Float(-1.0));
                        if !opts.simple_version {
                            attributes.set(key, cols.penn[r], Value::Float(-1.0));
                        }
                    }
                }

                if !opts.simple_version {
                    let mut entropy = 0.0;
                    let mut rel_entropy = 0.0;
                    let mut factorial = 1.0;
                    let mut harmonic = 0.0;
                    for (k, count) in depthcounts.iter().enumerate() {
                        if *count != 0 {
                            let prob = *count as f64 / node_count as f64;
                            entropy -= prob * prob.log2();
                            factorial *= (k + 1) as f64;
                            let q = mean_depth.powi(k as i32) / factorial * (-mean_depth).exp();
                            rel_entropy += prob * (prob / q).log2();
                            harmonic += 1.0 / *count as f64;
                        }
                    }
                    harmonic = depthcounts.len() as f64 / harmonic;
                    let intensity = if total_depth > node_count {
                        node_count as f64 * entropy / (total_depth - node_count) as f64
                    } else {
                        -1.0
                    };
                    attributes.set(key, cols.entropy[r], Value::Float(entropy as f32));
                    attributes.set(key, cols.rel_entropy[r], Value::Float(rel_entropy as f32));
                    attributes.set(key, cols.intensity[r], Value::Float(intensity as f32));
                    attributes.set(key, cols.harmonic[r], Value::Float(harmonic as f32));
                }
            } else {
                attributes.set(key, cols.depth[r], Value::Float(-1.0));
                attributes.set(key, cols.integ_dv[r], Value::Float(-1.0));
                if !opts.simple_version {
                    attributes.set(key, cols.integ_pv[r], Value::Float(-1.0));
                    attributes.set(key, cols.integ_tk[r], Value::Float(-1.0));
                    attributes.set(key, cols.entropy[r], Value::Float(-1.0));
                    attributes.set(key, cols.rel_entropy[r], Value::Float(-1.0));
                    attributes.set(key, cols.harmonic[r], Value::Float(-1.0));
                }
            }
        }
    }

    // ---- choice columns, accumulated across radii ---------------------------
    if opts.choice {
        for (node, &key) in keys.iter().enumerate() {
            let mut total_choice = 0.0;
            let mut w_total_choice = 0.0;
            for r in 0..nr {
                total_choice += audit_choice[node * nr + r];
                w_total_choice += audit_wchoice[node * nr + r];
                let node_count = attributes.get_f64(key, cols.count[r]);
                let total_weight = if weighted { attributes.get_f64(key, cols.total_weight[r]) } else { 0.0 };
                if node_count > 2.0 {
                    attributes.set(key, cols.choice[r], Value::Float(total_choice as f32));
                    let norm = 2.0 * total_choice / ((node_count - 1.0) * (node_count - 2.0));
                    attributes.set(key, cols.n_choice[r], Value::Float(norm as f32));
                    if weighted {
                        attributes.set(key, cols.w_choice[r], Value::Float(w_total_choice as f32));
                        let nw = if total_weight > 0.0 {
                            2.0 * w_total_choice / (total_weight * total_weight)
                        } else {
                            -1.0
                        };
                        attributes.set(key, cols.nw_choice[r], Value::Float(nw as f32));
                    }
                } else {
                    attributes.set(key, cols.choice[r], Value::Int(-1));
                    attributes.set(key, cols.n_choice[r], Value::Int(-1));
                    if weighted {
                        attributes.set(key, cols.w_choice[r], Value::Int(-1));
                        attributes.set(key, cols.nw_choice[r], Value::Int(-1));
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::Line;

    fn path_graph(n: usize) -> ShapeMap {
        let mut m = ShapeMap::new("path", crate::shape::MapType::Axial);
        for i in 0..n {
            m.make_line_shape(Line::from_xy(i as f64, 0.0, i as f64 + 1.0, 0.0));
        }
        m.make_connections();
        m
    }

    #[test]
    fn endpoint_integration_matches_penn_reference() {
        let mut m = path_graph(5);
        axial_integration(&mut m, &AxialOptions { radii: vec![-1, 1, 2], full_output: true, ..Default::default() });
        let hh = m.attributes.column_index("Integration [HH]").unwrap();
        let ra = m.attributes.column_index("RA").unwrap();
        let penn = m.attributes.column_index("RA [Penn]").unwrap();
        let td = m.attributes.column_index("Total Depth").unwrap();
        let count = m.attributes.column_index("Node Count").unwrap();
        assert_eq!(m.attributes.get_f64(0, count), 5.0);
        assert_eq!(m.attributes.get_f64(0, td), 10.0);
        assert!((m.attributes.get_f64(0, ra) - 1.0).abs() < 1e-6);
        assert!((m.attributes.get_f64(0, hh) - crate::analysis::math::dvalue(5.0)).abs() < 1e-5);
        assert!((m.attributes.get_f64(0, penn) - 0.0).abs() < 1e-6);
        // radius 1 and 2 columns
        let penn1 = m.attributes.column_index("RA [Penn] R1").unwrap();
        let penn2 = m.attributes.column_index("RA [Penn] R2").unwrap();
        assert_eq!(m.attributes.get_f64(0, penn1), -1.0);
        assert!((m.attributes.get_f64(0, penn2) - 0.0).abs() < 1e-6);
        let mid_penn = m.attributes.get_f64(2, penn);
        assert!((mid_penn - 1.0 / 3.0).abs() < 1e-6);
    }

    #[test]
    fn choice_counts_through_routes() {
        let mut m = path_graph(3);
        axial_integration(&mut m, &AxialOptions { radii: vec![-1], choice: true, ..Default::default() });
        let c = m.attributes.column_index("Choice").unwrap();
        // depthmapX counts each direction of the through-route (root 0 and root 2)
        assert_eq!(m.attributes.get_f64(1, c), 2.0);
        assert_eq!(m.attributes.get_f64(0, c), 0.0);
        assert_eq!(m.attributes.get_f64(2, c), 0.0);
    }
}
