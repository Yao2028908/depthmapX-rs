//! Normalisation formulae used by every depthmapX analysis.
//!
//! Ported from mgraph440/pafmath.h.

/// Hillier-Hanson dvalue (Kruger 1989, see Teklenburg et al).
pub fn dvalue(k: f64) -> f64 {
    2.0 * (k * (((k + 2.0) / 3.0).log2() - 1.0) + 1.0) / ((k - 1.0) * (k - 2.0))
}

/// Hillier-Hanson pvalue.
pub fn pvalue(k: f64) -> f64 {
    2.0 * (k - k.log2() - 1.0) / ((k - 1.0) * (k - 2.0))
}

/// Teklenburg integration (correction by Ulrich Thaler, 31.01.11).
pub fn teklinteg(node_count: f64, total_depth: f64) -> f64 {
    (0.5 * (node_count - 2.0)).ln() / (total_depth - node_count + 1.0).ln()
}

/// Maximum total depth for a rooted graph with n nodes and maximum shortest
/// path depth r. A radius above n - 1 saturates at the path-graph maximum.
pub fn palmtree(n: f64, r: f64) -> f64 {
    if n <= 1.0 || r <= 0.0 {
        return 0.0;
    }
    let radius = if r < n - 1.0 { r } else { n - 1.0 };
    radius * (n - 0.5 * (radius + 1.0))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn palmtree_is_path_graph_total_depth() {
        // 5 nodes, radius 4: 4*(5 - 2.5) = 10
        assert!((palmtree(5.0, 4.0) - 10.0).abs() < 1e-12);
        assert!((palmtree(5.0, 2.0) - 7.0).abs() < 1e-12);
        assert_eq!(palmtree(1.0, 1.0), 0.0);
    }

    #[test]
    fn dvalue_matches_depthmap_manual() {
        // dvalue(3) = 2*(3*(log2(5/3)-1)+1)/((2)(1))
        let expected = 2.0 * (3.0 * ((5.0f64 / 3.0).log2() - 1.0) + 1.0) / 2.0;
        assert!((dvalue(3.0) - expected).abs() < 1e-12);
    }
}
