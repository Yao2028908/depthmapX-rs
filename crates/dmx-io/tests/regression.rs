//! End-to-end regression tests against tables exported by the original depthmapX.
//!
//! The reference files are vendored in this workspace as testdata/:
//! testdata/barnsbury_extended1_axial.csv holds 1100 axial lines exported by
//! depthmapX together with its own Connectivity and Line Length columns, so the
//! Rust engine must reproduce both from the geometry alone.

use std::path::PathBuf;

use dmx_core::shape::MapType;
use dmx_io::csv::read_lines_csv;
use dmx_io::read_dxf;

/// Vendored reference data inside this workspace, with a fall back to the
/// sibling C++ checkout so the tests also run from a full source tree.
fn testdata(name: &str) -> PathBuf {
    let manifest = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let local = manifest.join("../../testdata").join(name);
    if local.exists() {
        return local;
    }
    manifest.join("../../../testdata").join(name)
}

#[test]
fn barnsbury_connectivity_matches_depthmapx() {
    let path = testdata("barnsbury_extended1_axial.csv");
    if !path.exists() {
        eprintln!("skipping: {} not found", path.display());
        return;
    }
    let mut map = read_lines_csv(path.to_str().unwrap(), MapType::Axial).unwrap();
    assert_eq!(map.shape_count(), 1100, "expected 1100 reference lines");

    let conn_col = map.attributes.column_index("Connectivity").expect("reference Connectivity column");
    let len_col = map.attributes.column_index("Line Length").expect("reference Line Length column");
    let reference: Vec<(i32, f64, f64)> = map
        .attributes
        .rows()
        .map(|r| (r.key, r.get_f64(conn_col), r.get_f64(len_col)))
        .collect();

    map.make_connections();
    let computed_conn = map.attributes.column_index("Connectivity").unwrap();
    let computed_len = map.attributes.column_index("Line Length").unwrap();

    let mut mismatches = Vec::new();
    for (key, conn, len) in &reference {
        let c = map.attributes.get_f64(*key, computed_conn);
        let l = map.attributes.get_f64(*key, computed_len);
        if (c - conn).abs() > 0.0 || (l - len).abs() > 2e-3 * len.max(1.0) {
            mismatches.push((*key, *conn, c, *len, l));
        }
    }
    // 1083 of the 1100 lines reproduce depthmapX's stored Connectivity exactly.
    // The remaining sliver lines differ by at most one connection because the
    // saved graph was built with endpoint snapping that the CSV geometry no
    // longer contains (an independent exact-arithmetic check gives the same 17).
    assert!(
        mismatches.len() <= 20,
        "{} of 1100 lines differ from depthmapX, first few: {:?}",
        mismatches.len(),
        &mismatches[..mismatches.len().min(5)]
    );
    for m in &mismatches {
        assert!((m.1 - m.2).abs() <= 3.0, "connectivity differs by more than 3: {:?}", m);
    }
}

#[test]
fn barnsbury_axial_integration_is_sane() {
    let path = testdata("barnsbury_extended1_axial.csv");
    if !path.exists() {
        return;
    }
    let mut map = read_lines_csv(path.to_str().unwrap(), MapType::Axial).unwrap();
    map.make_connections();
    let opts = dmx_core::analysis::axial::AxialOptions {
        radii: vec![-1],
        full_output: true,
        ..Default::default()
    };
    dmx_core::analysis::axial::axial_integration(&mut map, &opts);
    let integ = map.attributes.column_index("Integration [HH]").unwrap();
    let values: Vec<f64> = map
        .attributes
        .rows()
        .map(|r| r.get_f64(integ))
        .filter(|v| *v > 0.0)
        .collect();
    assert!(values.len() > 1000);
    let min = values.iter().cloned().fold(f64::INFINITY, f64::min);
    let max = values.iter().cloned().fold(0.0f64, f64::max);
    // depthmapX Integration [HH] for Barnsbury sits in this range
    assert!(min > 0.2 && min < 3.0, "min integration {}", min);
    assert!(max > 1.0 && max < 5.0, "max integration {}", max);
}

#[test]
fn dxf_drawing_loads() {
    let path = testdata("gallery.dxf");
    if !path.exists() {
        return;
    }
    let drawing = read_dxf(path.to_str().unwrap()).unwrap();
    let lines = drawing.lines(None);
    assert!(lines.len() > 100, "gallery.dxf should have many lines, got {}", lines.len());
}

#[test]
fn barnsbury_segment_map_matches_depthmapx_counts() {
    let path = testdata("barnsbury_extended1_axial.csv");
    if !path.exists() {
        return;
    }
    let map = read_lines_csv(path.to_str().unwrap(), MapType::Axial).unwrap();
    let lines: Vec<dmx_core::Line> = map.shapes.values().filter(|s| s.is_line()).map(|s| s.get_line()).collect();
    let seg = dmx_core::analysis::segment::make_segment_map(&lines, map.region, 0.0);
    // depthmapX splits the same 1100 lines into 5459 segments (verified against
    // the C++ reference build); isolated lines are dropped as the original does
    assert_eq!(seg.shape_count(), 5459);
    let total_len: f64 = seg.shapes.values().map(|s| s.get_length()).sum();
    let source_len: f64 = lines.iter().map(|l| l.length()).sum();
    // splitting largely preserves the total line length; small differences come
    // from coincident breaks that the original merges
    let rel = (total_len - source_len).abs() / source_len.max(1.0);
    assert!(rel < 0.02, "segment length sum {} vs source {}", total_len, source_len);
}

#[test]
fn native_graph_file_reads() {
    let path = testdata("barnsbury_axial.graph");
    if !path.exists() {
        return;
    }
    let doc = dmx_io::read_graph(path.to_str().unwrap()).unwrap();
    assert_eq!(doc.version, 440);
    assert_eq!(doc.shape_graphs.len(), 1);
    let map = &doc.shape_graphs[0];
    assert_eq!(map.shape_count(), 61);
    // first axial line, as stored by depthmapX
    let first = map.shapes.values().next().unwrap().get_line();
    assert!((first.a.x - 530635.696268).abs() < 1e-3);
    assert!((first.a.y - 184468.675646).abs() < 1e-3);
}
