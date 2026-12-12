//! dmx - the depthmapX Rust command line tool.
//!
//! Subcommands mirror the analysis modes of depthmapXcli but take a cleaner
//! argument layout. Input format is detected from the extension:
//! .dxf (drawing), .shp (shapefile), .geojson/.json (GeoJSON),
//! .csv/.tsv/.txt (line table) and .graph (native container).

use std::collections::HashMap;
use std::process::ExitCode;

use dmx_core::analysis::axial::{axial_integration, AxialOptions};
use dmx_core::analysis::isovist::Isovist;
use dmx_core::analysis::segment::{make_segment_map, segment_analysis, SegmentOptions, WeightType};
use dmx_core::analysis::vga::{vga_analysis, VgaMode, VgaOptions};
use dmx_core::attr::format_float;
use dmx_core::units::{format_area, format_length, Scale, Unit};
use dmx_core::geom::{Line, Point2f, Region};
use dmx_core::pointmap::PointMap;
use dmx_core::shape::{MapType, ShapeMap};
use dmx_io::csv::{read_lines_csv, write_pointmap_csv, write_shape_map_csv, Delimiter};
use dmx_io::dxf::read_dxf;
use dmx_io::graphfile::{read_graph, write_graph, GraphDocument};

const USAGE: &str = "\
dmx - depthmapX spatial network analysis (pure Rust)

USAGE:
  dmx info <input>
  dmx axial <input> [options]
  dmx segment <input> [options]
  dmx vga <input.dxf> [options]
  dmx isovist <input> --point X,Y [options]
  dmx convert <input.dxf> --to axial|segment [options]

INPUT:
  .graph  .dxf  .shp  .geojson/.json  .csv/.tsv/.txt

COMMON OPTIONS:
  -o, --output FILE      output table (CSV unless the name ends in .tsv)
  -q, --quiet            suppress progress messages
      --unit UNIT        drawing unit of the file: mm | cm | m | km | in | ft
                         (default m, i.e. the file is already in metres)

UNITS:
  Every length is given in metres and printed in metres, square metres or
  hectares. A suffix overrides the unit: --grid 500mm, --radius 2km,
  --radii 1.5ft. The suffix u keeps raw drawing units: --grid 1u.
  Positions (--point, --seed, --region) address coordinates that already
  exist in the file, so a bare number there is a drawing unit; add a suffix
  to write them in metres instead.

AXIAL OPTIONS:
  -r, --radii LIST       comma separated, e.g. 3,5,n   (default n)
      --choice           compute Choice
      --full             include RA / RRA / Total Depth / RA [Penn]
      --simple           legacy minimal column set
      --local            include Control / Controllability
      --weighted COL     weight the measures by an attribute column

SEGMENT OPTIONS:
      --angular | --topological | --metric   weight type (default angular)
  -r, --radii LIST       comma separated; angular values are 90-degree units
      --degrees          angular radii are given in degrees
      --choice           compute Choice

VGA OPTIONS:
      --grid SIZE        grid spacing, e.g. 1, 500mm (default: extent / 100)
      --mode MODE        visual | local | metric   (default visual)
      --radius N         analysis radius, e.g. 40, 25m (n for the whole graph)
      --region X0,Y0,X1,Y1  restrict the grid to this rectangle
      --layer NAME       DXF layer to use

ISOVIST OPTIONS:
      --point X,Y        isovist origin (required)

GENERAL:
  -h, --help             show this help
  -v, --version          show the version
";

#[derive(Default)]
struct Args {
    command: String,
    input: String,
    values: HashMap<String, String>,
    flags: Vec<String>,
}

impl Args {
    fn flag(&self, name: &str) -> bool {
        self.flags.iter().any(|f| f == name)
    }
    fn value(&self, name: &str) -> Option<&str> {
        self.values.get(name).map(|s| s.as_str())
    }
}

fn parse_args() -> std::result::Result<Args, String> {
    let argv: Vec<String> = std::env::args().skip(1).collect();
    let mut args = Args::default();
    let mut positional = Vec::new();
    let mut i = 0;
    while i < argv.len() {
        let a = &argv[i];
        if a == "-h" || a == "--help" {
            print!("{}", USAGE);
            std::process::exit(0);
        }
        if a == "-v" || a == "--version" {
            println!("dmx {}", dmx_core::VERSION);
            std::process::exit(0);
        }
        if a.starts_with("--") {
            let (key, inline) = match a.split_once('=') {
                Some((k, v)) => (k.to_string(), Some(v.to_string())),
                None => (a.clone(), None),
            };
            let takes_value = matches!(
                key.as_str(),
                "--output" | "--radii" | "--weighted" | "--grid" | "--mode" | "--radius" | "--layer" | "--point"
                    | "--seed" | "--to" | "--unit" | "--region"
            );
            if takes_value {
                match inline {
                    Some(v) => {
                        args.values.insert(key, v);
                    }
                    None => {
                        if i + 1 >= argv.len() {
                            return Err(format!("{} requires a value", key));
                        }
                        i += 1;
                        args.values.insert(key, argv[i].clone());
                    }
                }
            } else {
                args.flags.push(key);
            }
        } else if a == "-o" {
            if i + 1 >= argv.len() {
                return Err("-o requires a file name".into());
            }
            i += 1;
            args.values.insert("--output".into(), argv[i].clone());
        } else if a == "-r" {
            if i + 1 >= argv.len() {
                return Err("-r requires a radius list".into());
            }
            i += 1;
            args.values.insert("--radii".into(), argv[i].clone());
        } else if a == "-q" {
            args.flags.push("--quiet".into());
        } else {
            positional.push(a.clone());
        }
        i += 1;
    }
    if positional.is_empty() {
        return Err("no command given".into());
    }
    args.command = positional[0].clone();
    if positional.len() > 1 {
        args.input = positional[1].clone();
    }
    Ok(args)
}

/// Parse a radius list.
///
/// `lengths` is `Some` for analyses whose radius is a physical distance: the
/// values are then metres (or carry a suffix) and come back as drawing units.
fn parse_radii(
    text: Option<&str>,
    default: f64,
    lengths: Option<Scale>,
) -> std::result::Result<Vec<f64>, String> {
    let text = match text {
        Some(t) => t,
        None => return Ok(vec![default]),
    };
    let mut radii = Vec::new();
    for part in text.split(',') {
        let p = part.trim();
        if p.is_empty() {
            continue;
        }
        if p.eq_ignore_ascii_case("n") {
            radii.push(-1.0);
        } else {
            radii.push(match lengths {
                Some(scale) => scale.parse_length(p).map_err(|e| format!("bad radius {}: {}", p, e))?,
                None => p.parse::<f64>().map_err(|_| format!("bad radius: {}", p))?,
            });
        }
    }
    if radii.is_empty() {
        radii.push(default);
    }
    Ok(radii)
}

/// Drawing unit of the file, `m` when nothing is given.
fn scale_of(args: &Args) -> std::result::Result<Scale, String> {
    match args.value("--unit") {
        Some(text) => Unit::parse(text)
            .map(Scale::new)
            .ok_or_else(|| format!("unknown --unit {}: use mm, cm, m, km, in or ft", text)),
        None => Ok(Scale::metre()),
    }
}

/// A position addresses existing geometry, so a bare number is a drawing
/// coordinate and a suffixed one is a metric length to convert.
fn parse_coordinate(scale: Scale, text: &str) -> std::result::Result<f64, String> {
    let t = text.trim();
    if let Ok(v) = t.parse::<f64>() {
        return Ok(v);
    }
    scale.parse_length(t)
}

fn lines_of(map: &ShapeMap) -> Vec<Line> {
    map.shapes.values().filter(|s| s.is_line()).map(|s| s.get_line()).collect()
}

fn load_lines(path: &str) -> std::result::Result<ShapeMap, String> {
    let lower = path.to_ascii_lowercase();
    if lower.ends_with(".dxf") {
        let drawing = read_dxf(path).map_err(|e| e.to_string())?;
        Ok(drawing.to_shape_map(None))
    } else if lower.ends_with(".graph") {
        let doc = read_graph(path).map_err(|e| e.to_string())?;
        if let Some(g) = doc.shape_graphs.into_iter().next() {
            Ok(g)
        } else {
            let mut map = ShapeMap::new("drawing", MapType::Drawing);
            for lines in doc.drawing_layers.values() {
                for l in lines {
                    map.make_line_shape(*l);
                }
            }
            Ok(map)
        }
    } else if dmx_io::is_gis_path(path) {
        let lines = dmx_io::read_gis_lines(path)?;
        let mut map = ShapeMap::new("gis", MapType::Drawing);
        for line in lines {
            map.make_line_shape(line);
        }
        Ok(map)
    } else {
        read_lines_csv(path, MapType::Drawing).map_err(|e| e.to_string())
    }
}

fn delimiter_for(output: &str) -> Delimiter {
    if output.to_ascii_lowercase().ends_with(".tsv") {
        Delimiter::Tab
    } else {
        Delimiter::Comma
    }
}

fn write_map(map: &ShapeMap, output: Option<&str>, input: &str) -> std::result::Result<(), String> {
    let out = output.map(|s| s.to_string()).unwrap_or_else(|| format!("{}.out.csv", input));
    write_shape_map_csv(map, &out, delimiter_for(&out)).map_err(|e| e.to_string())?;
    println!("wrote {}", out);
    Ok(())
}

fn cmd_axial(args: &Args) -> std::result::Result<(), String> {
    let mut map = load_lines(&args.input)?;
    if map.shape_count() == 0 {
        return Err("no lines found in the input".into());
    }
    if !args.flag("--quiet") {
        println!("axial map: {} lines", map.shape_count());
    }
    map.make_connections();
    let radii: Vec<i32> = parse_radii(args.value("--radii"), -1.0, None)?
        .into_iter()
        .map(|r| if r < 0.0 { -1 } else { r as i32 })
        .collect();
    let opts = AxialOptions {
        radii,
        choice: args.flag("--choice"),
        full_output: args.flag("--full"),
        simple_version: args.flag("--simple"),
        local: args.flag("--local") || !args.flag("--simple"),
        weighted_measure_col: args.value("--weighted").map(|s| s.to_string()),
    };
    axial_integration(&mut map, &opts);
    write_map(&map, args.value("--output"), &args.input)
}

fn cmd_segment(args: &Args) -> std::result::Result<(), String> {
    let source = load_lines(&args.input)?;
    let lines = lines_of(&source);
    if lines.is_empty() {
        return Err("no lines found in the input".into());
    }
    let region = source.region;
    let weight = if args.flag("--topological") {
        WeightType::Topological
    } else if args.flag("--metric") {
        WeightType::Metric
    } else {
        WeightType::Angular
    };
    let scale = scale_of(args)?;
    // a metric analysis takes its radii as distances, the other two as steps
    let radii_scale = if weight == WeightType::Metric { Some(scale) } else { None };
    let mut radii = parse_radii(args.value("--radii"), -1.0, radii_scale)?;
    if weight == WeightType::Angular && args.flag("--degrees") {
        for r in radii.iter_mut() {
            if *r > 0.0 {
                *r /= 90.0;
            }
        }
    }
    let mut map = make_segment_map(&lines, region, 0.0);
    // copy segment lengths into the connector weights for metric analysis
    for i in 0..map.connectors.len() {
        let len = map.shape(map.ref_at_index(i).unwrap()).map(|s| s.get_length()).unwrap_or(0.0);
        map.connectors[i].ss_weight = len as f32;
    }
    if !args.flag("--quiet") {
        println!("segment map: {} segments from {} lines", map.shape_count(), lines.len());
    }
    let opts = SegmentOptions {
        weight,
        radii,
        choice: args.flag("--choice"),
        full_output: true,
    };
    segment_analysis(&mut map, &opts);
    write_map(&map, args.value("--output"), &args.input)
}

fn cmd_vga(args: &Args) -> std::result::Result<(), String> {
    let lower = args.input.to_ascii_lowercase();
    let lines = if lower.ends_with(".dxf") {
        let drawing = read_dxf(&args.input).map_err(|e| e.to_string())?;
        drawing.lines(args.value("--layer"))
    } else {
        lines_of(&load_lines(&args.input)?)
    };
    if lines.is_empty() {
        return Err("no lines found in the drawing".into());
    }
    let mut region = Region::default();
    let mut first = true;
    for l in &lines {
        if first {
            region = l.region();
            first = false;
        } else {
            region = region.union(&l.region());
        }
    }
    let scale = scale_of(args)?;
    if !args.flag("--quiet") {
        println!(
            "drawing unit: {} (1 unit = {} m)",
            scale.unit.label(),
            format_float(scale.metres_per_unit())
        );
    }
    // 0.1 m is the finest grid the tools accept
    let min_grid = scale.from_metres(0.1);
    let spacing = match args.value("--grid") {
        Some(v) => scale.parse_length(v).map_err(|e| format!("--grid: {}", e))?,
        None => {
            let extent = region.width().max(region.height());
            (extent / 100.0).max(min_grid)
        }
    };
    if spacing < min_grid {
        return Err(format!(
            "--grid is at least 0.1 m, got {}",
            format_length(scale.to_metres(spacing))
        ));
    }
    // an explicit region limits the grid to the area the user selected
    let grid_region = match args.value("--region") {
        Some(text) => {
            let parts: Vec<&str> = text.split(',').map(|s| s.trim()).collect();
            if parts.len() != 4 {
                return Err("--region must be X0,Y0,X1,Y1".into());
            }
            let x0 = parse_coordinate(scale, parts[0])?;
            let y0 = parse_coordinate(scale, parts[1])?;
            let x1 = parse_coordinate(scale, parts[2])?;
            let y1 = parse_coordinate(scale, parts[3])?;
            let r = Region::spanning(Point2f::new(x0, y0), Point2f::new(x1, y1));
            if r.empty() {
                return Err("--region has zero width or height".into());
            }
            if !region.intersects(&r, 0.0) {
                return Err("--region does not overlap the drawing".into());
            }
            r
        }
        None => region,
    };
    let mut map = PointMap::new(grid_region, spacing, Point2f::default());
    map.set_blockers(lines);
    match args.value("--seed") {
        Some(text) => {
            let (x, y) = text.split_once(',').ok_or("--seed must be X,Y")?;
            let seed = Point2f::new(parse_coordinate(scale, x)?, parse_coordinate(scale, y)?);
            if !map.make_points_from_seed(seed) {
                map.make_points();
            }
        }
        // default: fill the largest open region, so building interiors stay empty
        None => {
            map.make_points_largest();
        }
    }
    if map.filled_count() == 0 {
        return Err("the grid has no filled points (check the drawing extent)".into());
    }
    if !args.flag("--quiet") {
        println!(
            "vga grid: {} x {} ({} points, spacing {} = {} {})",
            map.cols,
            map.rows,
            map.filled_count(),
            format_length(scale.to_metres(spacing)),
            format_float(spacing),
            scale.unit.label()
        );
    }
    let radius = args.value("--radius").unwrap_or("n");
    let mode_text = args.value("--mode").unwrap_or("visual");
    let mode = match mode_text {
        "local" => VgaMode::VisualLocal,
        // a metric radius is a distance; a visual radius is a step count
        "metric" => VgaMode::Metric {
            radius: if radius.eq_ignore_ascii_case("n") {
                -1.0
            } else {
                scale.parse_length(radius).map_err(|e| format!("--radius: {}", e))?
            },
        },
        _ => VgaMode::VisualGlobal {
            radius: if radius.eq_ignore_ascii_case("n") {
                -1
            } else {
                radius.parse().map_err(|_| "bad --radius: a visual radius counts grid steps")?
            },
        },
    };
    vga_analysis(&mut map, &VgaOptions { mode, simple_version: false });
    let out = args
        .value("--output")
        .map(|s| s.to_string())
        .unwrap_or_else(|| format!("{}.out.csv", args.input));
    write_pointmap_csv(&map, &out, delimiter_for(&out)).map_err(|e| e.to_string())?;
    println!("wrote {}", out);
    Ok(())
}

/// Dump the segment graph (segments with their weighted neighbours) for
/// regression comparisons against the C++ engine.
fn cmd_segment_dump(args: &Args) -> std::result::Result<(), String> {
    let source = load_lines(&args.input)?;
    let lines = lines_of(&source);
    let map = make_segment_map(&lines, source.region, 0.0);
    let out = args
        .value("--output")
        .map(|s| s.to_string())
        .unwrap_or_else(|| format!("{}.segdump.csv", args.input));
    use std::io::Write;
    let mut f = std::fs::File::create(&out).map_err(|e| e.to_string())?;
    writeln!(f, "seg,axial,x1,y1,x2,y2,fwd,bwd").map_err(|e| e.to_string())?;
    for (i, (key, shape)) in map.shapes.iter().enumerate() {
        let l = shape.get_line();
        let conn = &map.connectors[i];
        let mut fwd = String::new();
        for (d, n, w) in &conn.forward_segconns {
            fwd.push_str(&format!("{}@{}:{:.6};", d, n, w));
        }
        let mut bwd = String::new();
        for (d, n, w) in &conn.back_segconns {
            bwd.push_str(&format!("{}@{}:{:.6};", d, n, w));
        }
        writeln!(
            f,
            "{},{},{},{},{},{},\"{}\",\"{}\"",
            i,
            map.attributes.get_f64(*key, 0) as i64,
            l.a.x, l.a.y, l.b.x, l.b.y,
            fwd, bwd
        )
        .map_err(|e| e.to_string())?;
    }
    println!("wrote {}", out);
    Ok(())
}

fn cmd_isovist(args: &Args) -> std::result::Result<(), String> {
    let source = load_lines(&args.input)?;
    let lines = lines_of(&source);
    let point_text = args.value("--point").ok_or("--point X,Y is required")?;
    let (x, y) = point_text.split_once(',').ok_or("--point must be X,Y")?;
    let scale = scale_of(args)?;
    let centre = Point2f::new(parse_coordinate(scale, x)?, parse_coordinate(scale, y)?);
    let iso = Isovist::new(centre, &lines, source.region, 0.0, 0.0);
    // report in metric units; compactness and the drift angle are ratios
    let k = scale.metres_per_unit();
    println!("Isovist Area: {}", format_area(iso.area * k * k));
    println!("Isovist Perimeter: {}", format_length(iso.perimeter * k));
    println!("Isovist Occlusivity: {}", format_length(iso.occluded_perimeter * k));
    println!("Isovist Compactness: {}", format_float(iso.compactness));
    println!("Isovist Min Radial: {}", format_length(iso.min_radial * k));
    println!("Isovist Max Radial: {}", format_length(iso.max_radial * k));
    println!("Isovist Drift Magnitude: {}", format_length(iso.drift_magnitude * k));
    println!("Isovist Drift Angle: {}", format_float(iso.drift_angle));
    if let Some(out) = args.value("--output") {
        let mut map = ShapeMap::new("isovist", MapType::Data);
        map.make_poly_shape(iso.polygon.clone(), false);
        write_shape_map_csv(&map, out, delimiter_for(out)).map_err(|e| e.to_string())?;
        println!("wrote {}", out);
    }
    Ok(())
}

fn cmd_convert(args: &Args) -> std::result::Result<(), String> {
    let drawing = read_dxf(&args.input).map_err(|e| e.to_string())?;
    let layer = args.value("--layer");
    let lines = drawing.lines(layer);
    if lines.is_empty() {
        return Err("no lines found in the drawing".into());
    }
    let to = args.value("--to").unwrap_or("axial");
    let out = args.value("--output").map(|s| s.to_string()).unwrap_or_else(|| {
        if to == "graph" {
            format!("{}.graph", args.input)
        } else {
            format!("{}.{}.csv", args.input, to)
        }
    });
    match to {
        "axial" | "drawing" => {
            let map = drawing.to_shape_map(layer);
            write_shape_map_csv(&map, &out, delimiter_for(&out)).map_err(|e| e.to_string())?;
        }
        "segment" => {
            let mut region = Region::default();
            let mut first = true;
            for l in &lines {
                if first {
                    region = l.region();
                    first = false;
                } else {
                    region = region.union(&l.region());
                }
            }
            let map = make_segment_map(&lines, region, 0.0);
            write_shape_map_csv(&map, &out, delimiter_for(&out)).map_err(|e| e.to_string())?;
        }
        "graph" => {
            let mut doc = GraphDocument { version: 440, ..Default::default() };
            doc.properties.insert("program".into(), "depthmapX-rs".into());
            for (name, layer) in &drawing.layers {
                doc.drawing_layers.insert(name.clone(), layer.lines.clone());
            }
            doc.shape_graphs.push(drawing.to_shape_map(layer));
            write_graph(&out, &doc).map_err(|e| e.to_string())?;
        }
        other => return Err(format!("unknown conversion target: {}", other)),
    }
    println!("wrote {}", out);
    Ok(())
}

fn cmd_info(args: &Args) -> std::result::Result<(), String> {
    let lower = args.input.to_ascii_lowercase();
    if lower.ends_with(".dxf") {
        let drawing = read_dxf(&args.input).map_err(|e| e.to_string())?;
        println!("DXF drawing: {}", args.input);
        for (name, layer) in &drawing.layers {
            println!("  layer {:16} {} lines, {} points", name, layer.lines.len(), layer.points.len());
        }
    } else if lower.ends_with(".graph") {
        let doc = read_graph(&args.input).map_err(|e| e.to_string())?;
        println!("depthmapX graph: {} (version {})", args.input, doc.version);
        for (k, v) in &doc.properties {
            if !v.is_empty() {
                println!("  {}: {}", k, v);
            }
        }
        for g in &doc.shape_graphs {
            println!("  shape graph {:?}: {} shapes", g.name, g.shape_count());
        }
        for (name, lines) in &doc.drawing_layers {
            println!("  drawing layer {}: {} lines", name, lines.len());
        }
        // where the unit comes from, and what the geometry suggests
        let (declared, why) = dmx_io::detect_units(&args.input);
        match declared {
            Some(unit) => println!("  unit: {} ({})", unit.label(), why),
            None => println!("  unit: not declared ({})", why),
        }
        let mut extent: f64 = 0.0;
        let mut lengths: Vec<f64> = Vec::new();
        for graph in &doc.shape_graphs {
            extent = extent.max(graph.region.width().max(graph.region.height()));
            for shape in graph.shapes.values() {
                if shape.is_line() {
                    let line = shape.get_line();
                    lengths.push(line.a.dist(&line.b));
                }
            }
        }
        for lines in doc.drawing_layers.values() {
            for line in lines {
                extent = extent.max(line.region().width().max(line.region().height()));
                lengths.push(line.a.dist(&line.b));
            }
        }
        if extent > 0.0 {
            let typical = dmx_core::units::percentile_length(&lengths, 0.9);
            let unit = dmx_core::units::guess_unit(extent, typical);
            println!(
                "  extent {:.1} drawing units, typical line {:.1} -> suggested unit: {}",
                extent,
                typical,
                unit.label()
            );
        }
    } else if dmx_io::is_gis_path(&args.input) {
        let lines = dmx_io::read_gis_lines(&args.input)?;
        println!("GIS file: {}", args.input);
        println!("  wall segments: {}", lines.len());
    } else {
        let map = load_lines(&args.input)?;
        println!("line table: {} ({} lines)", args.input, map.shape_count());
        for c in map.attributes.columns() {
            println!("  column {}", c.name);
        }
    }
    Ok(())
}

fn main() -> ExitCode {
    let args = match parse_args() {
        Ok(a) => a,
        Err(e) => {
            eprintln!("error: {}\n\n{}", e, USAGE);
            return ExitCode::from(2);
        }
    };
    if args.input.is_empty() {
        eprintln!("error: no input file\n\n{}", USAGE);
        return ExitCode::from(2);
    }
    let result = match args.command.as_str() {
        "info" => cmd_info(&args),
        "axial" => cmd_axial(&args),
        "segment" => cmd_segment(&args),
        "vga" => cmd_vga(&args),
        "isovist" => cmd_isovist(&args),
        "segment-dump" => cmd_segment_dump(&args),
        "convert" => cmd_convert(&args),
        other => Err(format!("unknown command: {}", other)),
    };
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("error: {}", e);
            ExitCode::FAILURE
        }
    }
}
