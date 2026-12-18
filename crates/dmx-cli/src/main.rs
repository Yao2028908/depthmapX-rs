//! dmx - the depthmapX Rust command line tool.
//!
//! Subcommands mirror the analysis modes of depthmapXcli but take a cleaner
//! argument layout. Input format is detected from the extension:
//! .dxf (drawing), .shp (shapefile), .geojson/.json (GeoJSON),
//! .csv/.tsv/.txt (line table) and .graph (native container).

use std::collections::HashMap;
use std::io::{BufRead, BufReader, Write};
use std::process::ExitCode;
use std::time::Instant;

use dmx_core::analysis::axial::{axial_integration, AxialOptions};
use dmx_core::analysis::isovist::Isovist;
use dmx_core::analysis::segment::{make_segment_map, segment_analysis, SegmentOptions, WeightType};
use dmx_core::analysis::agent::{
    simulate_crowd, snap_seed, CrowdOptions, CrowdResult, CrowdSpace, ExploreMemory, Gate,
    MeshSpace3d, PlanSpace2d, Portal, VisualRule,
};
use dmx_core::analysis::planlines::{skeleton_lines, SkeletonOptions};
use dmx_core::analysis::vga3d::{analyze_visibility_graph_3d, build_visibility_graph_3d, isovist3d_points, normalise_radii_3d, Isovist3dOptions};
use dmx_core::mesh3d::{Mesh3d, Point3f};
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
  dmx vga3d <mesh.obj> --points <views.csv> [options]
  dmx agent2d <input.dxf> --seeds 'x,y;...' [options]
  dmx agent3d <mesh.obj> --points <views.csv> --seeds 'x,y,z;...' [options]
  dmx planlines <input.dxf> [options]
  dmx axial <input> [options]            (add --skeleton for a wall drawing)
  dmx segment <input> [options]          (add --skeleton for a wall drawing)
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

VGA3D OPTIONS (3D visibility graph + 3D isovist on a triangle mesh):
      --points FILE      viewpoint CSV with x,y,z columns in metres (required)
      --rays N           Fibonacci sphere directions per viewpoint (default 512)
      --bands LIST       ascending z boundaries for storey bands, e.g. 0,5,10,15
      --radii LIST       topological VGA radii, e.g. 3,5,n (default n)
      --mode MODE        all | isovist | graph (default all)
      --max-dist D       cap for rays escaping an open mesh (default 150 m)
      --threads N        worker threads (default: available parallelism)

AGENT (CROWD EXPLORATION) OPTIONS (2D plan / 3D mesh):
      --seeds LIST       release gates: 'x,y;...' (agent2d) or 'x,y,z;...' eye-level (agent3d); required
      --timesteps N      system timesteps (default 600)
      --release-rate R   mean agents released per timestep, Poisson (default 1.0)
      --lifetime N       agent lifetime in timesteps (default 0 = whole run)
      --step M           step length in metres (default: grid spacing, max 1.5 x spacing)
      --rule MODE        visual rule: los | standard | occ | occ-memory (default los)
      --fov DEG          field of view for turn decisions, degrees (default 160; first look 360)
      --look-interval K  mean steps between turn decisions (default 10)
      --view-max M       maximum sight distance for look decisions (default 60 m)
      --view-rays N      agent3d omnidirectional isovist rays per look, 32 azimuth sectors
                         x elevation layers (default 384; 2D uses one ray per sector)
      --explore-weight W exploration-memory novelty weight (default 1.0; 0 disables)
      --explore-horizon M look-ahead distance sampled for novelty (default 10 m)
      --explore-memory M exploration memory: shared | individual | both (default shared)
      --gates LIST       gate lines whose crossings are counted: 'x1,y1,x2,y2;...' (2D) or
                         'x1,y1,x2,y2,floor;...' (3D, 1-based storey)
      --portals LIST     agent3d storey links: 'x,y,r,from,to[,x2,y2];...' (1-based storeys,
                         bidirectional; x2,y2 = landing on the 'to' storey when the two
                         landings differ, default x,y)
      --avoid-radius M   crowd avoidance radius in metres (default 1.6; 0 disables)
      --avoid-weight W   crowd avoidance steering strength (default 1.0)
      --seed-radius M    release jitter radius around a seed (default 0.25 m)
      --seed N           PRNG seed, integer (default 42)
      --snap M           largest snap distance from a seed to a walkable cell
      --trails FILE      write recorded agent trails CSV (Agent,Step,x,y[,z])
      --summary FILE     write simulation summary JSON (coverage curve, counts)
      --visible-degree   agent2d: add VisibleNodes (2D visibility degree) to the cell CSV
      --grid SIZE        agent2d grid spacing (default: extent / 100, min 0.1 m)
      --points FILE      agent3d eye-level viewpoints CSV (required)

PLANLINES / SKELETON OPTIONS (corridor centreline from a wall drawing):
      --grid SIZE        raster grid spacing (default: extent / 100, min 0.1 m)
      --prune N          prune dead-end skeleton spurs shorter than N cells (default 4)
      --simplify M       polyline simplification tolerance (default 0.75 x grid)
      --skeleton         axial/segment: derive skeleton lines from the wall drawing first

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
                    | "--seed" | "--to" | "--unit" | "--region" | "--points" | "--rays" | "--bands"
                    | "--max-dist" | "--prune" | "--simplify" | "--threads" | "--seeds" | "--snap"
                    | "--timesteps" | "--release-rate" | "--lifetime" | "--step" | "--rule" | "--fov"
                    | "--look-interval" | "--view-max" | "--view-rays" | "--explore-weight" | "--explore-horizon"
                    | "--avoid-radius" | "--avoid-weight" | "--seed-radius" | "--trails" | "--summary"
                    | "--explore-memory" | "--gates" | "--portals"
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

/// Lines and their union extent from a DXF (optional `--layer`) or from any
/// other supported line input. Shared by `planlines` and `--skeleton`.
fn lines_and_region(args: &Args) -> std::result::Result<(Vec<Line>, Region), String> {
    let lower = args.input.to_ascii_lowercase();
    let lines = if lower.ends_with(".dxf") {
        let drawing = read_dxf(&args.input).map_err(|e| e.to_string())?;
        drawing.lines(args.value("--layer"))
    } else {
        lines_of(&load_lines(&args.input)?)
    };
    if lines.is_empty() {
        return Err("no lines found in the input".into());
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
    Ok((lines, region))
}

/// Rasterise the walkable floor of a wall drawing and return its corridor
/// skeleton lines (see `analysis::planlines`).
fn skeleton_lines_from_args(args: &Args) -> std::result::Result<Vec<Line>, String> {
    let (walls, region) = lines_and_region(args)?;
    let scale = scale_of(args)?;
    let spacing = match args.value("--grid") {
        Some(v) => scale.parse_length(v).map_err(|e| format!("--grid: {}", e))?,
        None => {
            let extent = region.width().max(region.height());
            (extent / 100.0).max(scale.from_metres(0.1))
        }
    };
    if spacing < scale.from_metres(0.05) {
        return Err("--grid is too small for the skeleton (minimum 0.05 m)".into());
    }
    let prune = match args.value("--prune") {
        Some(v) => v.parse::<usize>().map_err(|_| format!("bad --prune: {}", v))?,
        None => 4,
    };
    let simplify = match args.value("--simplify") {
        Some(v) => scale.parse_length(v).map_err(|e| format!("--simplify: {}", e))?,
        None => spacing * 0.75,
    };
    let opts = SkeletonOptions { spacing, prune, simplify };
    let lines = skeleton_lines(&walls, region, &opts);
    if lines.is_empty() {
        return Err("skeleton produced no lines (try a finer --grid or check that the drawing has an open region)".into());
    }
    Ok(lines)
}

fn parse_band_list(text: &str) -> std::result::Result<Vec<f64>, String> {
    let mut bands: Vec<f64> = Vec::new();
    for part in text.split(',') {
        let p = part.trim();
        if p.is_empty() {
            continue;
        }
        bands.push(p.parse::<f64>().map_err(|_| format!("bad band boundary '{}'", p))?);
    }
    if bands.len() < 2 {
        return Err("--bands needs at least two z boundaries, e.g. 0,5,10,15".into());
    }
    for w in bands.windows(2) {
        if w[1] <= w[0] {
            return Err("--bands must be strictly ascending".into());
        }
    }
    Ok(bands)
}

fn read_points_csv(path: &str) -> std::result::Result<Vec<Point3f>, String> {
    let file = std::fs::File::open(path).map_err(|e| format!("cannot read {}: {}", path, e))?;
    let mut lines = BufReader::new(file).lines();
    let header = lines
        .next()
        .ok_or_else(|| format!("{} is empty", path))?
        .map_err(|e| e.to_string())?;
    let delim = if header.contains('\t') && !header.contains(',') { '\t' } else { ',' };
    let cols: Vec<String> = header
        .split(delim)
        .map(|s| s.trim().trim_matches('"').to_ascii_lowercase())
        .collect();
    let find = |name: &str| cols.iter().position(|c| c == name);
    let (ix, iy, iz) = match (find("x"), find("y"), find("z")) {
        (Some(a), Some(b), Some(c)) => (a, b, c),
        _ => return Err(format!("{}: the points CSV header needs x, y and z columns", path)),
    };
    let need = ix.max(iy).max(iz);
    let mut pts: Vec<Point3f> = Vec::new();
    for (ln, line) in lines.enumerate() {
        let line = line.map_err(|e| e.to_string())?;
        if line.trim().is_empty() {
            continue;
        }
        let f: Vec<&str> = line.split(delim).collect();
        if f.len() <= need {
            return Err(format!("{}:{}: not enough columns for x,y,z", path, ln + 2));
        }
        let x = f[ix].trim().parse::<f64>().map_err(|_| format!("{}:{}: bad x", path, ln + 2))?;
        let y = f[iy].trim().parse::<f64>().map_err(|_| format!("{}:{}: bad y", path, ln + 2))?;
        let z = f[iz].trim().parse::<f64>().map_err(|_| format!("{}:{}: bad z", path, ln + 2))?;
        pts.push(Point3f::new(x, y, z));
    }
    if pts.is_empty() {
        return Err(format!("{}: no viewpoints found", path));
    }
    Ok(pts)
}

fn default_threads() -> usize {
    std::thread::available_parallelism().map(|p| p.get()).unwrap_or(4).min(16).max(1)
}

fn cmd_vga3d(args: &Args) -> std::result::Result<(), String> {
    let start = Instant::now();
    let mesh = Mesh3d::from_obj_file(&args.input)?;
    let pts_path = args.value("--points").ok_or("--points views.csv is required for vga3d")?;
    let points = read_points_csv(pts_path)?;
    let rays = match args.value("--rays") {
        Some(v) => v.parse::<usize>().map_err(|_| format!("bad --rays: {}", v))?,
        None => 512,
    };
    if !(4..=1_000_000).contains(&rays) {
        return Err("--rays must be between 4 and 1000000".into());
    }
    let max_distance = match args.value("--max-dist") {
        Some(v) => v.parse::<f64>().map_err(|_| format!("bad --max-dist: {}", v))?,
        None => 150.0,
    };
    if max_distance <= 0.0 {
        return Err("--max-dist must be positive".into());
    }
    let bands = match args.value("--bands") {
        Some(t) => parse_band_list(t)?,
        None => Vec::new(),
    };
    let mode = args.value("--mode").unwrap_or("all").to_ascii_lowercase();
    if !matches!(mode.as_str(), "all" | "isovist" | "graph") {
        return Err(format!("unknown vga3d --mode '{}': use all, isovist or graph", mode));
    }
    let radii_in: Vec<i32> = parse_radii(args.value("--radii"), -1.0, None)?
        .into_iter()
        .map(|r| if r < 0.0 { -1 } else { r as i32 })
        .collect();
    let radii = normalise_radii_3d(&radii_in);
    let threads = match args.value("--threads") {
        Some(v) => v.parse::<usize>().map_err(|_| format!("bad --threads: {}", v))?,
        None => default_threads(),
    }
    .max(1);
    let quiet = args.flag("--quiet");
    if !quiet {
        println!(
            "vga3d: {} triangles, {} viewpoints, threads {}, rays {}",
            mesh.tri_count(),
            points.len(),
            threads,
            rays
        );
    }
    let iso = if mode == "all" || mode == "isovist" {
        let t0 = Instant::now();
        let opts = Isovist3dOptions { rays, bands: bands.clone(), max_distance };
        let res = isovist3d_points(&mesh, &points, &opts, threads);
        if !quiet {
            let escaped: usize = res.iter().map(|r| r.escaped_rays).sum();
            println!(
                "  isovist3d: {} rays/point, {} escaped rays, {:.1}s",
                rays,
                escaped,
                t0.elapsed().as_secs_f64()
            );
        }
        Some(res)
    } else {
        None
    };
    let metrics = if mode == "all" || mode == "graph" {
        let t0 = Instant::now();
        let graph = build_visibility_graph_3d(&mesh, &points, threads);
        if !quiet {
            println!(
                "  3D visibility graph: {} edges, {:.1}s",
                graph.edge_count(),
                t0.elapsed().as_secs_f64()
            );
        }
        let t1 = Instant::now();
        let m = analyze_visibility_graph_3d(&graph, &radii, threads);
        if !quiet {
            println!("  3D VGA integration ({} radii): {:.1}s", radii.len(), t1.elapsed().as_secs_f64());
        }
        Some(m)
    } else {
        None
    };
    let out = args
        .value("--output")
        .map(|s| s.to_string())
        .unwrap_or_else(|| format!("{}.vga3d.csv", args.input));
    let mut fh = std::io::BufWriter::new(std::fs::File::create(&out).map_err(|e| e.to_string())?);
    let mut header: Vec<String> = vec!["Id".into(), "x".into(), "y".into(), "z".into()];
    if iso.is_some() {
        header.push("Isovist_Volume_m3".into());
        header.push("Isovist_Mean_Radial_m".into());
        header.push("Isovist_Max_Radial_m".into());
        if bands.len() >= 2 {
            header.push("Visible_Floor_Count".into());
            for k in 0..bands.len() - 1 {
                header.push(format!("Vol_Band_{}_m3", k + 1));
            }
        }
    }
    if metrics.is_some() {
        header.push("3D Connectivity".into());
        for &r in &radii {
            let rt = if r < 0 { String::new() } else { format!(" R{}", r) };
            header.push(format!("3D Node Count{}", rt));
            header.push(format!("3D Mean Depth{}", rt));
            header.push(format!("3D Integration [HH]{}", rt));
            header.push(format!("3D Integration [P-value]{}", rt));
            header.push(format!("3D Integration [Tekl]{}", rt));
            header.push(format!("3D Entropy{}", rt));
            header.push(format!("3D Relativised Entropy{}", rt));
        }
    }
    writeln!(fh, "{}", header.join(",")).map_err(|e| e.to_string())?;
    for i in 0..points.len() {
        let p = points[i];
        let mut fields: Vec<String> = vec![
            format!("{}", i + 1),
            format!("{:.3}", p.x),
            format!("{:.3}", p.y),
            format!("{:.3}", p.z),
        ];
        if let Some(res) = &iso {
            let r = &res[i];
            fields.push(format!("{:.4}", r.volume));
            fields.push(format!("{:.4}", r.mean_radial));
            fields.push(format!("{:.4}", r.max_radial));
            if bands.len() >= 2 {
                fields.push(format!("{}", r.visible_floors));
                for v in &r.band_volumes {
                    fields.push(format!("{:.3}", v));
                }
            }
        }
        if let Some(ms) = &metrics {
            let m = &ms[i];
            fields.push(format!("{}", m.connectivity));
            for rm in &m.radii {
                fields.push(format!("{}", rm.node_count));
                fields.push(format!("{:.4}", rm.mean_depth));
                fields.push(format!("{:.4}", rm.integration_hh));
                fields.push(format!("{:.4}", rm.integration_pvalue));
                fields.push(format!("{:.4}", rm.integration_tekl));
                fields.push(format!("{:.6}", rm.entropy));
                fields.push(format!("{:.6}", rm.rel_entropy));
            }
        }
        writeln!(fh, "{}", fields.join(",")).map_err(|e| e.to_string())?;
    }
    let mode_label = match mode.as_str() {
        "isovist" => "isovist only",
        "graph" => "3D VGA only",
        _ => "isovist + 3D VGA",
    };
    println!("wrote {} ({}, {:.1}s)", out, mode_label, start.elapsed().as_secs_f64());
    Ok(())
}


fn parse_coord_list(text: &str, dims: usize) -> std::result::Result<Vec<[f64; 3]>, String> {
    let mut out: Vec<[f64; 3]> = Vec::new();
    for part in text.split(';') {
        let p = part.trim();
        if p.is_empty() {
            continue;
        }
        let vals: Vec<f64> = p
            .split(',')
            .map(|t| t.trim().parse::<f64>().map_err(|_| format!("bad coordinate '{}' in '{}'", t, p)))
            .collect::<std::result::Result<Vec<_>, _>>()?;
        if vals.len() < dims {
            return Err(format!("'{}' needs {} comma-separated coordinates", p, dims));
        }
        let mut q = [0.0f64; 3];
        for k in 0..dims {
            q[k] = vals[k];
        }
        out.push(q);
    }
    if out.is_empty() {
        return Err("empty coordinate list".into());
    }
    Ok(out)
}

fn parse_crowd_options(
    args: &Args,
    spacing: f64,
    dims: usize,
) -> std::result::Result<CrowdOptions, String> {
    let num = |name: &str, default: f64| -> std::result::Result<f64, String> {
        match args.value(name) {
            Some(v) => v.parse::<f64>().map_err(|_| format!("bad {}: {}", name, v)),
            None => Ok(default),
        }
    };
    let mut o = CrowdOptions::default();
    let seeds_raw = args.value("--seeds").ok_or_else(|| {
        format!(
            "--seeds \"{}\" is required for agent{}d",
            if dims == 2 { "x,y;..." } else { "x,y,z;..." },
            dims
        )
    })?;
    o.seeds = parse_coord_list(seeds_raw, dims)?;
    o.timesteps = num("--timesteps", 600.0)?.round().max(0.0) as usize;
    if o.timesteps == 0 {
        return Err("--timesteps must be positive".into());
    }
    o.release_rate = num("--release-rate", 1.0)?;
    if o.release_rate < 0.0 {
        return Err("--release-rate must be >= 0".into());
    }
    o.lifetime = num("--lifetime", 0.0)?.round().max(0.0) as usize;
    o.step_len = num("--step", 0.0)?;
    if o.step_len < 0.0 || o.step_len > spacing * 1.5 {
        return Err(format!(
            "--step must be between 0 and 1.5 x spacing ({:.2} m)",
            spacing * 1.5
        ));
    }
    o.rule = match args.value("--rule") {
        Some(v) => VisualRule::parse(v)?,
        None => VisualRule::Los,
    };
    o.fov_deg = num("--fov", 160.0)?.clamp(1.0, 360.0);
    o.look_interval = num("--look-interval", 10.0)?;
    if o.look_interval <= 0.0 {
        return Err("--look-interval must be positive".into());
    }
    o.view_max = num("--view-max", 60.0)?;
    if o.view_max <= 0.0 {
        return Err("--view-max must be positive".into());
    }
    o.view_rays = num("--view-rays", 384.0)?.round() as usize;
    if o.view_rays < 32 {
        return Err("--view-rays must be at least 32 (one per azimuth sector)".into());
    }
    o.explore_weight = num("--explore-weight", 1.0)?.max(0.0);
    o.explore_memory = match args.value("--explore-memory") {
        Some(v) => ExploreMemory::parse(v)?,
        None => ExploreMemory::Shared,
    };
    o.explore_horizon = num("--explore-horizon", 10.0)?.max(0.0);
    o.gates = match args.value("--gates") {
        Some(v) => parse_gate_list(v, dims)?,
        None => Vec::new(),
    };
    o.portals = match args.value("--portals") {
        Some(v) => {
            if dims == 2 {
                return Err("--portals is only valid for agent3d (storey links)".into());
            }
            parse_portal_list(v)?
        }
        None => Vec::new(),
    };
    o.avoid_radius = num("--avoid-radius", 1.6)?.max(0.0);
    o.avoid_weight = num("--avoid-weight", 1.0)?.max(0.0);
    o.seed_radius = num("--seed-radius", 0.25)?.max(0.0);
    o.snap = num("--snap", 0.0)?;
    if o.snap < 0.0 {
        return Err("--snap must be >= 0".into());
    }
    o.seed = match args.value("--seed") {
        Some(v) => v
            .parse::<u64>()
            .map_err(|_| format!("bad --seed: {} (agent commands take an integer PRNG seed)", v))?,
        None => 42,
    };
    o.record_trails = args.value("--trails").is_some();
    Ok(o)
}

fn parse_gate_list(text: &str, dims: usize) -> std::result::Result<Vec<Gate>, String> {
    let mut out = Vec::new();
    for part in text.split(';') {
        let p = part.trim();
        if p.is_empty() {
            continue;
        }
        let vals: Vec<f64> = p
            .split(',')
            .map(|t| t.trim().parse::<f64>().map_err(|_| format!("bad number '{}' in gate '{}'", t, p)))
            .collect::<std::result::Result<Vec<_>, _>>()?;
        if vals.len() < 4 {
            return Err(format!("gate '{}' needs x1,y1,x2,y2", p));
        }
        let mut floor = 0u16;
        if dims == 3 {
            if vals.len() < 5 {
                return Err(format!("3D gate '{}' needs x1,y1,x2,y2,floor", p));
            }
            let f = vals[4].round();
            if (vals[4] - f).abs() > 1e-6 || f < 1.0 {
                return Err(format!("gate floor must be a 1-based storey number in '{}'", p));
            }
            floor = f as u16 - 1;
        }
        out.push(Gate { a: [vals[0], vals[1]], b: [vals[2], vals[3]], floor });
    }
    if out.is_empty() {
        return Err("empty --gates list".into());
    }
    Ok(out)
}

fn parse_portal_list(text: &str) -> std::result::Result<Vec<Portal>, String> {
    let mut out = Vec::new();
    for part in text.split(';') {
        let p = part.trim();
        if p.is_empty() {
            continue;
        }
        let vals: Vec<f64> = p
            .split(',')
            .map(|t| t.trim().parse::<f64>().map_err(|_| format!("bad number '{}' in portal '{}'", t, p)))
            .collect::<std::result::Result<Vec<_>, _>>()?;
        if vals.len() != 5 && vals.len() != 7 {
            return Err(format!(
                "portal '{}' needs x,y,radius,from_floor,to_floor or x,y,radius,from_floor,to_floor,x2,y2",
                p
            ));
        }
        let fa = vals[3].round();
        let fb = vals[4].round();
        if (vals[3] - fa).abs() > 1e-6 || (vals[4] - fb).abs() > 1e-6 || fa < 1.0 || fb < 1.0 {
            return Err(format!("portal floors must be 1-based storey numbers in '{}'", p));
        }
        if (fa - fb).abs() < 0.5 {
            return Err(format!("portal '{}' connects a storey to itself", p));
        }
        if vals[2] <= 0.0 {
            return Err(format!("portal radius must be positive in '{}'", p));
        }
        let (x2, y2) = if vals.len() == 7 { (vals[5], vals[6]) } else { (vals[0], vals[1]) };
        out.push(Portal {
            x: vals[0],
            y: vals[1],
            x2,
            y2,
            radius: vals[2],
            floor_a: fa as u16 - 1,
            floor_b: fb as u16 - 1,
        });
    }
    if out.is_empty() {
        return Err("empty --portals list".into());
    }
    Ok(out)
}

fn agent_extras_json(opts: &CrowdOptions, res: &CrowdResult) -> String {
    let mut s = String::new();
    if !opts.gates.is_empty() {
        s.push_str("  \"gates\": [");
        for (i, g) in opts.gates.iter().enumerate() {
            if i > 0 {
                s.push_str(", ");
            }
            s.push_str(&format!(
                "{{\"gate\": {}, \"x1\": {:.3}, \"y1\": {:.3}, \"x2\": {:.3}, \"y2\": {:.3}, \"floor\": {}, \"crossings\": {}}}",
                i + 1,
                g.a[0],
                g.a[1],
                g.b[0],
                g.b[1],
                g.floor + 1,
                res.gate_counts.get(i).copied().unwrap_or(0)
            ));
        }
        s.push_str("],\n");
    }
    if !opts.portals.is_empty() {
        s.push_str("  \"portals\": [");
        for (i, p) in opts.portals.iter().enumerate() {
            if i > 0 {
                s.push_str(", ");
            }
            s.push_str(&format!(
                "{{\"portal\": {}, \"x\": {:.3}, \"y\": {:.3}, \"x2\": {:.3}, \"y2\": {:.3}, \"radius\": {:.2}, \"from_floor\": {}, \"to_floor\": {}, \"transfers\": {}}}",
                i + 1,
                p.x,
                p.y,
                p.x2,
                p.y2,
                p.radius,
                p.floor_a + 1,
                p.floor_b + 1,
                res.portal_transfers.get(i).copied().unwrap_or(0)
            ));
        }
        s.push_str("],\n");
    }
    s
}

fn validate_floors(opts: &CrowdOptions, floors: usize) -> std::result::Result<(), String> {
    for (i, g) in opts.gates.iter().enumerate() {
        if g.floor as usize >= floors {
            return Err(format!(
                "gate {} uses storey {} but the space has {} storeys",
                i + 1,
                g.floor + 1,
                floors
            ));
        }
    }
    for (i, p) in opts.portals.iter().enumerate() {
        if p.floor_a as usize >= floors || p.floor_b as usize >= floors {
            return Err(format!(
                "portal {} uses a storey outside the {} storeys of the space",
                i + 1,
                floors
            ));
        }
    }
    Ok(())
}

fn snap_crowd_seeds<S: CrowdSpace>(
    space: &S,
    opts: &mut CrowdOptions,
    snap: f64,
    dims: usize,
) -> std::result::Result<(), String> {
    let mut snapped = Vec::with_capacity(opts.seeds.len());
    for sp in &opts.seeds {
        match snap_seed(space, *sp, snap) {
            Some((_, pos)) => snapped.push(pos),
            None => {
                return Err(format!(
                    "seed ({:.2}, {:.2}{}): no walkable cell within --snap {:.2} m",
                    sp[0],
                    sp[1],
                    if dims == 3 {
                        format!(", {:.2}", sp[2])
                    } else {
                        String::new()
                    },
                    snap
                ));
            }
        }
    }
    opts.seeds = snapped;
    opts.snap = snap;
    Ok(())
}

fn write_agent_trails(path: &str, res: &CrowdResult, dims: usize) -> std::result::Result<(), String> {
    let mut fh = std::io::BufWriter::new(std::fs::File::create(path).map_err(|e| e.to_string())?);
    if dims == 2 {
        writeln!(fh, "Agent,Step,x,y").map_err(|e| e.to_string())?;
        for (ai, trail) in res.trails.iter().enumerate() {
            for p in trail {
                writeln!(fh, "{},{},{:.3},{:.3}", ai + 1, p.step, p.pos[0], p.pos[1])
                    .map_err(|e| e.to_string())?;
            }
        }
    } else {
        writeln!(fh, "Agent,Step,x,y,z").map_err(|e| e.to_string())?;
        for (ai, trail) in res.trails.iter().enumerate() {
            for p in trail {
                writeln!(
                    fh,
                    "{},{},{:.3},{:.3},{:.3}",
                    ai + 1,
                    p.step,
                    p.pos[0],
                    p.pos[1],
                    p.pos[2]
                )
                .map_err(|e| e.to_string())?;
            }
        }
    }
    Ok(())
}

fn write_agent_summary(
    path: &str,
    command: &str,
    opts: &CrowdOptions,
    step_len: f64,
    spacing: f64,
    res: &CrowdResult,
    extra: &str,
) -> std::result::Result<(), String> {
    let mut s = String::new();
    s.push_str("{\n");
    s.push_str(&format!("  \"command\": \"{}\",\n", command));
    s.push_str(&format!("  \"rule\": \"{}\",\n", opts.rule.label()));
    s.push_str(&format!("  \"timesteps\": {},\n", opts.timesteps));
    s.push_str(&format!("  \"release_rate\": {},\n", opts.release_rate));
    s.push_str(&format!("  \"lifetime\": {},\n", opts.lifetime));
    s.push_str(&format!("  \"step_len\": {:.4},\n", step_len));
    s.push_str(&format!("  \"grid_spacing\": {:.4},\n", spacing));
    s.push_str(&format!("  \"fov_deg\": {:.1},\n", opts.fov_deg));
    s.push_str(&format!("  \"look_interval\": {:.2},\n", opts.look_interval));
    s.push_str(&format!("  \"view_max\": {:.2},\n", opts.view_max));
    if command == "agent3d" {
        s.push_str(&format!("  \"view_rays\": {},\n", opts.view_rays));
    }
    s.push_str(&format!("  \"explore_weight\": {:.3},\n", opts.explore_weight));
    s.push_str(&format!("  \"explore_memory\": \"{}\",\n", opts.explore_memory.label()));
    s.push_str(&format!("  \"explore_horizon\": {:.2},\n", opts.explore_horizon));
    s.push_str(&format!("  \"avoid_radius\": {:.2},\n", opts.avoid_radius));
    s.push_str(&format!("  \"avoid_weight\": {:.2},\n", opts.avoid_weight));
    s.push_str(&format!("  \"seed_radius\": {:.2},\n", opts.seed_radius));
    s.push_str(&format!("  \"seed\": {},\n", opts.seed));
    s.push_str(extra);
    s.push_str(&format!("  \"cells\": {},\n", res.cells));
    s.push_str(&format!("  \"released\": {},\n", res.released));
    s.push_str(&format!("  \"active_end\": {},\n", res.active_end));
    s.push_str(&format!("  \"moves\": {},\n", res.moves));
    s.push_str(&format!("  \"visits_total\": {},\n", res.visits_total));
    s.push_str(&format!("  \"cells_visited\": {},\n", res.cells_visited));
    s.push_str(&format!(
        "  \"coverage\": {:.6},\n",
        if res.cells > 0 { res.cells_visited as f64 / res.cells as f64 } else { 0.0 }
    ));
    s.push_str("  \"coverage_curve\": [");
    for (i, c) in res.coverage_curve.iter().enumerate() {
        if i > 0 {
            s.push_str(", ");
        }
        s.push_str(&format!("{:.5}", c));
    }
    s.push_str("]\n}\n");
    std::fs::write(path, s).map_err(|e| e.to_string())
}

fn cmd_agent2d(args: &Args) -> std::result::Result<(), String> {
    let start = Instant::now();
    let (lines, region) = lines_and_region(args)?;
    let scale = scale_of(args)?;
    let spacing = match args.value("--grid") {
        Some(v) => scale.parse_length(v).map_err(|e| format!("--grid: {}", e))?,
        None => {
            let extent = region.width().max(region.height());
            (extent / 100.0).max(scale.from_metres(0.1))
        }
    };
    if spacing < scale.from_metres(0.1) {
        return Err("--grid is at least 0.1 m".into());
    }
    let mut map = PointMap::new(region, spacing, Point2f::default());
    map.set_blockers(lines);
    let mut space = PlanSpace2d::new(map);
    let n_cells = space.cells().len();
    if n_cells == 0 {
        return Err("the grid has no walkable cells".into());
    }
    let quiet = args.flag("--quiet");
    if !quiet {
        let m = space.map();
        println!(
            "agent2d: plan grid {} x {} ({} walkable cells, spacing {:.3} m)",
            m.cols, m.rows, n_cells, spacing
        );
    }
    let mut opts = parse_crowd_options(args, spacing, 2)?;
    let snap = if opts.snap > 0.0 { opts.snap } else { 3.0 * spacing };
    snap_crowd_seeds(&space, &mut opts, snap, 2)?;
    validate_floors(&opts, 1)?;
    let step_len = if opts.step_len > 0.0 { opts.step_len } else { spacing };
    if !quiet {
        println!(
            "  crowd: rule={} timesteps={} release-rate={:.2} lifetime={} step={:.2} m fov={:.0} deg explore-weight={:.2} explore-memory={} avoid-radius={:.2} m",
            opts.rule.label(), opts.timesteps, opts.release_rate, opts.lifetime, step_len,
            opts.fov_deg, opts.explore_weight, opts.explore_memory.label(), opts.avoid_radius
        );
    }
    let t0 = Instant::now();
    let degrees = if args.flag("--visible-degree") {
        let d = space.visible_degrees();
        if !quiet {
            println!("  visible degree: 2D visibility graph built ({:.2}s)", t0.elapsed().as_secs_f64());
        }
        Some(d)
    } else {
        None
    };
    let res = simulate_crowd(&space, &opts);
    if !quiet {
        let cov = res.coverage_curve.last().copied().unwrap_or(0.0) * 100.0;
        println!(
            "  crowd: {} agents released, {} active at end, {} moves, {} visits, {} / {} cells visited ({:.1}%)",
            res.released, res.active_end, res.moves, res.visits_total, res.cells_visited, res.cells, cov
        );
        let mut ranked: Vec<usize> = (0..res.cells).collect();
        ranked.sort_by(|&a, &b| res.visits[b].cmp(&res.visits[a]));
        print!("  top cells:");
        for &i in ranked.iter().take(3) {
            let c = &space.cells()[i];
            print!(" ({:.1},{:.1})={}", c.pos[0], c.pos[1], res.visits[i]);
        }
        println!();
        if !opts.gates.is_empty() {
            let parts: Vec<String> = res.gate_counts.iter().enumerate().map(|(i, c)| format!("G{}={}", i + 1, c)).collect();
            println!("  gate crossings: {}", parts.join(", "));
        }
    }
    let out = args
        .value("--output")
        .map(|s| s.to_string())
        .unwrap_or_else(|| format!("{}.agent2d.csv", args.input));
    let mut fh = std::io::BufWriter::new(std::fs::File::create(&out).map_err(|e| e.to_string())?);
    if degrees.is_some() {
        writeln!(fh, "Id,x,y,Visits,FirstVisitStep,VisibleNodes").map_err(|e| e.to_string())?;
    } else {
        writeln!(fh, "Id,x,y,Visits,FirstVisitStep").map_err(|e| e.to_string())?;
    }
    for i in 0..res.cells {
        let c = &space.cells()[i];
        let fv = if res.first_visit[i] == u32::MAX { -1i64 } else { res.first_visit[i] as i64 };
        let mut line = format!(
            "{},{:.3},{:.3},{},{}",
            i + 1,
            c.pos[0],
            c.pos[1],
            res.visits[i],
            fv
        );
        if let Some(d) = &degrees {
            line.push_str(&format!(",{}", d[i]));
        }
        writeln!(fh, "{}", line).map_err(|e| e.to_string())?;
    }
    drop(fh);
    println!("wrote {} (agent2d, {:.2}s)", out, start.elapsed().as_secs_f64());
    if let Some(tf) = args.value("--trails") {
        write_agent_trails(tf, &res, 2)?;
        println!("wrote {} (trails)", tf);
    }
    if let Some(sf) = args.value("--summary") {
        let extra = agent_extras_json(&opts, &res);
        write_agent_summary(sf, "agent2d", &opts, step_len, spacing, &res, &extra)?;
        println!("wrote {} (summary)", sf);
    }
    Ok(())
}

fn cmd_agent3d(args: &Args) -> std::result::Result<(), String> {
    let start = Instant::now();
    let mesh = Mesh3d::from_obj_file(&args.input)?;
    let pts_path = args
        .value("--points")
        .ok_or("--points views.csv is required for agent3d")?;
    let points = read_points_csv(pts_path)?;
    let tris = mesh.tri_count();
    let npts = points.len();
    let quiet = args.flag("--quiet");
    if !quiet {
        println!("agent3d: {} triangles, {} viewpoints", tris, npts);
    }
    let pts_xyz: Vec<[f64; 3]> = points.iter().map(|p| [p.x, p.y, p.z]).collect();
    let space = MeshSpace3d::new(mesh, &pts_xyz)?;
    let n_cells = space.cells().len();
    let spacing = space.spacing();
    if !quiet {
        println!(
            "  crowd space: {} walkable cells on {} storeys (spacing {:.3} m)",
            n_cells,
            space.floor_count(),
            spacing
        );
    }
    let mut opts = parse_crowd_options(args, spacing, 3)?;
    if opts.snap <= 0.0 {
        opts.snap = 5.0_f64.max(2.0 * spacing);
    }
    let snap = opts.snap;
    snap_crowd_seeds(&space, &mut opts, snap, 3)?;
    validate_floors(&opts, space.floor_count())?;
    let step_len = if opts.step_len > 0.0 { opts.step_len } else { spacing };
    if !quiet {
        println!(
            "  crowd: rule={} timesteps={} release-rate={:.2} lifetime={} step={:.2} m fov={:.0} deg explore-weight={:.2} explore-memory={} avoid-radius={:.2} m",
            opts.rule.label(), opts.timesteps, opts.release_rate, opts.lifetime, step_len,
            opts.fov_deg, opts.explore_weight, opts.explore_memory.label(), opts.avoid_radius
        );
    }
    let res = simulate_crowd(&space, &opts);
    if !quiet {
        let cov = res.coverage_curve.last().copied().unwrap_or(0.0) * 100.0;
        println!(
            "  crowd: {} agents released, {} active at end, {} moves, {} visits, {} / {} cells visited ({:.1}%)",
            res.released, res.active_end, res.moves, res.visits_total, res.cells_visited, res.cells, cov
        );
        let mut ranked: Vec<usize> = (0..res.cells).collect();
        ranked.sort_by(|&a, &b| res.visits[b].cmp(&res.visits[a]));
        print!("  top cells:");
        for &i in ranked.iter().take(3) {
            let c = &space.cells()[i];
            print!(
                " ({:.1},{:.1},{:.1})={}",
                c.pos[0], c.pos[1], c.pos[2], res.visits[i]
            );
        }
        println!();
        if !opts.gates.is_empty() {
            let parts: Vec<String> = res.gate_counts.iter().enumerate().map(|(i, c)| format!("G{}={}", i + 1, c)).collect();
            println!("  gate crossings: {}", parts.join(", "));
        }
        if !opts.portals.is_empty() {
            let total: u64 = res.portal_transfers.iter().sum();
            let parts: Vec<String> = res.portal_transfers.iter().enumerate().map(|(i, c)| format!("P{}={}", i + 1, c)).collect();
            println!("  storey transfers: {} total ({})", total, parts.join(", "));
        }
    }
    let out = args
        .value("--output")
        .map(|s| s.to_string())
        .unwrap_or_else(|| format!("{}.agent3d.csv", args.input));
    let mut fh = std::io::BufWriter::new(std::fs::File::create(&out).map_err(|e| e.to_string())?);
    writeln!(fh, "Id,floor,x,y,z,Visits,FirstVisitStep").map_err(|e| e.to_string())?;
    for i in 0..res.cells {
        let c = &space.cells()[i];
        let fv = if res.first_visit[i] == u32::MAX { -1i64 } else { res.first_visit[i] as i64 };
        writeln!(
            fh,
            "{},{},{:.3},{:.3},{:.3},{},{}",
            i + 1,
            c.floor as u32 + 1,
            c.pos[0],
            c.pos[1],
            c.pos[2],
            res.visits[i],
            fv
        )
        .map_err(|e| e.to_string())?;
    }
    drop(fh);
    println!("wrote {} (agent3d, {:.2}s)", out, start.elapsed().as_secs_f64());
    if let Some(tf) = args.value("--trails") {
        write_agent_trails(tf, &res, 3)?;
        println!("wrote {} (trails)", tf);
    }
    if let Some(sf) = args.value("--summary") {
        let extra = format!(
            "  \"floors\": {},\n{}",
            space.floor_count(),
            agent_extras_json(&opts, &res)
        );
        write_agent_summary(sf, "agent3d", &opts, step_len, spacing, &res, &extra)?;
        println!("wrote {} (summary)", sf);
    }
    Ok(())
}

fn cmd_planlines(args: &Args) -> std::result::Result<(), String> {
    let lines = skeleton_lines_from_args(args)?;
    if !args.flag("--quiet") {
        let total: f64 = lines.iter().map(|l| l.a.dist(&l.b)).sum();
        println!("planlines: {} skeleton lines, total length {:.1} m", lines.len(), total);
    }
    let mut map = ShapeMap::new("skeleton", MapType::Drawing);
    for l in &lines {
        map.make_line_shape(*l);
    }
    write_map(&map, args.value("--output"), &args.input)
}

fn cmd_axial(args: &Args) -> std::result::Result<(), String> {
    let mut map = if args.flag("--skeleton") {
        let lines = skeleton_lines_from_args(args)?;
        let mut m = ShapeMap::new("skeleton", MapType::Axial);
        for l in lines {
            m.make_line_shape(l);
        }
        m
    } else {
        load_lines(&args.input)?
    };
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
    let (lines, region) = if args.flag("--skeleton") {
        let lines = skeleton_lines_from_args(args)?;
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
        (lines, region)
    } else {
        let source = load_lines(&args.input)?;
        let lines = lines_of(&source);
        if lines.is_empty() {
            return Err("no lines found in the input".into());
        }
        (lines, source.region)
    };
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
        "vga3d" => cmd_vga3d(&args),
        "agent2d" => cmd_agent2d(&args),
        "agent3d" => cmd_agent3d(&args),
        "planlines" => cmd_planlines(&args),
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

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashSet;
    use std::fs;

    fn temp_dir(tag: &str) -> std::path::PathBuf {
        let d = std::env::temp_dir().join(format!("dmx-cli-test-{}-{}", std::process::id(), tag));
        let _ = fs::remove_dir_all(&d);
        fs::create_dir_all(&d).unwrap();
        d
    }

    fn args(command: &str, input: &str, values: &[(&str, &str)], flags: &[&str]) -> Args {
        let mut a = Args { command: command.into(), input: input.into(), ..Default::default() };
        for (k, v) in values {
            a.values.insert(k.to_string(), v.to_string());
        }
        for f in flags {
            a.flags.push(f.to_string());
        }
        a
    }

    /// Two-storey 10 x 8 m box (floor z=0, slab z=5, roof z=10) with
    /// eye-level viewpoints on a 2 m grid (x 1..9, y 1..7) at z = 1.6 / 6.6.
    fn two_storey_scene(dir: &std::path::Path) -> (String, String) {
        let mut obj = String::new();
        for (x, y, z) in [
            (0.0, 0.0, 0.0), (10.0, 0.0, 0.0), (10.0, 8.0, 0.0), (0.0, 8.0, 0.0),
            (0.0, 0.0, 5.0), (10.0, 0.0, 5.0), (10.0, 8.0, 5.0), (0.0, 8.0, 5.0),
            (0.0, 0.0, 10.0), (10.0, 0.0, 10.0), (10.0, 8.0, 10.0), (0.0, 8.0, 10.0),
        ] {
            obj.push_str(&format!("v {} {} {}\n", x, y, z));
        }
        for (a, b, c) in [
            (1, 3, 2), (1, 4, 3),
            (5, 6, 7), (5, 7, 8),
            (9, 11, 10), (9, 12, 11),
            (1, 2, 6), (1, 6, 5),
            (2, 3, 7), (2, 7, 6),
            (3, 4, 8), (3, 8, 7),
            (4, 1, 5), (4, 5, 8),
        ] {
            obj.push_str(&format!("f {} {} {}\n", a, b, c));
        }
        let obj_path = dir.join("box.obj");
        fs::write(&obj_path, obj).unwrap();
        let mut csv = String::from("x,y,z\n");
        for z in [1.6, 6.6] {
            for yi in 0..4 {
                for xi in 0..5 {
                    csv.push_str(&format!("{},{},{}\n", 1 + xi * 2, 1 + yi * 2, z));
                }
            }
        }
        let csv_path = dir.join("views.csv");
        fs::write(&csv_path, csv).unwrap();
        (obj_path.to_string_lossy().to_string(), csv_path.to_string_lossy().to_string())
    }

    #[test]
    fn portal_list_accepts_aligned_and_split_landings() {
        let p = parse_portal_list("16,66,1.8,1,2; 5,6,2,2,3,8,7").unwrap();
        assert_eq!(p.len(), 2);
        let a = p[0];
        assert_eq!(
            (a.x, a.y, a.x2, a.y2, a.radius, a.floor_a, a.floor_b),
            (16.0, 66.0, 16.0, 66.0, 1.8, 0, 1)
        );
        let b = p[1];
        assert_eq!(
            (b.x, b.y, b.x2, b.y2, b.radius, b.floor_a, b.floor_b),
            (5.0, 6.0, 8.0, 7.0, 2.0, 1, 2)
        );
    }

    #[test]
    fn portal_list_rejects_malformed_entries() {
        for bad in [
            "",
            "16,66,1.8,1",
            "16,66,1.8,1,2,30",
            "16,66,1.8,2,2",
            "16,66,1.8,1,2.5",
            "16,66,0,1,2",
            "16,66,1.8,0,2",
            "a,b,c,d,e",
            "16,66,1.8,1,2,8",
        ] {
            assert!(parse_portal_list(bad).is_err(), "accepted '{}'", bad);
        }
    }

    #[test]
    fn gate_list_parses_2d_and_3d_floors() {
        let g = parse_gate_list("40,50,40,70; 85,50,85,70", 2).unwrap();
        assert_eq!(g.len(), 2);
        assert_eq!((g[0].a, g[0].b, g[0].floor), ([40.0, 50.0], [40.0, 70.0], 0));
        assert_eq!(g[1].a, [85.0, 50.0]);
        let g3 = parse_gate_list("40,50,40,70,2", 3).unwrap();
        assert_eq!(g3[0].floor, 1);
        assert!(parse_gate_list("40,50,40,70", 3).is_err());
        assert!(parse_gate_list("40,50,40,70,0", 3).is_err());
        assert!(parse_gate_list("40,50,40,70,2.5", 3).is_err());
        assert!(parse_gate_list("", 2).is_err());
        assert!(parse_gate_list("40,50,40,x", 2).is_err());
    }

    #[test]
    fn agent3d_cli_runs_split_landing_portal_and_writes_outputs() {
        let d = temp_dir("a3d");
        let (obj, csv) = two_storey_scene(&d);
        let visits = d.join("visits.csv");
        let trails = d.join("trails.csv");
        let summary = d.join("summary.json");
        let a = args(
            "agent3d",
            &obj,
            &[
                ("--points", &csv),
                ("--seeds", "5,5,1.6"),
                ("--timesteps", "80"),
                ("--release-rate", "2.0"),
                ("--lifetime", "60"),
                ("--seed", "9"),
                ("--portals", "5,5,2.2,1,2,8,6"),
                ("--gates", "2,1,4,6,2"),
                ("--trails", trails.to_str().unwrap()),
                ("--summary", summary.to_str().unwrap()),
                ("--output", visits.to_str().unwrap()),
            ],
            &["--quiet"],
        );
        cmd_agent3d(&a).expect("agent3d run");

        let v = fs::read_to_string(&visits).unwrap();
        let vlines: Vec<&str> = v.lines().collect();
        assert_eq!(vlines[0], "Id,floor,x,y,z,Visits,FirstVisitStep");
        assert_eq!(vlines.len(), 41, "40 viewpoints expected");

        let s = fs::read_to_string(&summary).unwrap();
        assert!(s.contains("\"view_rays\": 384"), "view_rays missing: {}", s);
        assert!(s.contains("\"x2\": 8.000"), "x2 missing: {}", s);
        assert!(s.contains("\"y2\": 6.000"), "y2 missing: {}", s);
        assert!(s.contains("\"gate\": 1"), "gate missing: {}", s);
        let tail = &s[s.find("\"portals\"").expect("portals section")..];
        let rest = &tail[tail.find("\"transfers\": ").expect("transfers field") + "\"transfers\": ".len()..];
        let end = rest.find(|c: char| !c.is_ascii_digit()).unwrap_or(rest.len());
        let transfers: u64 = rest[..end].parse().unwrap();
        assert!(transfers > 0, "no portal transfers in {}", tail);

        let tr = fs::read_to_string(&trails).unwrap();
        let rows: Vec<&str> = tr.lines().collect();
        assert_eq!(rows[0], "Agent,Step,x,y,z");
        let mut seen: HashSet<&str> = HashSet::new();
        let mut first_upper: Vec<(f64, f64)> = Vec::new();
        for row in &rows[1..] {
            let f: Vec<&str> = row.split(',').collect();
            assert_eq!(f.len(), 5);
            if f[4] == "6.600" && seen.insert(f[0]) {
                first_upper.push((f[2].parse().unwrap(), f[3].parse().unwrap()));
            }
        }
        assert!(!first_upper.is_empty(), "no agent reached the upper storey");
        for (x, y) in &first_upper {
            let dist = ((x - 8.0).powi(2) + (y - 6.0).powi(2)).sqrt();
            assert!(
                dist <= 2.0,
                "first upper position ({}, {}) is {} m from the upper landing (8, 6)",
                x,
                y,
                dist
            );
        }
        let _ = fs::remove_dir_all(&d);
    }

    #[test]
    fn agent3d_cli_rejects_too_few_view_rays_and_storey_mismatch() {
        let d = temp_dir("a3d_err");
        let (obj, csv) = two_storey_scene(&d);
        let mk = |extra: Vec<(&str, &str)>| {
            let mut vals: Vec<(&str, &str)> = vec![
                ("--points", csv.as_str()),
                ("--seeds", "5,5,1.6"),
                ("--timesteps", "10"),
            ];
            vals.extend(extra);
            args("agent3d", &obj, &vals, &["--quiet"])
        };
        let e = cmd_agent3d(&mk(vec![("--view-rays", "16")])).unwrap_err();
        assert!(e.contains("at least 32"), "{}", e);
        let e = cmd_agent3d(&mk(vec![("--portals", "5,5,2,1,3")])).unwrap_err();
        assert!(e.contains("storeys"), "{}", e);
        let _ = fs::remove_dir_all(&d);
    }
}
