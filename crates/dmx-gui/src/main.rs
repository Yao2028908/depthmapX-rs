//! dmx-gui: pure-Rust desktop UI for the depthmapX engine.

// Build as a GUI program on Windows, so starting it from Explorer does not
// flash a console window. Run from a terminal and it attaches to that console
// instead, so --selftest and panic messages still print where you expect.
#![cfg_attr(windows, windows_subsystem = "windows")]

#[cfg(windows)]
mod console {
    //! Give stdout and stderr back to the terminal that launched us.

    use std::ffi::c_void;

    type Handle = *mut c_void;

    const ATTACH_PARENT_PROCESS: u32 = 0xFFFF_FFFF;
    const STD_OUTPUT_HANDLE: u32 = 0xFFFF_FFF5;
    const STD_ERROR_HANDLE: u32 = 0xFFFF_FFF4;
    const GENERIC_WRITE: u32 = 0x4000_0000;
    const FILE_SHARE_WRITE: u32 = 0x0000_0002;
    const OPEN_EXISTING: u32 = 3;

    extern "system" {
        fn AttachConsole(process_id: u32) -> i32;
        fn CreateFileW(
            name: *const u16,
            access: u32,
            share: u32,
            security: *mut c_void,
            disposition: u32,
            flags: u32,
            template: Handle,
        ) -> Handle;
        fn SetStdHandle(which: u32, handle: Handle) -> i32;
        fn GetStdHandle(which: u32) -> Handle;
    }

    fn wide(text: &str) -> Vec<u16> {
        text.encode_utf16().chain(std::iter::once(0)).collect()
    }

    /// A no-op when the program was started from Explorer: there is no console
    /// to attach to, and none is created either.
    pub fn attach() {
        unsafe {
            // a handle here means the caller already pointed stdout somewhere
            // (a pipe, a file, the console it was started from): leave it alone
            let existing = GetStdHandle(STD_OUTPUT_HANDLE);
            if !existing.is_null() && existing as isize != -1 {
                return;
            }
            if AttachConsole(ATTACH_PARENT_PROCESS) == 0 {
                return;
            }
            let name = wide("CONOUT$");
            let handle = CreateFileW(
                name.as_ptr(),
                GENERIC_WRITE,
                FILE_SHARE_WRITE,
                std::ptr::null_mut(),
                OPEN_EXISTING,
                0,
                std::ptr::null_mut(),
            );
            if handle.is_null() || handle as isize == -1 {
                return;
            }
            SetStdHandle(STD_OUTPUT_HANDLE, handle);
            SetStdHandle(STD_ERROR_HANDLE, handle);
        }
    }
}

mod app;
mod icon;
mod ramp;
mod render;
mod ui;

use eframe::egui;

use app::DmxApp;

struct Gui {
    app: DmxApp,
    browser: ui::Browser,
}

impl Gui {
    fn new(
        initial: Option<std::path::PathBuf>,
        vga: Option<(f32, usize)>,
        unit: Option<dmx_core::units::Unit>,
        mesh: Option<std::path::PathBuf>,
        points: Option<std::path::PathBuf>,
    ) -> Self {
        let mut app = DmxApp::default();
        if let Some(unit) = unit {
            app.units = dmx_core::units::Scale::new(unit);
        }
        let dir = app.default_dir();
        app.log_line("dmx-gui ready — File > Open to load a .graph, .dxf or .csv");
        if let Some(path) = initial {
            match app.load_path(&path) {
                Ok(()) => app.log_line(format!("loaded {}", path.display())),
                Err(e) => app.log_line(format!("open failed: {}", e)),
            }
            if let Some((grid, mode)) = vga {
                app.analysis.grid_m = grid;
                app.analysis.vga_mode = mode;
                match app.run_vga() {
                    Ok(()) => app.log_line(format!("VGA ready (grid {:.2})", grid)),
                    Err(e) => app.log_line(format!("vga failed: {}", e)),
                }
            }
        }
        if let Some(path) = mesh {
            if let Err(e) = app.load_path(&path) {
                app.log_line(format!("3D mesh failed: {}", e));
            }
        }
        if let Some(path) = points {
            if let Err(e) = app.load_path(&path) {
                app.log_line(format!("3D viewpoints failed: {}", e));
            }
        }
        Gui { app, browser: ui::Browser::new(dir) }
    }
}

impl eframe::App for Gui {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        ui::draw(ui, &mut self.app, &mut self.browser);
    }
}

fn main() -> eframe::Result<()> {
    // started from a terminal? then keep it as the place to print to
    #[cfg(windows)]
    console::attach();

    // Headless self test: `dmx-gui --selftest <file>` loads the file, runs the
    // axial analysis and exits, so the binary can be verified without a display.
    let args: Vec<String> = std::env::args().collect();
    // Regenerate the icon files that ship with the repository.
    if let Some(pos) = args.iter().position(|a| a == "--write-icon") {
        let prefix = args.get(pos + 1).cloned().unwrap_or_else(|| "icon".to_string());
        let raster = icon::draw();
        let png = match raster.png(300) {
            Ok(bytes) => bytes,
            Err(e) => {
                eprintln!("png failed: {}", e);
                std::process::exit(1);
            }
        };
        let png_path = format!("{}.png", prefix);
        let ico_path = format!("{}.ico", prefix);
        if let Err(e) = std::fs::write(&png_path, &png) {
            eprintln!("cannot write {}: {}", png_path, e);
            std::process::exit(1);
        }
        if let Err(e) = std::fs::write(&ico_path, icon::ico()) {
            eprintln!("cannot write {}: {}", ico_path, e);
            std::process::exit(1);
        }
        println!("wrote {} and {}", png_path, ico_path);
        return Ok(());
    }
    // Diagnostic: how long does loading a document actually take?
    if let Some(pos) = args.iter().position(|a| a == "--time-load") {
        let path = args.get(pos + 1).cloned().unwrap_or_default();
        if path.is_empty() {
            eprintln!("usage: dmx-gui --time-load <file>");
            std::process::exit(2);
        }
        let started = std::time::Instant::now();
        let mut app = DmxApp::default();
        match app.load_path(std::path::Path::new(&path)) {
            Ok(()) => {
                let shapes: usize = app
                    .layers
                    .iter()
                    .map(|l| match l {
                        app::Layer::Shapes(s) => s.map.shape_count(),
                        app::Layer::Points(p) => p.map.filled_count(),
                    })
                    .sum();
                println!(
                    "load {} in {} ms: {} layers, {} shapes",
                    path,
                    started.elapsed().as_millis(),
                    app.layers.len(),
                    shapes
                );
            }
            Err(e) => {
                eprintln!("load failed: {}", e);
                std::process::exit(1);
            }
        }
        return Ok(());
    }
    if let Some(pos) = args.iter().position(|a| a == "--selftest") {
        let mut app = DmxApp::default();
        let path = args.get(pos + 1).cloned().unwrap_or_default();
        if path.is_empty() {
            eprintln!("usage: dmx-gui --selftest <file.graph|dxf|csv>");
            std::process::exit(2);
        }
        if let Err(e) = app.load_path(std::path::Path::new(&path)) {
            eprintln!("load failed: {}", e);
            std::process::exit(1);
        }
        if let Err(e) = app.run_axial() {
            eprintln!("analysis failed: {}", e);
            std::process::exit(1);
        }
        println!("selftest ok: {} layers, {}", app.layers.len(), app.status);
        return Ok(());
    }
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1331.0, 851.0])
            .with_position([40.0, 30.0])
            .with_min_inner_size([720.0, 460.0])
            .with_title("depthmapX (Rust)")
            .with_icon(icon::egui_icon()),
        ..Default::default()
    };
    let mut initial = None;
    let mut vga_grid = None;
    let mut vga_mode = 0usize;
    let mut unit = None;
    let mut mesh = None;
    let mut points = None;
    let mut it = std::env::args().skip(1);
    while let Some(a) = it.next() {
        match a.as_str() {
            // the grid is a length in metres, like everywhere else in the UI
            "--vga" => vga_grid = it.next().and_then(|v| v.parse::<f32>().ok()),
            "--unit" => unit = it.next().and_then(|v| dmx_core::units::Unit::parse(&v)),
            "--mesh" => mesh = it.next().map(std::path::PathBuf::from),
            "--points" => points = it.next().map(std::path::PathBuf::from),
            "--vga-mode" => {
                vga_mode = match it.next().as_deref() {
                    Some("local") => 1,
                    Some("metric") => 2,
                    _ => 0,
                }
            }
            s if !s.starts_with('-') => initial = Some(std::path::PathBuf::from(s)),
            _ => {}
        }
    }
    let vga = vga_grid.map(|g| (g, vga_mode));
    eframe::run_native(
        "depthmapX (Rust)",
        options,
        Box::new(move |_cc| Ok(Box::new(Gui::new(initial, vga, unit, mesh, points)))),
    )
}
