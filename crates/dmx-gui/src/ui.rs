//! Rendering and interaction for the dmx desktop UI.

use std::path::{Path, PathBuf};

use eframe::egui;
use egui::{Align2, Color32, FontId, Pos2, Rect, Sense, Stroke, Vec2};

use dmx_core::geom::{Point2f, Region};
use dmx_core::units::{format_area, format_length, round_length_at_least, Scale, Unit};

use crate::app::{DmxApp, Layer, MapKind, Shot, SnapKind, Tool};
use crate::ramp::Ramp;

/// Paint a normalised value with the user's chosen ramp.
fn ramp_colour(ramp: Ramp, t: f32) -> Color32 {
    let [r, g, b] = ramp.color(t);
    Color32::from_rgb(r, g, b)
}

fn layer_color(kind: MapKind) -> Color32 {
    let [r, g, b] = DmxApp::layer_rgb(kind);
    Color32::from_rgb(r, g, b)
}

/// Colours that follow the light / dark choice.
#[derive(Clone, Copy)]
struct Palette {
    canvas: Color32,
    grid: Color32,
    hud: Color32,
    panel: Color32,
    border: Color32,
    region: Color32,
}

impl Palette {
    fn of(dark: bool) -> Palette {
        if dark {
            Palette {
                canvas: Color32::from_rgb(24, 26, 30),
                grid: Color32::from_gray(45),
                hud: Color32::from_gray(185),
                panel: Color32::from_rgb(38, 40, 46),
                border: Color32::from_gray(64),
                region: Color32::from_rgb(255, 205, 80),
            }
        } else {
            Palette {
                canvas: Color32::from_rgb(250, 250, 247),
                grid: Color32::from_gray(214),
                hud: Color32::from_gray(70),
                panel: Color32::from_rgb(241, 241, 238),
                border: Color32::from_gray(190),
                region: Color32::from_rgb(196, 84, 0),
            }
        }
    }
}


#[derive(Clone, Copy)]
struct Camera {
    rect: Rect,
    scale: f64,
    origin: Pos2,
    centre: Point2f,
}

impl Camera {
    fn to_screen(&self, p: Point2f) -> Pos2 {
        Pos2::new(
            self.origin.x + (p.x - self.centre.x) as f32 * self.scale as f32,
            self.origin.y - (p.y - self.centre.y) as f32 * self.scale as f32,
        )
    }

    fn to_world(&self, p: Pos2) -> Point2f {
        Point2f::new(
            self.centre.x + (p.x - self.origin.x) as f64 / self.scale,
            self.centre.y - (p.y - self.origin.y) as f64 / self.scale,
        )
    }
}

/// In-app file browser (no native dialogs, so the crate stays pure Rust).
pub struct Browser {
    pub open: bool,
    pub dir: PathBuf,
    pub entries: Vec<(String, bool)>,
    pub path_edit: String,
    pub error: String,
}

impl Browser {
    pub fn new(dir: PathBuf) -> Self {
        let mut b = Browser {
            open: false,
            dir: dir.clone(),
            entries: Vec::new(),
            path_edit: dir.to_string_lossy().to_string(),
            error: String::new(),
        };
        b.refresh();
        b
    }

    pub fn refresh(&mut self) {
        self.entries.clear();
        self.error.clear();
        match std::fs::read_dir(&self.dir) {
            Ok(rd) => {
                for e in rd.flatten() {
                    let name = e.file_name().to_string_lossy().to_string();
                    let is_dir = e.file_type().map(|t| t.is_dir()).unwrap_or(false);
                    if is_dir {
                        self.entries.push((name, true));
                    } else {
                        let lower = name.to_ascii_lowercase();
                        if ["graph", "dxf", "shp", "geojson", "json", "csv", "tsv", "txt"]
                            .iter()
                            .any(|x| lower.ends_with(&format!(".{}", x)))
                        {
                            self.entries.push((name, false));
                        }
                    }
                }
                self.entries.sort_by(|a, b| (b.1, a.0.to_lowercase()).cmp(&(a.1, b.0.to_lowercase())));
            }
            Err(e) => self.error = format!("cannot read {}: {}", self.dir.display(), e),
        }
        self.path_edit = self.dir.to_string_lossy().to_string();
    }

    pub fn show(&mut self, ctx: &egui::Context) -> Option<PathBuf> {
        if !self.open {
            return None;
        }
        let mut open = true;
        let mut picked = None;
        egui::Window::new("Open file")
            .open(&mut open)
            .default_size([560.0, 420.0])
            .resizable(true)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    if ui.button("Up").clicked() {
                        if let Some(parent) = self.dir.parent() {
                            self.dir = parent.to_path_buf();
                            self.refresh();
                        }
                    }
                    let edit = ui.add(egui::TextEdit::singleline(&mut self.path_edit).desired_width(360.0));
                    let enter = ui.input(|i| i.key_pressed(egui::Key::Enter));
                    if ui.button("Go").clicked() || (edit.lost_focus() && enter) {
                        let p = PathBuf::from(self.path_edit.trim());
                        if p.is_dir() {
                            self.dir = p;
                            self.refresh();
                        } else if p.is_file() {
                            picked = Some(p);
                        }
                    }
                });
                ui.separator();
                if !self.error.is_empty() {
                    ui.colored_label(Color32::from_rgb(220, 80, 80), &self.error);
                }
                egui::ScrollArea::vertical().max_height(320.0).show(ui, |ui| {
                    let entries = self.entries.clone();
                    for (name, is_dir) in entries {
                        let label = if is_dir { format!("[dir]  {}", name) } else { format!("     {}", name) };
                        if ui.selectable_label(false, label).clicked() {
                            if is_dir {
                                self.dir = self.dir.join(&name);
                                self.refresh();
                            } else {
                                picked = Some(self.dir.join(&name));
                            }
                        }
                    }
                });
                ui.label("supported: .graph  .dxf  .shp  .geojson  .csv  .tsv");
            });
        if picked.is_some() || !open {
            self.open = false;
        }
        picked
    }
}

pub fn draw(ui: &mut egui::Ui, app: &mut DmxApp, browser: &mut Browser) {
    // only hand the theme to egui when the user changes it
    if app.theme_applied != Some(app.dark) {
        ui.ctx().set_visuals(if app.dark { egui::Visuals::dark() } else { egui::Visuals::light() });
        app.theme_applied = Some(app.dark);
    }
    let pal = Palette::of(app.dark);

    // a background analysis lands here, without blocking the window
    app.poll_job();
    if app.job.is_some() {
        ui.ctx().request_repaint();
    }

    // ---- undo / redo ----------------------------------------------------
    let (undo_hit, redo_hit) = ui.ctx().input_mut(|i| {
        // the shifted variant has to be checked first: it also matches Ctrl+Z
        let redo = i.consume_shortcut(&egui::KeyboardShortcut::new(
            egui::Modifiers::COMMAND.plus(egui::Modifiers::SHIFT),
            egui::Key::Z,
        )) || i.consume_shortcut(&egui::KeyboardShortcut::new(
            egui::Modifiers::COMMAND,
            egui::Key::Y,
        ));
        let undo = i.consume_shortcut(&egui::KeyboardShortcut::new(
            egui::Modifiers::COMMAND,
            egui::Key::Z,
        ));
        (undo, redo)
    });
    if undo_hit && app.undo() {
        app.log_line("undo");
    }
    if redo_hit && app.redo() {
        app.log_line("redo");
    }

    // ---- files dropped onto the window ---------------------------------
    let dropped: Vec<PathBuf> = ui.ctx().input(|i| {
        i.raw.dropped_files.iter().map(|f| f.path().to_path_buf()).collect()
    });
    for path in dropped {
        open_path(app, ui.ctx(), &path);
        app.log_line(format!("dropped {}", path.display()));
        browser.dir = app.default_dir();
        browser.refresh();
    }

    menu_bar(ui, app, browser);

    let avail = ui.available_size();
    let log_h = (avail.y * 0.12).clamp(40.0, 90.0);
    let body_h = (avail.y - log_h).max(40.0);
    let left_w = (avail.x * 0.20).clamp(140.0, 320.0);
    let right_w = (avail.x * 0.30).clamp(220.0, 480.0);
    let centre_w = (avail.x - left_w - right_w).max(80.0);

    ui.horizontal_top(|ui| {
        column(ui, left_w, body_h, true, pal, |ui| left_contents(ui, app));
        column(ui, centre_w, body_h, false, pal, |ui| central_contents(ui, app));
        column(ui, right_w, body_h, true, pal, |ui| right_contents(ui, app));
    });

    // how far a background VGA run has got, and how long it should take
    if let Some(job) = &app.job {
        let fraction = job.progress.clamp(0.0, 1.0);
        let elapsed = job.started.elapsed().as_secs_f32();
        egui::Frame::default()
            .fill(pal.panel)
            .stroke(Stroke::new(1.0, pal.border))
            .inner_margin(6.0)
            .show(ui, |ui| {
                ui.set_min_width((avail.x - 12.0).max(120.0));
                ui.horizontal(|ui| {
                    ui.label(&job.label);
                    ui.add(
                        egui::ProgressBar::new(fraction)
                            .desired_width(240.0)
                            .show_percentage(),
                    );
                    ui.label(format!("{:.0} s / ~{:.0} s", elapsed, job.estimate_s.max(1.0)));
                });
            });
    }

    egui::Frame::default()
        .fill(pal.panel)
        .stroke(Stroke::new(1.0, pal.border))
        .inner_margin(6.0)
        .show(ui, |ui| {
            ui.set_min_size(egui::vec2(avail.x - 12.0, log_h - 12.0));
            log_contents(ui, app);
        });

    // a file is being dragged over the window: say what will happen
    let hovering = ui.ctx().input(|i| !i.raw.hovered_files.is_empty());
    if hovering {
        let rect = ui.ctx().content_rect().shrink(6.0);
        let painter = ui.ctx().layer_painter(egui::LayerId::new(
            egui::Order::Foreground,
            egui::Id::unique("drop_hint"),
        ));
        painter.rect_filled(rect, 8.0, Color32::from_black_alpha(150));
        painter.rect_stroke(
            rect,
            8.0,
            Stroke::new(3.0, pal.region),
            egui::StrokeKind::Inside,
        );
        painter.text(
            rect.center(),
            Align2::CENTER_CENTER,
            "Drop to open  (.graph  .dxf  .shp  .geojson  .csv  .tsv)",
            FontId::proportional(20.0),
            Color32::WHITE,
        );
    }

    if let Some(path) = browser.show(ui.ctx()) {
        open_path(app, ui.ctx(), &path);
    }
}

/// One column of the three-pane layout.
fn column<R>(
    ui: &mut egui::Ui,
    width: f32,
    height: f32,
    border: bool,
    pal: Palette,
    f: impl FnOnce(&mut egui::Ui) -> R,
) -> R {
    let mut frame = egui::Frame::default().fill(pal.panel).inner_margin(6.0);
    if border {
        frame = frame.stroke(Stroke::new(1.0, pal.border));
    }
    ui.allocate_ui_with_layout(
        egui::vec2(width, height),
        egui::Layout::top_down(egui::Align::Min),
        |ui| {
            ui.set_width((width - 12.0).max(20.0));
            frame
                .show(ui, |ui| {
                    ui.set_width((width - 24.0).max(10.0));
                    ui.set_min_height((height - 24.0).max(10.0));
                    // without a cap a long attribute list grows the column and
                    // pushes the log strip out of the window
                    ui.set_max_height((height - 24.0).max(10.0));
                    f(ui)
                })
                .inner
        },
    )
    .inner
}

/// Load a file and frame it. Shared by the native dialog, the built-in
/// browser and drag and drop, so all three behave the same way.
fn open_path(app: &mut DmxApp, ctx: &egui::Context, path: &Path) {
    match app.load_path(path) {
        Ok(()) => {
            let size = ctx.content_rect().size();
            app.fit_view([size.x * 0.7, size.y * 0.8]);
        }
        Err(e) => app.log_line(format!("open failed: {} ({})", path.display(), e)),
    }
}

fn menu_bar(ui: &mut egui::Ui, app: &mut DmxApp, browser: &mut Browser) {
    egui::Panel::top("menu").show(ui, |ui| {
        ui.horizontal(|ui| {
            ui.menu_button("File", |ui| {
                if ui.button("New drawing").clicked() {
                    app.new_document();
                    ui.close();
                }
                if ui.button("Open...").clicked() {
                    // the system dialog: Explorer on Windows, Finder on macOS,
                    // the xdg portal on Linux. It starts where the last file was.
                    let picked = rfd::FileDialog::new()
                        .set_title("Open a map")
                        .add_filter("map or GIS file", &["graph", "dxf", "shp", "geojson", "json", "csv", "tsv", "txt"])
                        .add_filter("All files", &["*"])
                        .set_directory(app.default_dir())
                        .pick_file();
                    if let Some(path) = picked {
                        open_path(app, ui.ctx(), &path);
                    }
                    ui.close();
                }
                if ui.button("Browse in app...").clicked() {
                    browser.dir = app.default_dir();
                    browser.refresh();
                    browser.open = true;
                    ui.close();
                }
                if ui.button("Save active map as .graph...").clicked() {
                    let picked = rfd::FileDialog::new()
                        .set_title("Save as depthmapX graph")
                        .add_filter("depthmapX graph", &["graph"])
                        .set_directory(app.default_dir())
                        .set_file_name("map.graph")
                        .save_file();
                    if let Some(path) = picked {
                        match app.save_graph(&path) {
                            Ok(()) => app.log_line(format!("saved {}", path.display())),
                            Err(e) => app.log_line(format!("save failed: {}", e)),
                        }
                    }
                    ui.close();
                }
                if ui.button("Export active map as CSV").clicked() {
                    let out = app.default_dir().join("dmx_export.csv");
                    match app.export_active_csv(&out) {
                        Ok(()) => app.log_line(format!("exported {}", out.display())),
                        Err(e) => app.log_line(format!("export failed: {}", e)),
                    }
                    ui.close();
                }
                ui.separator();
                if ui.button("Quit").clicked() {
                    ui.ctx().send_viewport_cmd(egui::ViewportCommand::Close);
                }
            });
            ui.menu_button("Edit", |ui| {
                if ui
                    .add_enabled(app.can_undo(), egui::Button::new("Undo        Ctrl+Z"))
                    .clicked()
                {
                    if app.undo() {
                        app.log_line("undo");
                    }
                    ui.close();
                }
                if ui
                    .add_enabled(app.can_redo(), egui::Button::new("Redo        Ctrl+Y"))
                    .clicked()
                {
                    if app.redo() {
                        app.log_line("redo");
                    }
                    ui.close();
                }
            });
            ui.menu_button("View", |ui| {
                if ui.button("Fit to window").clicked() {
                    let size = ui.ctx().content_rect().size();
                    app.fit_view([size.x * 0.7, size.y * 0.8]);
                }
                ui.checkbox(&mut app.show_grid, "Grid");
                ui.separator();
                ui.radio_value(&mut app.dark, false, "Light theme");
                ui.radio_value(&mut app.dark, true, "Dark theme");
                ui.separator();
                if ui.button("Copy view to clipboard (300 dpi)").clicked() {
                    app.shot = Some(Shot::Clipboard(300));
                    ui.close();
                }
                if ui.button("Export view as PNG (300 dpi)...").clicked() {
                    app.shot = Some(Shot::File(300));
                    ui.close();
                }
            });
            ui.separator();
            ui.separator();
            if ui
                .selectable_label(app.draw.tool == Tool::Select, "Select")
                .clicked()
            {
                app.draw.tool = Tool::Select;
                app.draw.anchor = None;
            }
            if ui
                .selectable_label(app.draw.tool == Tool::Draw, "Draw")
                .on_hover_text("click to draw walls; Shift keeps them orthogonal, Esc ends the chain")
                .clicked()
            {
                app.draw.tool = Tool::Draw;
                app.log_line("draw: click the first point, Shift for ortho, Esc to end");
            }
            ui.separator();
            let theme = if app.dark { "Light" } else { "Dark" };
            if ui.button(theme).on_hover_text("switch light / dark theme").clicked() {
                app.dark = !app.dark;
            }
            ui.menu_button("Analyze", |ui| {
                if ui.button("Axial analysis").clicked() {
                    if let Err(e) = app.run_axial() {
                        app.log_line(format!("axial failed: {}", e));
                    }
                }
                if ui.button("Segment analysis").clicked() {
                    if let Err(e) = app.run_segment() {
                        app.log_line(format!("segment failed: {}", e));
                    }
                }
                if ui.button("VGA").clicked() {
                    if let Err(e) = app.run_vga() {
                        app.log_line(format!("vga failed: {}", e));
                    }
                }
                if ui.button("Pick isovist point").clicked() {
                    app.analysis.pick_point = true;
                    app.log_line("click on the map to place the isovist origin");
                }
            });
            ui.menu_button("Help", |ui| {
                ui.label(format!("dmx-gui {}", dmx_core::VERSION));
                ui.label("Pure-Rust depthmapX engine UI (egui).");
            });
            ui.separator();
            ui.label(&app.status);
        });
    });
}

fn left_contents(ui: &mut egui::Ui, app: &mut DmxApp) {
    ui.heading("Maps");
    ui.separator();
    let mut remove = None;
    egui::ScrollArea::vertical().id_salt("maps_scroll").max_height(ui.available_height() - 170.0).show(ui, |ui| {
        for (i, layer) in app.layers.iter_mut().enumerate() {
            ui.horizontal(|ui| {
                let mut vis = layer.visible();
                if ui.checkbox(&mut vis, "").changed() {
                    layer.set_visible(vis);
                }
                let mut label = layer.name().to_string();
                match layer {
                    Layer::Shapes(l) => label.push_str(&format!(" [{}]", l.kind.label())),
                    Layer::Points(_) => label.push_str(" [vga]"),
                }
                let label = if label.chars().count() > 26 {
                    let short: String = label.chars().take(23).collect();
                    format!("{}...", short)
                } else {
                    label
                };
                if ui.selectable_label(app.active == i, label).clicked() {
                    app.active = i;
                }
            });
        }
    });
    ui.separator();
    match app.layers.get(app.active) {
        Some(Layer::Shapes(l)) => {
            ui.label(format!("type: {}", l.kind.label()));
            ui.label(format!("shapes: {}", l.map.shape_count()));
            ui.label(format!("columns: {}", l.map.attributes.column_count()));
            ui.label(format!(
                "extent: {} x {}",
                format_length(app.units.to_metres(l.map.region.width())),
                format_length(app.units.to_metres(l.map.region.height()))
            ));
        }
        Some(Layer::Points(l)) => {
            ui.label("type: vga grid");
            ui.label(format!("filled points: {}", l.map.filled_count()));
            ui.label(format!("columns: {}", l.map.attributes.column_count()));
        }
        None => {
            ui.label("no map loaded");
        }
    }
    ui.separator();
    ui.horizontal(|ui| {
        if ui.button("Fit").clicked() {
            let size = ui.ctx().content_rect().size();
            app.fit_view([size.x * 0.6, size.y * 0.8]);
        }
        if ui.button("Remove").clicked() {
            remove = Some(app.active);
        }
    });
    if let Some(i) = remove {
        if i < app.layers.len() {
            app.mark();
            app.layers.remove(i);
            app.active = app.active.min(app.layers.len().saturating_sub(1));
        }
    }
}

fn right_contents(ui: &mut egui::Ui, app: &mut DmxApp) {
    ui.heading("Analysis");
    ui.separator();
    egui::Grid::new("params").num_columns(2).spacing([8.0, 6.0]).show(ui, |ui| {
        ui.label("Drawing unit");
        egui::ComboBox::from_id_salt("unit")
            .selected_text(app.units.unit.label())
            .show_ui(ui, |ui| {
                for u in Unit::ALL {
                    if ui.selectable_label(app.units.unit == u, u.label()).clicked() {
                        app.units = Scale::new(u);
                        // a hand made choice stops the automatic detection
                        app.unit_manual = true;
                    }
                }
            });
        ui.end_row();
        ui.label("Colour");
        egui::ComboBox::from_id_salt("ramp")
            .selected_text(app.ramp.label())
            .show_ui(ui, |ui| {
                for ramp in Ramp::ALL {
                    ui.selectable_value(&mut app.ramp, ramp, ramp.label());
                }
            });
        ui.end_row();
        ui.label("Radii");
        ui.text_edit_singleline(&mut app.analysis.radii);
        ui.end_row();
        ui.label("Weight");
        egui::ComboBox::from_id_salt("weight")
            .selected_text(["Angular", "Topological", "Metric"][app.analysis.seg_weight.min(2)])
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut app.analysis.seg_weight, 0, "Angular");
                ui.selectable_value(&mut app.analysis.seg_weight, 1, "Topological");
                ui.selectable_value(&mut app.analysis.seg_weight, 2, "Metric");
            });
        ui.end_row();
        // the grid is entered in metres and never smaller than 0.1 m
        ui.label("VGA grid");
        ui.horizontal(|ui| {
            ui.add(
                egui::DragValue::new(&mut app.analysis.grid_m)
                    .speed(0.05)
                    .range(DmxApp::MIN_GRID_M as f32..=1000.0)
                    .suffix(" m"),
            );
            if ui.button("1 unit").on_hover_text("one drawing unit, the finest grid").clicked() {
                app.analysis.grid_m =
                    (app.units.to_metres(1.0) as f32).max(DmxApp::MIN_GRID_M as f32);
            }
        });
        ui.end_row();
        ui.label("VGA mode");
        egui::ComboBox::from_id_salt("vgamode")
            .selected_text(["Visual global", "Visual local", "Metric"][app.analysis.vga_mode.min(2)])
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut app.analysis.vga_mode, 0, "Visual global");
                ui.selectable_value(&mut app.analysis.vga_mode, 1, "Visual local");
                ui.selectable_value(&mut app.analysis.vga_mode, 2, "Metric");
            });
        ui.end_row();
        ui.label("VGA radius");
        ui.text_edit_singleline(&mut app.analysis.vga_radius);
        ui.end_row();
        ui.label("VGA space");
        ui.horizontal(|ui| {
            if ui
                .button("Pick space")
                .on_hover_text("click a space on the plan: VGA fills only the connected region around it")
                .clicked()
            {
                app.analysis.seed_mode = true;
                app.log_line("click the space you want to analyse");
            }
            if ui.button("Box").on_hover_text("click two corners, or drag a box").clicked() {
                app.analysis.region_mode = true;
                app.analysis.region_anchor = None;
                app.log_line("VGA region: click the first corner, or drag a box");
            }
            if ui.button("Clear").clicked() {
                app.analysis.vga_region = None;
                app.analysis.region_mode = false;
                app.analysis.region_anchor = None;
                app.analysis.vga_seed = None;
                app.analysis.seed_mode = false;
            }
        });
        ui.end_row();
    });
    if let Some(r) = app.analysis.vga_region {
        ui.label(format!(
            "grid limited to {} x {}",
            format_length(app.units.to_metres(r.width())),
            format_length(app.units.to_metres(r.height()))
        ));
    }
    ui.horizontal(|ui| {
        ui.checkbox(&mut app.analysis.choice, "Choice");
        ui.checkbox(&mut app.analysis.full, "Full");
        ui.checkbox(&mut app.analysis.local, "Control");
    });
    ui.checkbox(&mut app.analysis.degrees, "Segment radii in degrees");
    ui.separator();
    ui.horizontal(|ui| {
        if ui.button("Run axial").clicked() {
            if let Err(e) = app.run_axial() {
                app.log_line(format!("axial failed: {}", e));
            }
        }
        if ui.button("Run segment").clicked() {
            if let Err(e) = app.run_segment() {
                app.log_line(format!("segment failed: {}", e));
            }
        }
    });
    ui.horizontal(|ui| {
        if ui.button("Run VGA").clicked() {
            if let Err(e) = app.run_vga() {
                app.log_line(format!("vga failed: {}", e));
            }
        }
        if ui.button("Pick isovist").clicked() {
            app.analysis.pick_point = true;
        }
    });
    if let Some(iso) = &app.isovist {
        let k = app.units.metres_per_unit();
        ui.separator();
        ui.label(format!(
            "isovist  area {}   perimeter {}   occlusivity {}",
            format_area(iso.area * k * k),
            format_length(iso.perimeter * k),
            format_length(iso.occluded_perimeter * k)
        ));
    }
    ui.separator();
    attributes_ui(ui, app);
}

fn attributes_ui(ui: &mut egui::Ui, app: &mut DmxApp) {
    ui.heading("Attributes");
    let mut pick: Option<usize> = None;
    let mut rows: Vec<Vec<String>> = Vec::new();
    // Assigned by both the shape and the point branch; the third arm returns early.
    let headers: Vec<String>;
    let active = app.active;
    match app.layers.get(active) {
        Some(Layer::Shapes(l)) => {
            egui::ScrollArea::vertical().id_salt("shape_cols").max_height(150.0).show(ui, |ui| {
                for i in 0..l.map.attributes.column_count() {
                    let s = l.map.attributes.stats(i);
                    let label = format!("{}  [{:.3} .. {:.3}]", l.map.attributes.column_name(i), s.min, s.max);
                    if ui.selectable_label(l.color_attr == Some(i), label).clicked() {
                        pick = Some(i);
                    }
                }
            });
            headers = std::iter::once("Ref".to_string())
                .chain(l.map.attributes.columns().iter().map(|c| c.name.clone()))
                .collect();
            for (key, _) in l.map.shapes.iter().take(400) {
                let mut row = vec![key.to_string()];
                for c in 0..l.map.attributes.column_count() {
                    row.push(l.map.attributes.get(*key, c).as_str());
                }
                rows.push(row);
            }
        }
        Some(Layer::Points(l)) => {
            egui::ScrollArea::vertical().id_salt("point_cols").max_height(150.0).show(ui, |ui| {
                for i in 0..l.map.attributes.column_count() {
                    let s = l.map.attributes.stats(i);
                    let label = format!("{}  [{:.3} .. {:.3}]", l.map.attributes.column_name(i), s.min, s.max);
                    if ui.selectable_label(l.color_attr == Some(i), label).clicked() {
                        pick = Some(i);
                    }
                }
            });
            headers = std::iter::once("Ref".to_string())
                .chain(l.map.attributes.columns().iter().map(|c| c.name.clone()))
                .collect();
            for idx in l.map.filled_indices().into_iter().take(400) {
                let mut row = vec![idx.to_string()];
                for c in 0..l.map.attributes.column_count() {
                    row.push(l.map.attributes.get(idx as i32, c).as_str());
                }
                rows.push(row);
            }
        }
        None => {
            ui.label("no map selected");
            return;
        }
    }
    if let Some(i) = pick {
        match app.layers.get_mut(active) {
            Some(Layer::Shapes(l)) => l.color_attr = if l.color_attr == Some(i) { None } else { Some(i) },
            Some(Layer::Points(l)) => l.color_attr = if l.color_attr == Some(i) { None } else { Some(i) },
            None => {}
        }
    }
    ui.separator();
    if !headers.is_empty() {
        egui::ScrollArea::both().id_salt("attr_scroll").max_height(250.0).show(ui, |ui| {
            egui::Grid::new("attr_table").striped(true).show(ui, |ui| {
                for h in &headers {
                    ui.label(egui::RichText::new(h).strong());
                }
                ui.end_row();
                for row in &rows {
                    for cell in row {
                        ui.label(cell);
                    }
                    ui.end_row();
                }
            });
        });
    }
}

fn log_contents(ui: &mut egui::Ui, app: &mut DmxApp) {
    egui::ScrollArea::vertical().id_salt("log_scroll").max_height(ui.available_height()).stick_to_bottom(true).show(ui, |ui| {
        for line in app.log.iter().rev().take(20).rev() {
            ui.label(line);
        }
    });
}

fn central_contents(ui: &mut egui::Ui, app: &mut DmxApp) {
    let pal = Palette::of(app.dark);
    {
        let size = ui.available_size();
        let (response, painter) = ui.allocate_painter(size, Sense::click_and_drag());
        let rect = response.rect;
        if app.pending_fit && rect.width() > 10.0 && rect.height() > 10.0 {
            app.fit_view([rect.width(), rect.height()]);
            app.pending_fit = false;
        }
        painter.rect_filled(rect, egui::CornerRadius::ZERO, pal.canvas);

        // ---- screenshots at 300 dpi ----------------------------------------
        // Ctrl+C copies the view (no UI chrome) to the clipboard as an image.
        let copy_hit = ui.ctx().memory(|m| m.focused().is_none())
            && ui.input_mut(|i| {
                i.consume_shortcut(&egui::KeyboardShortcut::new(
                    egui::Modifiers::COMMAND,
                    egui::Key::C,
                ))
            });
        let request = if copy_hit { Some(Shot::Clipboard(300)) } else { app.shot.take() };
        if let Some(shot) = request {
            let dpi = match shot {
                Shot::Clipboard(dpi) | Shot::File(dpi) => dpi,
            };
            let raster = app.render_view(
                [rect.width(), rect.height()],
                dpi,
                [pal.canvas.r(), pal.canvas.g(), pal.canvas.b()],
                [pal.grid.r(), pal.grid.g(), pal.grid.b()],
            );
            match shot {
                Shot::Clipboard(_) => {
                    let image = egui::ColorImage::from_rgba_unmultiplied(
                        [raster.width, raster.height],
                        &raster.pixels,
                    );
                    ui.ctx().copy_image(image);
                    app.log_line(format!(
                        "copied the view to the clipboard: {} x {} px at {} dpi",
                        raster.width, raster.height, dpi
                    ));
                }
                Shot::File(_) => {
                    let picked = rfd::FileDialog::new()
                        .set_title("Export the view as PNG")
                        .add_filter("PNG image", &["png"])
                        .set_directory(app.default_dir())
                        .set_file_name("view.png")
                        .save_file();
                    if let Some(path) = picked {
                        match raster.png(dpi) {
                            Ok(bytes) => match std::fs::write(&path, bytes) {
                                Ok(()) => app.log_line(format!(
                                    "wrote {} ({} x {} px at {} dpi)",
                                    path.display(),
                                    raster.width,
                                    raster.height,
                                    dpi
                                )),
                                Err(e) => app.log_line(format!("write failed: {}", e)),
                            },
                            Err(e) => app.log_line(format!("png failed: {}", e)),
                        }
                    }
                }
            }
        }

        // ---- input ---------------------------------------------------------
        let panning = response.dragged_by(egui::PointerButton::Middle)
            || (response.dragged_by(egui::PointerButton::Primary) && ui.input(|i| i.modifiers.shift));
        if panning {
            let d = response.drag_delta();
            app.view.centre.x -= d.x as f64 / app.view.scale;
            app.view.centre.y += d.y as f64 / app.view.scale;
        }

        // ---- VGA region picking --------------------------------------------
        let picking = app.analysis.region_mode;
        if picking {
            let cam = Camera { rect, scale: app.view.scale, origin: rect.center(), centre: app.view.centre };
            if response.drag_started_by(egui::PointerButton::Primary) {
                if let Some(p) = response.interact_pointer_pos() {
                    app.analysis.region_anchor = Some(cam.to_world(p));
                }
            }
            if response.drag_stopped_by(egui::PointerButton::Primary) {
                if let (Some(a), Some(p)) = (app.analysis.region_anchor, response.interact_pointer_pos()) {
                    app.set_vga_region(Region::spanning(a, cam.to_world(p)));
                }
            }
            if response.clicked() {
                if let Some(p) = response.interact_pointer_pos() {
                    let world = cam.to_world(p);
                    match app.analysis.region_anchor {
                        None => {
                            app.analysis.region_anchor = Some(world);
                            app.log_line("VGA region: click the opposite corner");
                        }
                        Some(a) => app.set_vga_region(Region::spanning(a, world)),
                    }
                }
            }
        }
        if response.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll.abs() > 0.01 {
                if let Some(pointer) = response.hover_pos() {
                    let cam = Camera { rect, scale: app.view.scale, origin: rect.center(), centre: app.view.centre };
                    let before = cam.to_world(pointer);
                    app.view.scale = (app.view.scale * (scroll as f64 * 0.0015).exp()).clamp(1e-6, 1e6);
                    let cam2 = Camera { rect, scale: app.view.scale, origin: rect.center(), centre: app.view.centre };
                    let after = cam2.to_world(pointer);
                    app.view.centre.x += before.x - after.x;
                    app.view.centre.y += before.y - after.y;
                }
            }
        }
        // ---- pick the space to analyse -------------------------------------
        let seeding = app.analysis.seed_mode;
        if seeding && response.clicked() {
            if let Some(pointer) = response.interact_pointer_pos() {
                let cam = Camera { rect, scale: app.view.scale, origin: rect.center(), centre: app.view.centre };
                let world = cam.to_world(pointer);
                app.set_vga_seed(world);
                // a click on the plan is a request to analyse that space
                if let Err(e) = app.run_vga() {
                    app.log_line(format!("vga failed: {}", e));
                }
            }
        }
        // ---- drawing tool ---------------------------------------------------
        let drawing = app.draw.tool == Tool::Draw;
        if drawing {
            let cam = Camera { rect, scale: app.view.scale, origin: rect.center(), centre: app.view.centre };
            let tolerance = 8.0 / app.view.scale.max(1e-9);
            let step = DmxApp::grid_step(app.view.scale);
            let ortho = ui.input(|i| i.modifiers.shift);
            match response.hover_pos().or_else(|| response.interact_pointer_pos()) {
                Some(pointer) => {
                    let world = cam.to_world(pointer);
                    let (at, kind) = app.snap(world, tolerance, step, ortho);
                    app.draw.preview = Some(at);
                    app.draw.snap = kind;
                }
                None => {
                    app.draw.preview = None;
                    app.draw.snap = SnapKind::None;
                }
            }
            if response.clicked() {
                if let Some(at) = app.draw.preview {
                    app.draw_click(at);
                }
            }
            if ui.input(|i| i.key_pressed(egui::Key::Escape)) {
                app.draw.anchor = None;
            }
        }

        if response.clicked() && !picking && !seeding && !drawing {
            if let Some(pointer) = response.interact_pointer_pos() {
                let cam = Camera { rect, scale: app.view.scale, origin: rect.center(), centre: app.view.centre };
                let world = cam.to_world(pointer);
                if app.analysis.pick_point {
                    app.analysis.pick_point = false;
                    app.analysis.isovist_point = Some(world);
                    if let Err(e) = app.run_isovist(world) {
                        app.log_line(format!("isovist failed: {}", e));
                    }
                } else {
                    let tol = 6.0 / app.view.scale.max(1e-9);
                    match app.pick_line(world, tol) {
                        Some(key) => {
                            app.selected = Some(key);
                            app.log_line(format!("selected shape {}", key));
                        }
                        None => app.selected = None,
                    }
                }
            }
        }

        // ---- render --------------------------------------------------------
        let cam = Camera { rect, scale: app.view.scale, origin: rect.center(), centre: app.view.centre };
        if app.show_grid {
            draw_grid(&painter, &cam, pal);
        }
        for (idx, layer) in app.layers.iter().enumerate() {
            if !layer.visible() {
                continue;
            }
            let active = idx == app.active;
            match layer {
                Layer::Shapes(l) => {
                    let (mn, mx) = match l.color_attr {
                        Some(c) => {
                            let s = l.map.attributes.stats(c);
                            (s.min, if s.max > s.min { s.max } else { s.min + 1.0 })
                        }
                        None => (0.0, 1.0),
                    };
                    let base = layer_color(l.kind);
                    for (key, shape) in &l.map.shapes {
                        let value = l.color_attr.and_then(|c| {
                            let v = l.map.attributes.get(*key, c);
                            if v.is_none() { None } else { Some(v.as_f64()) }
                        });
                        let color = match value {
                            Some(v) => ramp_colour(app.ramp, ((v - mn) / (mx - mn)) as f32),
                            None => base,
                        };
                        let selected = app.selected == Some(*key) && active;
                        let stroke = Stroke::new(
                            if selected { 3.0 } else if active { 1.6 } else { 1.0 },
                            if selected { Color32::from_rgb(255, 240, 120) } else { color },
                        );
                        if shape.is_line() {
                            let seg = shape.get_line();
                            painter.line_segment([cam.to_screen(seg.a), cam.to_screen(seg.b)], stroke);
                        } else if shape.is_point() {
                            painter.circle_filled(cam.to_screen(shape.get_point()), if active { 2.5 } else { 2.0 }, color);
                        } else if shape.points.len() >= 2 {
                            let pts: Vec<Pos2> = shape.points.iter().map(|p| cam.to_screen(*p)).collect();
                            for w in pts.windows(2) {
                                painter.line_segment([w[0], w[1]], stroke);
                            }
                            if shape.is_poly() {
                                painter.line_segment([*pts.last().unwrap(), pts[0]], stroke);
                            }
                        }
                    }
                }
                Layer::Points(l) => {
                    let (mn, mx) = match l.color_attr {
                        Some(c) => {
                            let s = l.map.attributes.stats(c);
                            (s.min, if s.max > s.min { s.max } else { s.min + 1.0 })
                        }
                        None => (0.0, 1.0),
                    };
                    for idx in l.map.filled_indices() {
                        let (c, r) = l.map.col_row(idx);
                        let p = l.map.point_location(c, r);
                        let color = match l.color_attr {
                            Some(col) => ramp_colour(
                                app.ramp,
                                ((l.map.attributes.get_f64(idx as i32, col)) - mn) as f32 / (mx - mn) as f32,
                            ),
                            None => Color32::from_rgb(200, 200, 120),
                        };
                        painter.circle_filled(cam.to_screen(p), if active { 3.0 } else { 2.0 }, color);
                    }
                }
            }
        }
        if let Some(iso) = &app.isovist {
            for w in iso.polygon.windows(2) {
                painter.line_segment(
                    [cam.to_screen(w[0]), cam.to_screen(w[1])],
                    Stroke::new(1.5, Color32::from_rgb(255, 120, 220)),
                );
            }
            painter.circle_filled(cam.to_screen(iso.centre), 4.0, Color32::from_rgb(255, 120, 220));
        }

        // the segment being drawn, and what the pointer is snapping to
        if app.draw.tool == Tool::Draw {
            if let (Some(anchor), Some(preview)) = (app.draw.anchor, app.draw.preview) {
                painter.line_segment(
                    [cam.to_screen(anchor), cam.to_screen(preview)],
                    Stroke::new(1.5, pal.region),
                );
                painter.circle_filled(cam.to_screen(anchor), 3.0, pal.region);
            }
            if let Some(preview) = app.draw.preview {
                let colour = match app.draw.snap {
                    SnapKind::Endpoint => Color32::from_rgb(255, 120, 120),
                    SnapKind::Edge => Color32::from_rgb(120, 220, 255),
                    SnapKind::Grid => Color32::from_rgb(160, 160, 160),
                    SnapKind::Ortho => Color32::from_rgb(150, 240, 150),
                    SnapKind::None => pal.region,
                };
                painter.rect_stroke(
                    Rect::from_center_size(cam.to_screen(preview), Vec2::splat(10.0)),
                    egui::CornerRadius::ZERO,
                    Stroke::new(1.5, colour),
                    egui::StrokeKind::Middle,
                );
            }
        }

        // where the analysed space was picked
        if let Some(seed) = app.analysis.vga_seed {
            let c = cam.to_screen(seed);
            painter.circle_stroke(c, 7.0, Stroke::new(2.0, pal.region));
            painter.line_segment([c - Vec2::new(11.0, 0.0), c + Vec2::new(11.0, 0.0)], Stroke::new(1.0, pal.region));
            painter.line_segment([c - Vec2::new(0.0, 11.0), c + Vec2::new(0.0, 11.0)], Stroke::new(1.0, pal.region));
        }

        // the VGA selection, plus a rubber band while it is being picked
        if let Some(r) = app.analysis.vga_region {
            draw_region(&painter, &cam, pal, &r, app.units);
        }
        if app.analysis.region_mode {
            if let (Some(a), Some(hover)) = (app.analysis.region_anchor, response.hover_pos()) {
                let rr = Rect::from_two_pos(cam.to_screen(a), hover);
                painter.rect_stroke(
                    rr,
                    egui::CornerRadius::ZERO,
                    Stroke::new(1.0, pal.region),
                    egui::StrokeKind::Inside,
                );
            }
        }

        draw_scale_bar(&painter, &cam, pal, app.units);

        let hint = if app.job.is_some() {
            "  [analysing on a background thread, the window stays usable]"
        } else if app.draw.tool == Tool::Draw {
            "  [draw: click to place points, Shift = ortho, Esc = end chain]"
        } else if app.analysis.seed_mode {
            "  [click a space to analyse only its connected region]"
        } else if app.analysis.region_mode {
            "  [click two corners or drag a box to limit the VGA area]"
        } else if app.analysis.pick_point {
            "  [click to place the isovist origin]"
        } else {
            ""
        };
        if !hint.is_empty() {
            painter.text(
                rect.left_top() + Vec2::new(8.0, 6.0),
                Align2::LEFT_TOP,
                hint,
                FontId::proportional(12.0),
                pal.hud,
            );
        }
    }
}

/// Rectangle of the VGA selection, labelled with its metric size.
fn draw_region(painter: &egui::Painter, cam: &Camera, pal: Palette, r: &Region, units: Scale) {
    let rr = Rect::from_two_pos(cam.to_screen(r.bottom_left), cam.to_screen(r.top_right));
    painter.rect_stroke(
        rr,
        egui::CornerRadius::ZERO,
        Stroke::new(1.5, pal.region),
        egui::StrokeKind::Outside,
    );
    painter.text(
        rr.left_top() + Vec2::new(0.0, -4.0),
        Align2::LEFT_BOTTOM,
        format!(
            "{} x {}",
            format_length(units.to_metres(r.width())),
            format_length(units.to_metres(r.height()))
        ),
        FontId::proportional(12.0),
        pal.region,
    );
}

/// A scale bar in the bottom left corner, drawn in the drawing unit the user
/// picked, so the bar and the unit menu never disagree.
fn draw_scale_bar(painter: &egui::Painter, cam: &Camera, pal: Palette, units: Scale) {
    if !(cam.scale > 0.0) {
        return;
    }
    let units_per_px = 1.0 / cam.scale;
    // a round number of *drawing units*, which is what the file is measured in
    let span = round_length_at_least(120.0 * units_per_px);
    if !(span > 0.0) {
        return;
    }
    let px = (span / units_per_px) as f32;
    if !px.is_finite() || px < 8.0 {
        return;
    }
    let base = Pos2::new(cam.rect.left() + 18.0, cam.rect.bottom() - 20.0);
    let end = Pos2::new(base.x + px, base.y);
    let stroke = Stroke::new(2.0, pal.hud);
    painter.line_segment([base, end], stroke);
    painter.line_segment([Pos2::new(base.x, base.y - 5.0), Pos2::new(base.x, base.y + 5.0)], stroke);
    painter.line_segment([Pos2::new(end.x, end.y - 5.0), Pos2::new(end.x, end.y + 5.0)], stroke);
    painter.text(
        Pos2::new(base.x, base.y - 8.0),
        Align2::LEFT_BOTTOM,
        format!("{} {}", dmx_core::attr::format_float(span), units.unit.label()),
        FontId::proportional(12.0),
        pal.hud,
    );
}

fn draw_grid(painter: &egui::Painter, cam: &Camera, pal: Palette) {
    let rect = cam.rect;
    // the same step the drawing tool snaps to, so a snap lands on a line
    let step = DmxApp::grid_step(cam.scale);
    if step <= 0.0 || !step.is_finite() {
        return;
    }
    let left = cam.to_world(rect.left_top()).x;
    let top = cam.to_world(rect.left_top()).y;
    let right = cam.to_world(rect.right_bottom()).x;
    let bottom = cam.to_world(rect.right_bottom()).y;
    let stroke = Stroke::new(1.0, pal.grid);
    let mut x = (left / step).floor() * step;
    while x <= right {
        let sx = cam.to_screen(Point2f::new(x, 0.0)).x;
        painter.line_segment([Pos2::new(sx, rect.top()), Pos2::new(sx, rect.bottom())], stroke);
        x += step;
    }
    let mut y = (bottom / step).floor() * step;
    while y <= top {
        let sy = cam.to_screen(Point2f::new(0.0, y)).y;
        painter.line_segment([Pos2::new(rect.left(), sy), Pos2::new(rect.right(), sy)], stroke);
        y += step;
    }
}
