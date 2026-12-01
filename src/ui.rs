//! Main CarveForge Studio window (eframe::App) and 3D import orientation dialog.

use std::fs;
use std::path::PathBuf;

use egui::{
    CentralPanel, Color32, ColorImage, Context, Pos2, Rect, RichText, ScrollArea, SidePanel,
    TextureHandle, TextureOptions, TopBottomPanel, Window,
};

use crate::canvas2d::{Canvas2DState, DrawTool};
use crate::gcode::{generate_gcode, DIALECTS};
use crate::geometry::recalculate_all_toolpaths;
use crate::importers::{
    build_model3d_from_triangles, import_dxf_file, import_svg_file, load_3d_triangles,
    reset_3d_model_orientation, rotate_3d_model, IDENTITY_MAT3,
};
use crate::machine_ui::MachineControlUI;
use crate::models::{
    clone_state_for_undo, create_blank_project, create_demo_project, new_id, project_from_json,
    project_to_json, Model3D, ProjectState, ToolBit, Toolpath,
};
use crate::preview3d::{Preview3DRenderer, Preview3DState, SimMode};
use crate::sender::CNCController;
use crate::themes::{get_theme, THEMES};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ViewMode {
    TwoD,
    Split,
    ThreeD,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum InspectorTab {
    Job,
    Vectors,
    Models3D,
    Tools,
    Toolpaths,
    GCode,
}

struct Pending3DImport {
    model: Model3D,
    preview_tex: Option<TextureHandle>,
    tex_dirty: bool,
}

pub struct CarveForgeStudio {
    pub state: ProjectState,
    undo_stack: Vec<ProjectState>,
    redo_stack: Vec<ProjectState>,
    view_mode: ViewMode,
    theme_id: String,
    tab: InspectorTab,
    canvas2d: Canvas2DState,
    preview3d_state: Preview3DState,
    preview3d: Preview3DRenderer,
    controller: CNCController,
    machine_ui: MachineControlUI,
    pending_3d: Option<Pending3DImport>,
    gcode_preview: String,
    status_text: String,
    last_clicked_shape_idx: Option<usize>,
    scale_dialog_open: bool,
    scale_lock_aspect: bool,
    scale_pct_input: f64,
    m3d_drag_undo_active: bool,
    show_startup_dialog: bool,
    // Screenshot automation
    screenshot_path: Option<PathBuf>,
    frame_count: u32,
    screenshot_requested: bool,
}

impl CarveForgeStudio {
    pub fn new(initial_view: ViewMode, screenshot_path: Option<PathBuf>) -> Self {
        let is_screenshot = screenshot_path.is_some();
        let mut state = if is_screenshot {
            create_demo_project()
        } else {
            create_blank_project()
        };
        recalculate_all_toolpaths(&mut state);
        let gcode_preview = generate_gcode(&state).primary_text().to_string();
        let mut preview3d_state = Preview3DState::default();
        preview3d_state.reset_view(state.job.width_mm as f32, state.job.height_mm as f32);

        Self {
            state,
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
            view_mode: initial_view,
            theme_id: "charcoal".into(),
            tab: InspectorTab::Toolpaths,
            canvas2d: Canvas2DState::default(),
            preview3d_state,
            preview3d: Preview3DRenderer::default(),
            controller: CNCController::new(),
            machine_ui: MachineControlUI::default(),
            pending_3d: None,
            gcode_preview,
            status_text: if is_screenshot {
                "Ready — Default_Cut.svg demo loaded.".into()
            } else {
                "Welcome to CarveForge — choose Load Demo or Blank Scene.".into()
            },
            last_clicked_shape_idx: None,
            scale_dialog_open: false,
            scale_lock_aspect: true,
            scale_pct_input: 100.0,
            m3d_drag_undo_active: false,
            show_startup_dialog: !is_screenshot,
            screenshot_path,
            frame_count: 0,
            screenshot_requested: false,
        }
    }

    fn push_undo(&mut self) {
        self.undo_stack.push(clone_state_for_undo(&self.state));
        if self.undo_stack.len() > 40 {
            self.undo_stack.remove(0);
        }
        self.redo_stack.clear();
    }

    fn undo(&mut self) {
        if let Some(prev) = self.undo_stack.pop() {
            self.redo_stack.push(clone_state_for_undo(&self.state));
            self.state = prev;
            self.recompute_all();
            self.status_text = "Undid last change.".into();
        }
    }

    fn redo(&mut self) {
        if let Some(next) = self.redo_stack.pop() {
            self.undo_stack.push(clone_state_for_undo(&self.state));
            self.state = next;
            self.recompute_all();
            self.status_text = "Redid change.".into();
        }
    }

    fn recompute_all(&mut self) {
        recalculate_all_toolpaths(&mut self.state);
        self.preview3d_state.invalidate();
        self.gcode_preview = generate_gcode(&self.state).primary_text().to_string();
        self.machine_ui.refresh_gcode(&self.state);
    }

    fn render_top_bar(&mut self, ctx: &Context) {
        TopBottomPanel::top("top_bar").show(ctx, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new("CarveForge").strong().size(15.0));
                ui.separator();

                if ui.button("New").clicked() {
                    self.push_undo();
                    self.state = create_blank_project();
                    self.canvas2d.needs_initial_fit = true;
                    self.recompute_all();
                    self.status_text = "Created blank project.".into();
                }
                if ui.button("Demo").clicked() {
                    self.push_undo();
                    self.state = create_demo_project();
                    self.canvas2d.needs_initial_fit = true;
                    self.recompute_all();
                    self.status_text = "Loaded Studio Sign Demo.".into();
                }
                if ui.button("Open").clicked() {
                    if let Some(path) = rfd::FileDialog::new()
                        .add_filter("CarveForge Project", &["json"])
                        .pick_file()
                    {
                        match fs::read_to_string(&path).and_then(|s| {
                            project_from_json(&s)
                                .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e))
                        }) {
                            Ok(st) => {
                                self.push_undo();
                                self.state = st;
                                self.canvas2d.needs_initial_fit = true;
                                self.recompute_all();
                                self.status_text = format!("Loaded {}", path.display());
                            }
                            Err(e) => self.status_text = format!("Open failed: {e}"),
                        }
                    }
                }
                if ui.button("Save").clicked() {
                    if let Some(path) = rfd::FileDialog::new()
                        .add_filter("CarveForge Project", &["json"])
                        .set_file_name(format!("{}.json", self.state.name))
                        .save_file()
                    {
                        match project_to_json(&self.state) {
                            Ok(json) => match fs::write(&path, json) {
                                Ok(()) => self.status_text = format!("Saved {}", path.display()),
                                Err(e) => self.status_text = format!("Save failed: {e}"),
                            },
                            Err(e) => self.status_text = format!("Serialize failed: {e}"),
                        }
                    }
                }

                ui.separator();
                if ui.button("Import SVG/DXF").clicked() {
                    if let Some(path) = rfd::FileDialog::new()
                        .add_filter("Vector Files", &["svg", "dxf"])
                        .pick_file()
                    {
                        let ext = path
                            .extension()
                            .and_then(|e| e.to_str())
                            .unwrap_or("")
                            .to_ascii_lowercase();
                        let res = if ext == "dxf" {
                            import_dxf_file(&path, self.state.job.width_mm, self.state.job.height_mm)
                        } else {
                            import_svg_file(&path, self.state.job.width_mm, self.state.job.height_mm)
                        };
                        match res {
                            Ok(shapes) => {
                                let count = shapes.len();
                                let new_ids: Vec<String> = shapes.iter().map(|s| s.id.clone()).collect();
                                self.push_undo();
                                self.state.shapes.extend(shapes);
                                self.state.selected_shape_ids = new_ids;
                                self.tab = InspectorTab::Vectors;
                                self.recompute_all();
                                self.status_text = format!("Imported {count} vector shape(s) — selected for positioning & scaling.");
                            }
                            Err(e) => self.status_text = format!("Vector import failed: {e}"),
                        }
                    }
                }
                if ui.button("Import 3D (STL/OBJ)").clicked() {
                    if let Some(path) = rfd::FileDialog::new()
                        .add_filter("3D Mesh", &["stl", "obj"])
                        .pick_file()
                    {
                        match load_3d_triangles(&path).and_then(|tris| {
                            let name = path.file_stem().and_then(|s| s.to_str()).unwrap_or("3D Model");
                            build_model3d_from_triangles(
                                &tris,
                                name,
                                &path.to_string_lossy(),
                                self.state.job.width_mm,
                                self.state.job.height_mm,
                                self.state.job.thickness_mm,
                                IDENTITY_MAT3,
                                420,
                            )
                        }) {
                            Ok(model) => {
                                self.pending_3d = Some(Pending3DImport {
                                    model,
                                    preview_tex: None,
                                    tex_dirty: true,
                                });
                            }
                            Err(e) => self.status_text = format!("3D import failed: {e}"),
                        }
                    }
                }
                if ui.button("Export G-Code").clicked() {
                    let res = generate_gcode(&self.state);
                    if let Some((fname, text)) = res.files.first() {
                        if let Some(path) = rfd::FileDialog::new()
                            .set_file_name(fname)
                            .save_file()
                        {
                            match fs::write(&path, text) {
                                Ok(()) => self.status_text = format!("Exported G-code to {}", path.display()),
                                Err(e) => self.status_text = format!("Export failed: {e}"),
                            }
                        }
                    }
                }

                ui.separator();
                if ui.add_enabled(!self.undo_stack.is_empty(), egui::Button::new("Undo")).clicked() {
                    self.undo();
                }
                if ui.add_enabled(!self.redo_stack.is_empty(), egui::Button::new("Redo")).clicked() {
                    self.redo();
                }

                ui.separator();
                let prev_view = self.view_mode;
                ui.selectable_value(&mut self.view_mode, ViewMode::TwoD, "2D");
                ui.selectable_value(&mut self.view_mode, ViewMode::Split, "Split");
                ui.selectable_value(&mut self.view_mode, ViewMode::ThreeD, "3D");
                if self.view_mode != prev_view {
                    self.canvas2d.needs_initial_fit = true;
                }

                ui.separator();
                if ui.button("Machine Control").clicked() {
                    self.machine_ui.open = !self.machine_ui.open;
                    self.machine_ui.refresh_gcode(&self.state);
                }

                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let cur_label = get_theme(&self.theme_id).label;
                    egui::ComboBox::from_id_salt("theme_sel")
                        .selected_text(cur_label)
                        .show_ui(ui, |ui| {
                            for t in THEMES {
                                ui.selectable_value(&mut self.theme_id, t.id.to_string(), t.label);
                            }
                        });
                });
            });
        });
    }

    fn render_inspector(&mut self, ctx: &Context) {
        let mut changed = false;
        let theme = get_theme(&self.theme_id);
        let accent = theme.accent_color();
        let accent_fg = Color32::from_rgb(theme.accent_fg[0], theme.accent_fg[1], theme.accent_fg[2]);
        let panel_bg = theme.panel_color();
        let border = theme.border_color();
        let text_col = theme.text_color();

        SidePanel::left("inspector_panel")
            .default_width(324.0)
            .min_width(270.0)
            .max_width(480.0)
            .show(ctx, |ui| {
                ui.add_space(4.0);
                // Binned 2x3 navigation button grid
                let tabs = [
                    (InspectorTab::Job, "Job"),
                    (InspectorTab::Vectors, "Vectors"),
                    (InspectorTab::Models3D, "3D"),
                    (InspectorTab::Tools, "Tools"),
                    (InspectorTab::Toolpaths, "Toolpaths"),
                    (InspectorTab::GCode, "G-Code"),
                ];
                let btn_w = ((ui.available_width() - 12.0) / 3.0).max(74.0);
                egui::Frame::none()
                    .fill(theme.bg_color())
                    .stroke(egui::Stroke::new(1.0_f32, border))
                    .rounding(8.0_f32)
                    .inner_margin(egui::Margin::same(4.0_f32))
                    .show(ui, |ui| {
                        egui::Grid::new("inspector_tab_grid")
                            .num_columns(3)
                            .spacing([4.0, 4.0])
                            .show(ui, |ui| {
                                for (i, (tab_id, label)) in tabs.iter().enumerate() {
                                    let active = self.tab == *tab_id;
                                    let btn = egui::Button::new(
                                        RichText::new(*label)
                                            .strong()
                                            .size(12.5)
                                            .color(if active { accent_fg } else { text_col }),
                                    )
                                    .min_size(egui::vec2(btn_w, 28.0))
                                    .fill(if active { accent } else { panel_bg })
                                    .stroke(egui::Stroke::new(
                                        1.0_f32,
                                        if active { accent } else { border },
                                    ))
                                    .rounding(5.0_f32);
                                    if ui.add(btn).clicked() {
                                        self.tab = *tab_id;
                                    }
                                    if i == 2 {
                                        ui.end_row();
                                    }
                                }
                            });
                    });

                ui.add_space(6.0);

                // Framed content card for the active section
                ScrollArea::vertical().show(ui, |ui| {
                    egui::Frame::none()
                        .fill(panel_bg)
                        .stroke(egui::Stroke::new(1.0_f32, border))
                        .rounding(8.0_f32)
                        .inner_margin(egui::Margin::same(10.0_f32))
                        .show(ui, |ui| {
                            ui.set_min_width(ui.available_width());
                            match self.tab {
                                InspectorTab::Job => {
                                    changed |= self.ui_job_tab(ui);
                                }
                                InspectorTab::Vectors => {
                                    changed |= self.ui_vectors_tab(ui);
                                }
                                InspectorTab::Models3D => {
                                    changed |= self.ui_models3d_tab(ui);
                                }
                                InspectorTab::Tools => {
                                    changed |= self.ui_tools_tab(ui);
                                }
                                InspectorTab::Toolpaths => {
                                    changed |= self.ui_toolpaths_tab(ui);
                                }
                                InspectorTab::GCode => {
                                    changed |= self.ui_gcode_tab(ui);
                                }
                            }
                        });
                });
            });

        if changed {
            self.recompute_all();
        }
    }

    fn ui_job_tab(&mut self, ui: &mut egui::Ui) -> bool {
        let mut ch = false;
        ui.heading("Job Setup");
        ui.horizontal(|ui| {
            ui.label("Project:");
            ui.text_edit_singleline(&mut self.state.name);
        });
        egui::Grid::new("job_grid").num_columns(2).spacing([8.0, 6.0]).show(ui, |ui| {
            ui.label("Width (mm):");
            ch |= ui.add(egui::DragValue::new(&mut self.state.job.width_mm).range(10.0..=3000.0)).changed();
            ui.end_row();

            ui.label("Height (mm):");
            ch |= ui.add(egui::DragValue::new(&mut self.state.job.height_mm).range(10.0..=3000.0)).changed();
            ui.end_row();

            ui.label("Thickness (mm):");
            ch |= ui.add(egui::DragValue::new(&mut self.state.job.thickness_mm).range(1.0..=300.0)).changed();
            ui.end_row();

            ui.label("Units:");
            egui::ComboBox::from_id_salt("job_unit")
                .selected_text(&self.state.job.unit)
                .show_ui(ui, |ui| {
                    ch |= ui.selectable_value(&mut self.state.job.unit, "mm".into(), "mm").changed();
                    ch |= ui.selectable_value(&mut self.state.job.unit, "in".into(), "in").changed();
                });
            ui.end_row();

            ui.label("Material:");
            egui::ComboBox::from_id_salt("job_mat")
                .selected_text(&self.state.job.material)
                .show_ui(ui, |ui| {
                    for m in ["walnut", "maple", "mdf", "acrylic", "aluminum"] {
                        ch |= ui.selectable_value(&mut self.state.job.material, m.into(), m).changed();
                    }
                });
            ui.end_row();

            ui.label("XY Datum:");
            egui::ComboBox::from_id_salt("job_datum")
                .selected_text(&self.state.job.xy_datum)
                .show_ui(ui, |ui| {
                    for d in ["bottom_left", "top_left", "top_right", "bottom_right", "center"] {
                        ch |= ui.selectable_value(&mut self.state.job.xy_datum, d.into(), d).changed();
                    }
                });
            ui.end_row();

            ui.label("Z-Zero:");
            egui::ComboBox::from_id_salt("job_zzero")
                .selected_text(&self.state.job.z_zero)
                .show_ui(ui, |ui| {
                    ch |= ui.selectable_value(&mut self.state.job.z_zero, "surface".into(), "surface").changed();
                    ch |= ui.selectable_value(&mut self.state.job.z_zero, "bed".into(), "bed").changed();
                });
            ui.end_row();

            ui.label("Safe Z (mm):");
            ch |= ui.add(egui::DragValue::new(&mut self.state.job.safe_z_mm).range(1.0..=100.0)).changed();
            ui.end_row();

            ui.label("Plunge Z (mm):");
            ch |= ui.add(egui::DragValue::new(&mut self.state.job.plunge_z_mm).range(0.5..=50.0)).changed();
            ui.end_row();

            ui.label("Home Z (mm):");
            ch |= ui.add(egui::DragValue::new(&mut self.state.job.home_z_mm).range(5.0..=200.0)).changed();
            ui.end_row();
        });
        ch
    }

    fn ui_vectors_tab(&mut self, ui: &mut egui::Ui) -> bool {
        let mut ch = false;
        ui.heading("2D Drawing Tools");
        ui.horizontal_wrapped(|ui| {
            ui.selectable_value(&mut self.canvas2d.active_tool, DrawTool::Select, "Select");
            ui.selectable_value(&mut self.canvas2d.active_tool, DrawTool::Rect, "Rect");
            ui.selectable_value(&mut self.canvas2d.active_tool, DrawTool::Circle, "Circle");
            ui.selectable_value(&mut self.canvas2d.active_tool, DrawTool::Polygon, "Polygon");
            ui.selectable_value(&mut self.canvas2d.active_tool, DrawTool::Polyline, "Polyline");
            ui.selectable_value(&mut self.canvas2d.active_tool, DrawTool::Text, "Text");
        });
        ui.horizontal(|ui| {
            ui.checkbox(&mut self.canvas2d.snap_enabled, "Snap");
            ui.add(egui::DragValue::new(&mut self.canvas2d.snap_step_mm).range(0.5..=50.0).suffix(" mm"));
            if ui.button("Fit").clicked() {
                self.canvas2d.needs_initial_fit = true;
            }
        });
        ui.horizontal(|ui| {
            ui.checkbox(&mut self.canvas2d.show_toolpaths, "Toolpaths");
            ui.checkbox(&mut self.canvas2d.show_bit_width, "Bit Width");
        });

        ui.separator();
        ui.horizontal(|ui| {
            ui.heading(format!("Shapes ({})", self.state.shapes.len()));
            if !self.state.selected_shape_ids.is_empty() {
                ui.label(RichText::new(format!("({} selected)", self.state.selected_shape_ids.len())).small());
            }
        });
        let mut del_id: Option<String> = None;
        let shape_ids_order: Vec<String> = self.state.shapes.iter().map(|s| s.id.clone()).collect();
        for (idx, shp) in self.state.shapes.iter().enumerate() {
            let sel = self.state.selected_shape_ids.contains(&shp.id);
            ui.horizontal(|ui| {
                if ui.selectable_label(sel, format!("{} [{}]", shp.name, shp.kind)).clicked() {
                    let (shift, ctrl) = ui.input(|i| (i.modifiers.shift, i.modifiers.command));
                    if shift {
                        let anchor = self.last_clicked_shape_idx.unwrap_or(idx);
                        let (lo, hi) = (anchor.min(idx), anchor.max(idx));
                        if !ctrl {
                            self.state.selected_shape_ids.clear();
                        }
                        for id in &shape_ids_order[lo..=hi] {
                            if !self.state.selected_shape_ids.contains(id) {
                                self.state.selected_shape_ids.push(id.clone());
                            }
                        }
                    } else if ctrl {
                        if self.state.selected_shape_ids.contains(&shp.id) {
                            self.state.selected_shape_ids.retain(|s| s != &shp.id);
                        } else {
                            self.state.selected_shape_ids.push(shp.id.clone());
                        }
                        self.last_clicked_shape_idx = Some(idx);
                    } else {
                        self.state.selected_shape_ids = vec![shp.id.clone()];
                        self.last_clicked_shape_idx = Some(idx);
                    }
                }
                if ui.small_button("X").clicked() {
                    del_id = Some(shp.id.clone());
                }
            });
        }
        if let Some(id) = del_id {
            self.push_undo();
            self.state.shapes.retain(|s| s.id != id);
            self.state.selected_shape_ids.retain(|s| s != &id);
            ch = true;
        }

        if !self.state.selected_shape_ids.is_empty() {
            ui.separator();
            ui.horizontal_wrapped(|ui| {
                if ui.small_button("Center on Stock").clicked() {
                    let sel = &self.state.selected_shape_ids;
                    let (mut x0, mut y0, mut x1, mut y1) = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
                    for s in &self.state.shapes {
                        if sel.contains(&s.id) {
                            x0 = x0.min(s.x - 0.5 * s.width);
                            x1 = x1.max(s.x + 0.5 * s.width);
                            y0 = y0.min(s.y - 0.5 * s.height);
                            y1 = y1.max(s.y + 0.5 * s.height);
                        }
                    }
                    if x0.is_finite() {
                        let dx = 0.5 * self.state.job.width_mm - 0.5 * (x0 + x1);
                        let dy = 0.5 * self.state.job.height_mm - 0.5 * (y0 + y1);
                        for s in &mut self.state.shapes {
                            if sel.contains(&s.id) && !s.locked {
                                s.x += dx;
                                s.y += dy;
                            }
                        }
                        ch = true;
                    }
                }
                for (lbl, factor) in [("-10%", 0.9), ("+10%", 1.1), ("50%", 0.5), ("200%", 2.0)] {
                    if ui.small_button(lbl).clicked() {
                        let sel = &self.state.selected_shape_ids;
                        let (mut x0, mut y0, mut x1, mut y1) = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
                        for s in &self.state.shapes {
                            if sel.contains(&s.id) {
                                x0 = x0.min(s.x - 0.5 * s.width);
                                x1 = x1.max(s.x + 0.5 * s.width);
                                y0 = y0.min(s.y - 0.5 * s.height);
                                y1 = y1.max(s.y + 0.5 * s.height);
                            }
                        }
                        if x0.is_finite() {
                            let cx = 0.5 * (x0 + x1);
                            let cy = 0.5 * (y0 + y1);
                            for s in &mut self.state.shapes {
                                if sel.contains(&s.id) && !s.locked {
                                    s.x = cx + (s.x - cx) * factor;
                                    s.y = cy + (s.y - cy) * factor;
                                    s.width = (s.width * factor).max(0.5);
                                    s.height = (s.height * factor).max(0.5);
                                }
                            }
                            ch = true;
                        }
                    }
                }
            });
        }

        if let Some(sel_id) = self.state.selected_shape_ids.first().cloned() {
            if let Some(shp) = self.state.shapes.iter_mut().find(|s| s.id == sel_id) {
                ui.separator();
                ui.heading("Selected Shape");
                ui.horizontal(|ui| {
                    ui.label("Name:");
                    ui.text_edit_singleline(&mut shp.name);
                });
                egui::Grid::new("shp_grid").num_columns(2).spacing([8.0, 4.0]).show(ui, |ui| {
                    ui.label("X / Y:");
                    ui.horizontal(|ui| {
                        ch |= ui.add(egui::DragValue::new(&mut shp.x).speed(0.5)).changed();
                        ch |= ui.add(egui::DragValue::new(&mut shp.y).speed(0.5)).changed();
                    });
                    ui.end_row();
                    ui.label("W / H:");
                    ui.horizontal(|ui| {
                        ch |= ui.add(egui::DragValue::new(&mut shp.width).range(0.5..=2000.0)).changed();
                        ch |= ui.add(egui::DragValue::new(&mut shp.height).range(0.5..=2000.0)).changed();
                    });
                    ui.end_row();
                    ui.label("Rotation:");
                    ch |= ui.add(egui::DragValue::new(&mut shp.rotation_deg).suffix("°")).changed();
                    ui.end_row();
                    if shp.kind == "rect" {
                        ui.label("Corner R:");
                        ch |= ui.add(egui::DragValue::new(&mut shp.corner_radius).range(0.0..=200.0)).changed();
                        ui.end_row();
                    }
                    if shp.kind == "polygon" {
                        ui.label("Sides:");
                        ch |= ui.add(egui::DragValue::new(&mut shp.sides).range(3..=24)).changed();
                        ui.end_row();
                        ui.label("Star Ratio:");
                        ch |= ui.add(egui::DragValue::new(&mut shp.star_inner_ratio).range(0.2..=1.0).speed(0.02)).changed();
                        ui.end_row();
                    }
                    if shp.kind == "text" {
                        ui.label("Text:");
                        ch |= ui.text_edit_singleline(&mut shp.text).changed();
                        ui.end_row();
                        ui.label("Font mm:");
                        ch |= ui.add(egui::DragValue::new(&mut shp.font_size_mm).range(4.0..=200.0)).changed();
                        ui.end_row();
                    }
                });
            }
        }
        ch
    }

    fn ui_models3d_tab(&mut self, ui: &mut egui::Ui) -> bool {
        let mut ch = false;
        ui.heading(format!("3D Models ({})", self.state.models3d.len()));
        let mut del_id: Option<String> = None;
        for m in &self.state.models3d {
            let sel = self.state.selected_model3d_id.as_deref() == Some(m.id.as_str());
            ui.horizontal(|ui| {
                if ui.selectable_label(sel, format!("{} ({} tris)", m.name, m.triangle_count)).clicked() {
                    self.state.selected_model3d_id = Some(m.id.clone());
                }
                if ui.small_button("X").clicked() {
                    del_id = Some(m.id.clone());
                }
            });
        }
        if let Some(id) = del_id {
            self.push_undo();
            self.state.models3d.retain(|m| m.id != id);
            if self.state.selected_model3d_id.as_deref() == Some(id.as_str()) {
                self.state.selected_model3d_id = self.state.models3d.first().map(|m| m.id.clone());
            }
            ch = true;
        }

        let (jw, jh, jt) = (self.state.job.width_mm, self.state.job.height_mm, self.state.job.thickness_mm);
        if let Some(sel_id) = self.state.selected_model3d_id.clone() {
            let mut action: Option<&str> = None;
            ui.separator();
            ui.horizontal_wrapped(|ui| {
                if ui.button("Scale (S)...").clicked() {
                    self.scale_dialog_open = true;
                }
                ui.checkbox(&mut self.scale_lock_aspect, "Lock Aspect");
            });
            ui.horizontal_wrapped(|ui| {
                if ui.small_button("Rot X +90°").clicked() { action = Some("rx"); }
                if ui.small_button("Rot Y +90°").clicked() { action = Some("ry"); }
                if ui.small_button("Rot Z +90°").clicked() { action = Some("rz"); }
                if ui.small_button("Reset Orient").clicked() { action = Some("reset"); }
            });
            ui.horizontal_wrapped(|ui| {
                if ui.small_button("Center").clicked() { action = Some("center"); }
                if ui.small_button("Fit to Stock").clicked() { action = Some("fit"); }
                if ui.small_button("-10%").clicked() { action = Some("s90"); }
                if ui.small_button("+10%").clicked() { action = Some("s110"); }
            });

            if let Some(act) = action {
                self.push_undo();
                if let Some(m) = self.state.models3d.iter_mut().find(|m| m.id == sel_id) {
                    match act {
                        "rx" => rotate_3d_model(m, 'x', 1, jw, jh, jt),
                        "ry" => rotate_3d_model(m, 'y', 1, jw, jh, jt),
                        "rz" => rotate_3d_model(m, 'z', 1, jw, jh, jt),
                        "reset" => reset_3d_model_orientation(m, jw, jh, jt),
                        "center" => {
                            m.x = 0.5 * jw;
                            m.y = 0.5 * jh;
                        }
                        "fit" => {
                            let sx = (jw * 0.80) / m.width.max(1e-3);
                            let sy = (jh * 0.80) / m.height.max(1e-3);
                            let sz = (jt * 0.80) / m.relief_height_mm.max(1e-3);
                            let f = sx.min(sy).min(sz);
                            m.width = (m.width * f).max(1.0);
                            m.height = (m.height * f).max(1.0);
                            m.relief_height_mm = (m.relief_height_mm * f).max(0.5);
                            m.x = 0.5 * jw;
                            m.y = 0.5 * jh;
                        }
                        "s90" | "s110" => {
                            let f = if act == "s90" { 0.9 } else { 1.1 };
                            m.width = (m.width * f).clamp(1.0, 2000.0);
                            m.height = (m.height * f).clamp(1.0, 2000.0);
                            m.relief_height_mm = (m.relief_height_mm * f).clamp(0.5, 200.0);
                        }
                        _ => {}
                    }
                    ch = true;
                }
            }

            // Snapshot before any DragValue edit so Ctrl+Z cleanly undoes 3D model changes
            let pre_snap = clone_state_for_undo(&self.state);
            let lock_aspect = self.scale_lock_aspect;
            let mut any_drag_active = false;
            let mut drag_changed = false;

            if let Some(m) = self.state.models3d.iter_mut().find(|m| m.id == sel_id) {
                ui.label(format!("Orientation: X{}° Y{}° Z{}°", m.rot_x_deg, m.rot_y_deg, m.rot_z_deg));
                egui::Grid::new("m3d_grid").num_columns(2).spacing([8.0, 4.0]).show(ui, |ui| {
                    ui.label("Center X/Y:");
                    ui.horizontal(|ui| {
                        let rx = ui.add(egui::DragValue::new(&mut m.x).speed(0.5));
                        let ry = ui.add(egui::DragValue::new(&mut m.y).speed(0.5));
                        any_drag_active |= rx.dragged() || ry.dragged();
                        drag_changed |= rx.changed() || ry.changed();
                    });
                    ui.end_row();

                    let old_w = m.width.max(1e-3);
                    let old_h = m.height.max(1e-3);
                    let old_z = m.relief_height_mm.max(1e-3);

                    ui.label("Width (mm):");
                    let rw = ui.add(egui::DragValue::new(&mut m.width).range(1.0..=2000.0).speed(0.5));
                    any_drag_active |= rw.dragged();
                    if rw.changed() {
                        drag_changed = true;
                        if lock_aspect {
                            let ratio = m.width / old_w;
                            m.height = (old_h * ratio).clamp(1.0, 2000.0);
                            m.relief_height_mm = (old_z * ratio).clamp(0.5, 200.0);
                        }
                    }
                    ui.end_row();

                    ui.label("Height (mm):");
                    let rh = ui.add(egui::DragValue::new(&mut m.height).range(1.0..=2000.0).speed(0.5));
                    any_drag_active |= rh.dragged();
                    if rh.changed() {
                        drag_changed = true;
                        if lock_aspect {
                            let ratio = m.height / old_h;
                            m.width = (old_w * ratio).clamp(1.0, 2000.0);
                            m.relief_height_mm = (old_z * ratio).clamp(0.5, 200.0);
                        }
                    }
                    ui.end_row();

                    ui.label("Relief Z:");
                    let rz = ui.add(egui::DragValue::new(&mut m.relief_height_mm).range(0.5..=200.0).speed(0.1).suffix(" mm"));
                    any_drag_active |= rz.dragged();
                    if rz.changed() {
                        drag_changed = true;
                        if lock_aspect {
                            let ratio = m.relief_height_mm / old_z;
                            m.width = (old_w * ratio).clamp(1.0, 2000.0);
                            m.height = (old_h * ratio).clamp(1.0, 2000.0);
                        }
                    }
                    ui.end_row();

                    ui.label("Base Depth:");
                    let rb = ui.add(egui::DragValue::new(&mut m.base_z_mm).range(0.0..=100.0).speed(0.1).suffix(" mm"));
                    any_drag_active |= rb.dragged();
                    drag_changed |= rb.changed();
                    ui.end_row();
                });
            }

            if drag_changed {
                if !self.m3d_drag_undo_active {
                    self.undo_stack.push(pre_snap);
                    if self.undo_stack.len() > 40 {
                        self.undo_stack.remove(0);
                    }
                    self.redo_stack.clear();
                    self.m3d_drag_undo_active = true;
                }
                ch = true;
            }
            if !any_drag_active {
                self.m3d_drag_undo_active = false;
            }
        }
        ch
    }

    fn ui_tools_tab(&mut self, ui: &mut egui::Ui) -> bool {
        let mut ch = false;
        ui.horizontal(|ui| {
            ui.heading(format!("Tool Library ({})", self.state.tools.len()));
            if ui.button("+ Add Tool").clicked() {
                self.push_undo();
                let next_num = self
                    .state
                    .tools
                    .iter()
                    .map(|t| t.tool_number)
                    .max()
                    .unwrap_or(0)
                    + 1;
                self.state.tools.push(ToolBit {
                    id: new_id("tool"),
                    name: format!("Custom Tool #{next_num}"),
                    tool_number: next_num,
                    ..ToolBit::default()
                });
                self.status_text = format!("Added Custom Tool #{next_num} — available in Toolpaths.");
                ch = true;
            }
        });
        let can_delete = self.state.tools.len() > 1;
        let mut del_tool_id: Option<String> = None;
        for tool in &mut self.state.tools {
            let header = format!("T{} — {} ({:.2} mm)", tool.tool_number, tool.name, tool.diameter_mm);
            egui::CollapsingHeader::new(header)
                .id_salt(&tool.id)
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.label("Name:");
                        ch |= ui.text_edit_singleline(&mut tool.name).changed();
                        if can_delete && ui.small_button("X").clicked() {
                            del_tool_id = Some(tool.id.clone());
                        }
                    });
                    egui::Grid::new(format!("tg_{}", tool.id)).num_columns(2).show(ui, |ui| {
                        ui.label("Kind:");
                        egui::ComboBox::from_id_salt(format!("tk_{}", tool.id))
                            .selected_text(&tool.kind)
                            .show_ui(ui, |ui| {
                                for k in ["end_mill", "ball_nose", "v_bit", "engraving", "drill"] {
                                    ch |= ui.selectable_value(&mut tool.kind, k.into(), k).changed();
                                }
                            });
                        ui.end_row();
                        ui.label("Diameter (mm):");
                        ch |= ui.add(egui::DragValue::new(&mut tool.diameter_mm).range(0.2..=50.0).speed(0.1)).changed();
                        ui.end_row();
                        if tool.kind == "v_bit" || tool.kind == "engraving" {
                            ui.label("V-Angle (°):");
                            ch |= ui.add(egui::DragValue::new(&mut tool.v_angle_deg).range(15.0..=150.0)).changed();
                            ui.end_row();
                        }
                        ui.label("Pass Depth:");
                        ch |= ui.add(egui::DragValue::new(&mut tool.pass_depth_mm).range(0.1..=25.0).speed(0.1)).changed();
                        ui.end_row();
                        ui.label("Stepover %:");
                        ch |= ui.add(egui::DragValue::new(&mut tool.stepover_pct).range(5.0..=95.0)).changed();
                        ui.end_row();
                        ui.label("Feed / Plunge:");
                        ui.horizontal(|ui| {
                            ch |= ui.add(egui::DragValue::new(&mut tool.feed_rate_mm_min).range(50.0..=10000.0)).changed();
                            ch |= ui.add(egui::DragValue::new(&mut tool.plunge_rate_mm_min).range(20.0..=5000.0)).changed();
                        });
                        ui.end_row();
                        ui.label("RPM / Flutes:");
                        ui.horizontal(|ui| {
                            ch |= ui.add(egui::DragValue::new(&mut tool.spindle_rpm).range(1000..=30000)).changed();
                            ch |= ui.add(egui::DragValue::new(&mut tool.flutes).range(1..=6)).changed();
                        });
                        ui.end_row();
                    });
                    ui.label(RichText::new(format!("Chip load: {:.4} mm/tooth", tool.chip_load_mm())).small());
                });
        }
        if let Some(tid) = del_tool_id {
            self.push_undo();
            self.state.tools.retain(|t| t.id != tid);
            if let Some(fallback) = self.state.tools.first().map(|t| t.id.clone()) {
                for tp in &mut self.state.toolpaths {
                    if tp.tool_id == tid {
                        tp.tool_id = fallback.clone();
                    }
                }
            }
            ch = true;
        }
        ch
    }

    fn ui_toolpaths_tab(&mut self, ui: &mut egui::Ui) -> bool {
        let mut ch = false;
        ui.horizontal_wrapped(|ui| {
            let mut show_tp = self.canvas2d.show_toolpaths || self.preview3d_state.show_toolpaths;
            if ui
                .checkbox(&mut show_tp, "Show Toolpaths (2D & 3D)")
                .on_hover_text("Toggle toolpath line overlays in both 2D and 3D views without hiding the 3D carve simulation")
                .changed()
            {
                self.canvas2d.show_toolpaths = show_tp;
                self.preview3d_state.show_toolpaths = show_tp;
            }
            ui.checkbox(&mut self.canvas2d.show_bit_width, "2D Bit Width");
        });
        ui.separator();
        ui.horizontal_wrapped(|ui| {
            ui.heading("Toolpaths");
            for (kind, lbl, default_name) in [
                ("profile", "+Profile", "Profile"),
                ("pocket", "+Pocket", "Pocket"),
                ("carve25d", "+2.5D Carve", "2.5D Carve"),
                ("drill", "+Drill", "Drill"),
                ("rough3d", "+3D Rough", "3D Rough"),
                ("finish3d", "+3D Finish", "3D Finish"),
            ] {
                if ui.small_button(lbl).clicked() {
                    self.push_undo();
                    let default_tool = if kind == "carve25d" {
                        self.state
                            .tools
                            .iter()
                            .find(|t| t.kind == "v_bit")
                            .or_else(|| self.state.tools.first())
                            .map(|t| t.id.clone())
                            .unwrap_or_default()
                    } else {
                        self.state.tools.first().map(|t| t.id.clone()).unwrap_or_default()
                    };
                    let tp = Toolpath {
                        id: new_id("tp"),
                        name: format!("{} {}", default_name, self.state.toolpaths.len() + 1),
                        kind: kind.into(),
                        tool_id: default_tool,
                        shape_ids: self.state.selected_shape_ids.clone(),
                        model_ids: self.state.selected_model3d_id.iter().cloned().collect(),
                        ..Toolpath::default()
                    };
                    self.state.selected_toolpath_id = Some(tp.id.clone());
                    self.state.toolpaths.push(tp);
                    ch = true;
                }
            }
        });

        let mut del_id: Option<String> = None;
        for tp in &mut self.state.toolpaths {
            let sel = self.state.selected_toolpath_id.as_deref() == Some(tp.id.as_str());
            let kind_lbl = match tp.kind.as_str() {
                "carve25d" | "vcarve" => "2.5D Carve",
                other => other,
            };
            ui.horizontal(|ui| {
                ch |= ui.checkbox(&mut tp.enabled, "").changed();
                if ui.selectable_label(sel, format!("{} [{}] ({:.1}m)", tp.name, kind_lbl, tp.est_seconds / 60.0)).clicked() {
                    self.state.selected_toolpath_id = Some(tp.id.clone());
                }
                if ui.small_button("X").clicked() {
                    del_id = Some(tp.id.clone());
                }
            });
        }
        if let Some(id) = del_id {
            self.push_undo();
            self.state.toolpaths.retain(|t| t.id != id);
            ch = true;
        }

        let tools_snap: Vec<(String, String)> = self
            .state
            .tools
            .iter()
            .map(|t| (t.id.clone(), format!("T{} — {} ({:.2} mm)", t.tool_number, t.name, t.diameter_mm)))
            .collect();
        let sel_shapes = self.state.selected_shape_ids.clone();
        let sel_m3d = self.state.selected_model3d_id.clone();

        if let Some(sel_id) = self.state.selected_toolpath_id.clone() {
            if let Some(tp) = self.state.toolpaths.iter_mut().find(|t| t.id == sel_id) {
                ui.separator();
                ui.horizontal(|ui| {
                    ui.label("Name:");
                    ui.text_edit_singleline(&mut tp.name);
                });
                ui.horizontal(|ui| {
                    if ui.button("Assign Selected Shapes").clicked() {
                        tp.shape_ids = sel_shapes;
                        ch = true;
                    }
                    if let Some(mid) = sel_m3d {
                        if ui.button("Assign 3D Model").clicked() {
                            tp.model_ids = vec![mid];
                            ch = true;
                        }
                    }
                });
                egui::Grid::new("tp_edit").num_columns(2).spacing([8.0, 4.0]).show(ui, |ui| {
                    ui.label("Tool:");
                    let cur_tname = tools_snap
                        .iter()
                        .find(|(id, _)| id == &tp.tool_id)
                        .map(|(_, n)| n.as_str())
                        .unwrap_or("Select Tool");
                    egui::ComboBox::from_id_salt(("tp_tool", &tp.id, tools_snap.len()))
                        .selected_text(cur_tname)
                        .show_ui(ui, |ui| {
                            for (tid, tname) in &tools_snap {
                                ch |= ui.selectable_value(&mut tp.tool_id, tid.clone(), tname).changed();
                            }
                        });
                    ui.end_row();

                    let is_3d_tp = tp.kind == "rough3d" || tp.kind == "finish3d";
                    if !is_3d_tp {
                        ui.label("Start / Cut Depth:");
                        ui.horizontal(|ui| {
                            ch |= ui.add(egui::DragValue::new(&mut tp.start_depth_mm).range(0.0..=100.0).speed(0.1)).changed();
                            ch |= ui.add(egui::DragValue::new(&mut tp.cut_depth_mm).range(0.1..=100.0).speed(0.1)).changed();
                        });
                        ui.end_row();
                    } else {
                        ui.label("3D Depth:");
                        ui.label(RichText::new("Driven by 3D Model Relief Z & Base Depth").small());
                        ui.end_row();
                    }

                    if tp.kind == "profile" {
                        ui.label("Side:");
                        egui::ComboBox::from_id_salt("tp_side")
                            .selected_text(&tp.profile_side)
                            .show_ui(ui, |ui| {
                                for s in ["outside", "inside", "on"] {
                                    ch |= ui.selectable_value(&mut tp.profile_side, s.into(), s).changed();
                                }
                            });
                        ui.end_row();
                        ui.label("Holding Tabs:");
                        ch |= ui.checkbox(&mut tp.add_tabs, "Enable").changed();
                        ui.end_row();
                        if tp.add_tabs {
                            ui.label("Tab Count:");
                            ch |= ui.add(egui::DragValue::new(&mut tp.tab_count).range(1..=16)).changed();
                            ui.end_row();
                            ui.label("Tab W / H:");
                            ui.horizontal(|ui| {
                                ch |= ui.add(egui::DragValue::new(&mut tp.tab_width_mm).range(1.0..=25.0).speed(0.2).suffix(" mm")).changed();
                                ch |= ui.add(egui::DragValue::new(&mut tp.tab_height_mm).range(0.5..=15.0).speed(0.2).suffix(" mm")).changed();
                            });
                            ui.end_row();
                        }
                        ui.label("Ramp-In:");
                        ch |= ui.checkbox(&mut tp.ramp_in, "Enable").changed();
                        ui.end_row();
                    } else if tp.kind == "pocket" {
                        ui.label("Pattern:");
                        egui::ComboBox::from_id_salt("tp_pat")
                            .selected_text(&tp.pocket_pattern)
                            .show_ui(ui, |ui| {
                                ch |= ui.selectable_value(&mut tp.pocket_pattern, "offset".into(), "offset").changed();
                                ch |= ui.selectable_value(&mut tp.pocket_pattern, "raster".into(), "raster").changed();
                            });
                        ui.end_row();
                    } else if tp.kind == "carve25d" || tp.kind == "vcarve" {
                        ui.label("Flat Depth:");
                        ui.horizontal(|ui| {
                            ch |= ui.checkbox(&mut tp.use_flat_depth, "Limit").changed();
                            if tp.use_flat_depth {
                                ch |= ui.add(egui::DragValue::new(&mut tp.flat_depth_mm).range(0.2..=50.0).speed(0.1).suffix(" mm")).changed();
                            }
                        });
                        ui.end_row();
                    } else if tp.kind == "drill" {
                        ui.label("Peck Drill:");
                        ch |= ui.checkbox(&mut tp.peck_drill, "Enable").changed();
                        ui.end_row();
                    } else if tp.kind == "rough3d" {
                        ui.label("3D Allowance:");
                        ch |= ui.add(egui::DragValue::new(&mut tp.allowance_3d_mm).range(0.0..=5.0).speed(0.05)).changed();
                        ui.end_row();
                    }
                });
                if !tp.warning.is_empty() {
                    ui.label(RichText::new(&tp.warning).color(Color32::from_rgb(245, 158, 11)));
                }
                ui.label(RichText::new(format!("Cut length: {:.1} mm | Moves: {}", tp.cut_length_mm, tp.moves.len())).small());
            }
        }
        ch
    }

    fn ui_gcode_tab(&mut self, ui: &mut egui::Ui) -> bool {
        let mut ch = false;
        ui.heading("Post-Processor");
        egui::Grid::new("post_grid").num_columns(2).spacing([8.0, 4.0]).show(ui, |ui| {
            ui.label("Dialect:");
            let cur_d = DIALECTS
                .iter()
                .find(|d| d.id == self.state.post.dialect)
                .map(|d| d.name)
                .unwrap_or("GRBL 1.1 (mm)");
            egui::ComboBox::from_id_salt("post_dialect")
                .selected_text(cur_d)
                .show_ui(ui, |ui| {
                    for d in DIALECTS {
                        ch |= ui.selectable_value(&mut self.state.post.dialect, d.id.into(), d.name).changed();
                    }
                });
            ui.end_row();

            ui.label("Options:");
            ui.vertical(|ui| {
                ch |= ui.checkbox(&mut self.state.post.include_comments, "Comments").changed();
                ch |= ui.checkbox(&mut self.state.post.include_line_numbers, "Line Numbers (N#)").changed();
                ch |= ui.checkbox(&mut self.state.post.spindle_control, "Spindle Control (M3/M5)").changed();
                ch |= ui.checkbox(&mut self.state.post.split_by_tool, "Split Files by Toolpath").changed();
            });
            ui.end_row();
        });

        ui.separator();
        ui.label("G-Code Preview (first 80 lines):");
        let snippet: String = self.gcode_preview.lines().take(80).collect::<Vec<_>>().join("\n");
        ScrollArea::vertical().max_height(260.0).show(ui, |ui| {
            ui.monospace(snippet);
        });
        ch
    }

    fn delete_selected_objects(&mut self) {
        let mut deleted = false;
        match self.tab {
            InspectorTab::Models3D => {
                if let Some(mid) = self.state.selected_model3d_id.clone() {
                    self.push_undo();
                    self.state.models3d.retain(|m| m.id != mid);
                    self.state.selected_model3d_id = self.state.models3d.first().map(|m| m.id.clone());
                    self.status_text = "Deleted selected 3D model.".into();
                    deleted = true;
                }
            }
            InspectorTab::Toolpaths => {
                if let Some(tid) = self.state.selected_toolpath_id.clone() {
                    self.push_undo();
                    self.state.toolpaths.retain(|t| t.id != tid);
                    self.state.selected_toolpath_id = self.state.toolpaths.first().map(|t| t.id.clone());
                    self.status_text = "Deleted selected toolpath.".into();
                    deleted = true;
                }
            }
            _ => {
                if !self.state.selected_shape_ids.is_empty() {
                    let count = self.state.selected_shape_ids.len();
                    let sel = self.state.selected_shape_ids.clone();
                    self.push_undo();
                    self.state.shapes.retain(|s| !sel.contains(&s.id));
                    self.state.selected_shape_ids.clear();
                    self.status_text = format!("Deleted {count} selected vector(s).");
                    deleted = true;
                } else if let Some(mid) = self.state.selected_model3d_id.clone() {
                    self.push_undo();
                    self.state.models3d.retain(|m| m.id != mid);
                    self.state.selected_model3d_id = self.state.models3d.first().map(|m| m.id.clone());
                    self.status_text = "Deleted selected 3D model.".into();
                    deleted = true;
                }
            }
        }
        if deleted {
            self.recompute_all();
        }
    }

    fn render_startup_dialog(&mut self, ctx: &Context) {
        if !self.show_startup_dialog {
            return;
        }
        let mut load_demo = false;
        let mut start_blank = false;

        Window::new("Welcome to CarveForge")
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, egui::vec2(0.0, 0.0))
            .default_width(380.0)
            .show(ctx, |ui| {
                ui.add_space(4.0);
                ui.label(RichText::new("Choose how you would like to start:").strong().size(14.0));
                ui.add_space(6.0);
                ui.label(
                    "Load the included Default_Cut.svg demo project with preconfigured toolpaths, \
                     or start with an empty stock workspace.",
                );
                ui.add_space(12.0);
                ui.horizontal(|ui| {
                    if ui
                        .add_sized([175.0, 34.0], egui::Button::new(RichText::new("Load Demo Project").strong()))
                        .clicked()
                    {
                        load_demo = true;
                    }
                    if ui
                        .add_sized([175.0, 34.0], egui::Button::new(RichText::new("Start Blank Scene").strong()))
                        .clicked()
                    {
                        start_blank = true;
                    }
                });
                ui.add_space(4.0);
            });

        if load_demo {
            self.state = create_demo_project();
            self.canvas2d.needs_initial_fit = true;
            self.canvas2d.show_toolpaths = true;
            self.preview3d_state.show_toolpaths = true;
            self.preview3d_state.sim_progress = 1.0;
            self.preview3d_state.reset_view(self.state.job.width_mm as f32, self.state.job.height_mm as f32);
            self.recompute_all();
            self.show_startup_dialog = false;
            self.status_text = "Loaded Default_Cut.svg demo project.".into();
            ctx.request_repaint();
        } else if start_blank {
            self.state = create_blank_project();
            self.canvas2d.needs_initial_fit = true;
            self.preview3d_state.reset_view(self.state.job.width_mm as f32, self.state.job.height_mm as f32);
            self.recompute_all();
            self.show_startup_dialog = false;
            self.status_text = "Started blank project.".into();
            ctx.request_repaint();
        }
    }

    fn render_scale_dialog(&mut self, ctx: &Context) {
        if !self.scale_dialog_open {
            return;
        }
        let mut open = self.scale_dialog_open;
        let mut changed = false;
        let (jw, jh, jt) = (self.state.job.width_mm, self.state.job.height_mm, self.state.job.thickness_mm);
        let target_is_3d = (self.tab == InspectorTab::Models3D && self.state.selected_model3d_id.is_some())
            || (self.state.selected_shape_ids.is_empty() && self.state.selected_model3d_id.is_some());

        Window::new("Scale Object (Shortcut: S)")
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .show(ctx, |ui| {
                ui.checkbox(&mut self.scale_lock_aspect, "Lock Aspect Ratio");
                ui.separator();

                if target_is_3d {
                    if let Some(mid) = self.state.selected_model3d_id.clone() {
                        ui.horizontal(|ui| {
                            ui.label("Uniform Scale:");
                            ui.add(egui::DragValue::new(&mut self.scale_pct_input).range(5.0..=1000.0).speed(1.0).suffix("%"));
                            if ui.button("Apply").clicked() {
                                let f = (self.scale_pct_input / 100.0).clamp(0.05, 10.0);
                                self.push_undo();
                                if let Some(m) = self.state.models3d.iter_mut().find(|m| m.id == mid) {
                                    m.width = (m.width * f).clamp(1.0, 2000.0);
                                    m.height = (m.height * f).clamp(1.0, 2000.0);
                                    m.relief_height_mm = (m.relief_height_mm * f).clamp(0.5, 200.0);
                                    changed = true;
                                }
                                self.scale_pct_input = 100.0;
                            }
                        });
                        ui.horizontal(|ui| {
                            for (lbl, f) in [("50%", 0.5), ("75%", 0.75), ("125%", 1.25), ("150%", 1.5), ("200%", 2.0)] {
                                if ui.small_button(lbl).clicked() {
                                    self.push_undo();
                                    if let Some(m) = self.state.models3d.iter_mut().find(|m| m.id == mid) {
                                        m.width = (m.width * f).clamp(1.0, 2000.0);
                                        m.height = (m.height * f).clamp(1.0, 2000.0);
                                        m.relief_height_mm = (m.relief_height_mm * f).clamp(0.5, 200.0);
                                        changed = true;
                                    }
                                }
                            }
                            if ui.small_button("Fit Stock").clicked() {
                                self.push_undo();
                                if let Some(m) = self.state.models3d.iter_mut().find(|m| m.id == mid) {
                                    let f = ((jw * 0.80) / m.width.max(1e-3))
                                        .min((jh * 0.80) / m.height.max(1e-3))
                                        .min((jt * 0.80) / m.relief_height_mm.max(1e-3));
                                    m.width = (m.width * f).max(1.0);
                                    m.height = (m.height * f).max(1.0);
                                    m.relief_height_mm = (m.relief_height_mm * f).max(0.5);
                                    m.x = 0.5 * jw;
                                    m.y = 0.5 * jh;
                                    changed = true;
                                }
                            }
                        });
                        ui.separator();
                        let pre_snap = clone_state_for_undo(&self.state);
                        let lock = self.scale_lock_aspect;
                        let mut edited = false;
                        if let Some(m) = self.state.models3d.iter_mut().find(|m| m.id == mid) {
                            let (ow, oh, oz) = (m.width.max(1e-3), m.height.max(1e-3), m.relief_height_mm.max(1e-3));
                            egui::Grid::new("scale_3d_grid").num_columns(2).spacing([8.0, 4.0]).show(ui, |ui| {
                                ui.label("Width (mm):");
                                if ui.add(egui::DragValue::new(&mut m.width).range(1.0..=2000.0).speed(0.5)).changed() {
                                    edited = true;
                                    if lock {
                                        let r = m.width / ow;
                                        m.height = (oh * r).clamp(1.0, 2000.0);
                                        m.relief_height_mm = (oz * r).clamp(0.5, 200.0);
                                    }
                                }
                                ui.end_row();
                                ui.label("Height (mm):");
                                if ui.add(egui::DragValue::new(&mut m.height).range(1.0..=2000.0).speed(0.5)).changed() {
                                    edited = true;
                                    if lock {
                                        let r = m.height / oh;
                                        m.width = (ow * r).clamp(1.0, 2000.0);
                                        m.relief_height_mm = (oz * r).clamp(0.5, 200.0);
                                    }
                                }
                                ui.end_row();
                                ui.label("Relief Z (mm):");
                                if ui.add(egui::DragValue::new(&mut m.relief_height_mm).range(0.5..=200.0).speed(0.1)).changed() {
                                    edited = true;
                                    if lock {
                                        let r = m.relief_height_mm / oz;
                                        m.width = (ow * r).clamp(1.0, 2000.0);
                                        m.height = (oh * r).clamp(1.0, 2000.0);
                                    }
                                }
                                ui.end_row();
                            });
                        }
                        if edited {
                            if !self.m3d_drag_undo_active {
                                self.undo_stack.push(pre_snap);
                                self.redo_stack.clear();
                                self.m3d_drag_undo_active = true;
                            }
                            changed = true;
                        }
                    }
                } else if !self.state.selected_shape_ids.is_empty() {
                    ui.label(format!("Scaling {} selected 2D vector(s)", self.state.selected_shape_ids.len()));
                    ui.horizontal(|ui| {
                        ui.label("Scale %:");
                        ui.add(egui::DragValue::new(&mut self.scale_pct_input).range(5.0..=1000.0).speed(1.0).suffix("%"));
                        if ui.button("Apply").clicked() {
                            let f = (self.scale_pct_input / 100.0).clamp(0.05, 10.0);
                            self.push_undo();
                            let sel = &self.state.selected_shape_ids;
                            let (mut x0, mut y0, mut x1, mut y1) = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
                            for s in &self.state.shapes {
                                if sel.contains(&s.id) {
                                    x0 = x0.min(s.x - 0.5 * s.width);
                                    x1 = x1.max(s.x + 0.5 * s.width);
                                    y0 = y0.min(s.y - 0.5 * s.height);
                                    y1 = y1.max(s.y + 0.5 * s.height);
                                }
                            }
                            if x0.is_finite() {
                                let (cx, cy) = (0.5 * (x0 + x1), 0.5 * (y0 + y1));
                                for s in &mut self.state.shapes {
                                    if sel.contains(&s.id) && !s.locked {
                                        s.x = cx + (s.x - cx) * f;
                                        s.y = cy + (s.y - cy) * f;
                                        s.width = (s.width * f).max(0.5);
                                        s.height = (s.height * f).max(0.5);
                                    }
                                }
                                changed = true;
                            }
                            self.scale_pct_input = 100.0;
                        }
                    });
                } else {
                    ui.label("Select a 3D model or 2D vector to scale.");
                }
            });

        self.scale_dialog_open = open;
        if changed {
            self.recompute_all();
        }
    }

    fn render_import_3d_dialog(&mut self, ctx: &Context) {
        let mut confirm = false;
        let mut cancel = false;
        let (jw, jh, jt) = (self.state.job.width_mm, self.state.job.height_mm, self.state.job.thickness_mm);

        if let Some(ref mut pending) = self.pending_3d {
            if pending.tex_dirty && pending.model.grid_nx >= 2 && pending.model.grid_ny >= 2 {
                let nx = pending.model.grid_nx;
                let ny = pending.model.grid_ny;
                let mut pixels = Vec::with_capacity(nx * ny);
                for iy in (0..ny).rev() {
                    for ix in 0..nx {
                        let z = pending.model.grid_z[iy * nx + ix] as f32;
                        let r = (70.0 + z * 165.0).clamp(0.0, 255.0) as u8;
                        let g = (90.0 + z * 145.0).clamp(0.0, 255.0) as u8;
                        let b = (150.0 + z * 100.0).clamp(0.0, 255.0) as u8;
                        pixels.push(Color32::from_rgb(r, g, b));
                    }
                }
                let img = ColorImage { size: [nx, ny], pixels };
                pending.preview_tex = Some(ctx.load_texture("import_3d_prev", img, TextureOptions::LINEAR));
                pending.tex_dirty = false;
            }

            Window::new("Import 3D Model — Orientation & Sizing")
                .collapsible(false)
                .resizable(false)
                .show(ctx, |ui| {
                    let m = &mut pending.model;
                    ui.label(format!(
                        "{} | {} triangles | {:.1} × {:.1} × {:.1} mm | Orient: X{}° Y{}° Z{}°",
                        m.name, m.triangle_count, m.width, m.height, m.relief_height_mm, m.rot_x_deg, m.rot_y_deg, m.rot_z_deg
                    ));
                    if let Some(ref tex) = pending.preview_tex {
                        ui.image((tex.id(), egui::vec2(360.0, 240.0)));
                    }
                    ui.horizontal(|ui| {
                        if ui.button("Rotate X +90°").clicked() { rotate_3d_model(m, 'x', 1, jw, jh, jt); pending.tex_dirty = true; }
                        if ui.button("Rotate Y +90°").clicked() { rotate_3d_model(m, 'y', 1, jw, jh, jt); pending.tex_dirty = true; }
                        if ui.button("Rotate Z +90°").clicked() { rotate_3d_model(m, 'z', 1, jw, jh, jt); pending.tex_dirty = true; }
                        if ui.button("Reset").clicked() { reset_3d_model_orientation(m, jw, jh, jt); pending.tex_dirty = true; }
                    });
                    ui.separator();
                    ui.horizontal(|ui| {
                        if ui.button("Import Model").clicked() {
                            confirm = true;
                        }
                        if ui.button("Cancel").clicked() {
                            cancel = true;
                        }
                    });
                });
        }

        if confirm {
            if let Some(p) = self.pending_3d.take() {
                self.push_undo();
                let id = p.model.id.clone();
                let name = p.model.name.clone();
                self.state.models3d.push(p.model);
                self.state.selected_model3d_id = Some(id);
                self.tab = InspectorTab::Models3D;
                self.recompute_all();
                self.status_text = format!("Imported 3D model: {name}");
            }
        } else if cancel {
            self.pending_3d = None;
        }
    }

    fn render_bottom_bar(&mut self, ctx: &Context) {
        TopBottomPanel::bottom("bottom_bar").show(ctx, |ui| {
            ui.horizontal(|ui| {
                ui.monospace(format!(
                    "XY: ({:.2}, {:.2}) mm",
                    self.canvas2d.cursor_mm.0, self.canvas2d.cursor_mm.1
                ));
                ui.separator();

                let mode_changed = ui
                    .selectable_value(&mut self.preview3d_state.sim_mode, SimMode::ZMap3Axis, "3-Axis Z-Map")
                    .changed()
                    || ui
                        .selectable_value(&mut self.preview3d_state.sim_mode, SimMode::SdfUndercut, "4/5-Axis SDF")
                        .changed();
                if mode_changed {
                    self.preview3d_state.invalidate();
                }

                if ui.button(if self.preview3d_state.playing { "Pause" } else { "Play Sim" }).clicked() {
                    self.preview3d_state.playing = !self.preview3d_state.playing;
                    if self.preview3d_state.playing && self.preview3d_state.sim_progress >= 0.995 {
                        self.preview3d_state.sim_progress = 0.001;
                    }
                    self.preview3d_state.invalidate();
                }
                let cur_spd_lbl = if self.preview3d_state.sim_speed < 1.0 {
                    format!("{}x", self.preview3d_state.sim_speed)
                } else {
                    format!("{:.0}x", self.preview3d_state.sim_speed)
                };
                egui::ComboBox::from_id_salt("sim_speed_cb")
                    .selected_text(cur_spd_lbl)
                    .width(62.0)
                    .show_ui(ui, |ui| {
                        for spd in [0.1f32, 0.25, 0.5, 1.0, 2.0, 5.0, 10.0] {
                            let lbl = if spd < 1.0 {
                                format!("{spd}x")
                            } else {
                                format!("{spd:.0}x")
                            };
                            ui.selectable_value(&mut self.preview3d_state.sim_speed, spd, lbl);
                        }
                    });
                if ui
                    .add(egui::Slider::new(&mut self.preview3d_state.sim_progress, 0.0..=1.0).text("Sim"))
                    .changed()
                {
                    self.preview3d_state.invalidate();
                }
                if ui.button("Reset 3D View").clicked() {
                    self.preview3d_state
                        .reset_view(self.state.job.width_mm as f32, self.state.job.height_mm as f32);
                }

                ui.separator();
                ui.label(RichText::new(&self.status_text).small());
            });
        });
    }
}

impl eframe::App for CarveForgeStudio {
    fn update(&mut self, ctx: &Context, _frame: &mut eframe::Frame) {
        let theme = get_theme(&self.theme_id);
        ctx.set_visuals(theme.to_egui_visuals());

        // Global shortcuts: Ctrl+Z (Undo), Ctrl+Y/Ctrl+Shift+Z (Redo), Ctrl+A (Select All), S (Scale), Delete
        if !ctx.wants_keyboard_input() {
            let (do_undo, do_redo, do_select_all, do_scale, do_delete) = ctx.input(|i| {
                let cmd = i.modifiers.command;
                let shift = i.modifiers.shift;
                let undo = cmd && !shift && i.key_pressed(egui::Key::Z);
                let redo = (cmd && i.key_pressed(egui::Key::Y))
                    || (cmd && shift && i.key_pressed(egui::Key::Z));
                let sel_all = cmd && !shift && i.key_pressed(egui::Key::A);
                let scale = !cmd && !i.modifiers.alt && i.key_pressed(egui::Key::S);
                let del = i.key_pressed(egui::Key::Delete);
                (undo, redo, sel_all, scale, del)
            });
            if do_undo {
                self.undo();
            } else if do_redo {
                self.redo();
            } else if do_select_all {
                self.state.selected_shape_ids = self
                    .state
                    .shapes
                    .iter()
                    .filter(|s| s.visible && !self.state.hidden_layers.contains(&s.layer))
                    .map(|s| s.id.clone())
                    .collect();
                self.status_text = format!("Selected all {} visible shapes.", self.state.selected_shape_ids.len());
            } else if do_scale {
                self.scale_dialog_open = !self.scale_dialog_open;
            } else if do_delete {
                self.delete_selected_objects();
            }
        }

        // Time-based simulation playback animation with speed modifier (1.0x ~= 28s full job)
        if self.preview3d_state.playing {
            let dt = ctx.input(|i| i.stable_dt).clamp(0.001, 0.1);
            let delta = dt * 0.035 * self.preview3d_state.sim_speed.clamp(0.05, 20.0);
            self.preview3d_state.sim_progress = (self.preview3d_state.sim_progress + delta).min(1.0);
            if self.preview3d_state.sim_progress >= 1.0 {
                self.preview3d_state.playing = false;
            }
            self.preview3d_state.invalidate();
            ctx.request_repaint();
        }

        // Handle --screenshot capture once rendered
        if let Some(ref out_path) = self.screenshot_path {
            self.frame_count += 1;
            if self.frame_count == 3 && !self.screenshot_requested {
                ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot);
                self.screenshot_requested = true;
            }
            let captured = ctx.input(|i| {
                i.events.iter().find_map(|ev| match ev {
                    egui::Event::Screenshot { image, .. } => Some(image.clone()),
                    _ => None,
                })
            });
            if let Some(img) = captured {
                let w = img.width() as u32;
                let h = img.height() as u32;
                let rgba: Vec<u8> = img.pixels.iter().flat_map(|c| c.to_array()).collect();
                if let Some(buf) = image::RgbaImage::from_raw(w, h, rgba) {
                    let _ = buf.save(out_path);
                }
                ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            } else {
                ctx.request_repaint();
            }
        }

        self.render_top_bar(ctx);
        self.render_bottom_bar(ctx);
        self.render_inspector(ctx);
        self.render_import_3d_dialog(ctx);
        self.render_scale_dialog(ctx);
        self.render_startup_dialog(ctx);
        self.machine_ui.show(ctx, &self.controller, &self.state);

        let mut canvas_mutated = false;
        CentralPanel::default().show(ctx, |ui| {
            let avail = ui.available_rect_before_wrap();
            match self.view_mode {
                ViewMode::TwoD => {
                    let (_, m) = self.canvas2d.show(ui, avail, &mut self.state, theme);
                    canvas_mutated |= m;
                }
                ViewMode::ThreeD => {
                    self.preview3d
                        .show(ui, avail, &self.state, &mut self.preview3d_state, theme);
                }
                ViewMode::Split => {
                    let mid_x = avail.center().x;
                    let left_rect = Rect::from_min_max(avail.min, Pos2::new(mid_x - 2.0, avail.max.y));
                    let right_rect = Rect::from_min_max(Pos2::new(mid_x + 2.0, avail.min.y), avail.max);
                    ui.allocate_new_ui(egui::UiBuilder::new().max_rect(left_rect), |ui| {
                        let (_, m) = self.canvas2d.show(ui, left_rect, &mut self.state, theme);
                        canvas_mutated |= m;
                    });
                    ui.painter().line_segment(
                        [Pos2::new(mid_x, avail.top()), Pos2::new(mid_x, avail.bottom())],
                        egui::Stroke::new(2.0_f32, theme.border_color()),
                    );
                    ui.allocate_new_ui(egui::UiBuilder::new().max_rect(right_rect), |ui| {
                        self.preview3d
                            .show(ui, right_rect, &self.state, &mut self.preview3d_state, theme);
                    });
                }
            }
        });

        if let Some(snap) = self.canvas2d.pending_undo_snapshot.take() {
            self.undo_stack.push(snap);
            if self.undo_stack.len() > 40 {
                self.undo_stack.remove(0);
            }
            self.redo_stack.clear();
        }
        if canvas_mutated {
            self.recompute_all();
        }
    }
}
