//! Interactive 2D vector CAD viewport with rulers, grid snap, shape drawing, selection, and toolpath overlays.

use std::collections::HashMap;

use egui::{
    Align2, Color32, ColorImage, FontId, Pos2, Rect, Response, Sense, Stroke, TextureHandle,
    TextureOptions, Ui, Vec2,
};

use crate::geometry::{point_in_polygon, point_to_polygon_dist, shape_bounds, shape_to_polylines};
use crate::models::{clone_state_for_undo, new_id, ProjectState, Shape, MM_PER_INCH};
use crate::themes::ThemePalette;

const RULER_SIZE: f32 = 24.0;

fn material_color(mat: &str) -> Color32 {
    match mat {
        "maple" => Color32::from_rgb(173, 143, 102),
        "mdf" => Color32::from_rgb(117, 97, 71),
        "acrylic" => Color32::from_rgb(41, 71, 97),
        "aluminum" => Color32::from_rgb(140, 148, 158),
        _ => Color32::from_rgb(71, 48, 33), // walnut
    }
}

fn toolpath_color(kind: &str) -> Color32 {
    match kind {
        "pocket" => Color32::from_rgb(245, 158, 20),
        "vcarve" | "carve25d" => Color32::from_rgb(232, 120, 247),
        "drill" => Color32::from_rgb(51, 212, 153),
        "rough3d" => Color32::from_rgb(240, 64, 97),
        "finish3d" => Color32::from_rgb(245, 115, 184),
        _ => Color32::from_rgb(56, 191, 250),
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DrawTool {
    Select,
    Rect,
    Circle,
    Polygon,
    Polyline,
    Text,
}

pub struct Canvas2DState {
    pub active_tool: DrawTool,
    pub snap_enabled: bool,
    pub snap_step_mm: f64,
    pub show_toolpaths: bool,
    pub show_bit_width: bool,
    pub zoom: f32,
    pub pan_x: f32,
    pub pan_y: f32,
    pub needs_initial_fit: bool,
    pub cursor_mm: (f64, f64),
    // Interaction
    drag_start_world: Option<(f64, f64)>,
    draft_box: Option<(f64, f64, f64, f64)>,
    marquee_box: Option<(f64, f64, f64, f64)>,
    move_orig: Vec<(String, f64, f64)>,
    polyline_pts: Vec<(f64, f64)>,
    pre_drag_snapshot: Option<ProjectState>,
    pub pending_undo_snapshot: Option<ProjectState>,
    // Cached 3D model relief textures
    model_textures: HashMap<(String, usize), TextureHandle>,
}

impl Default for Canvas2DState {
    fn default() -> Self {
        Self {
            active_tool: DrawTool::Select,
            snap_enabled: true,
            snap_step_mm: 5.0,
            show_toolpaths: true,
            show_bit_width: true,
            zoom: 2.0,
            pan_x: 50.0,
            pan_y: 50.0,
            needs_initial_fit: true,
            cursor_mm: (0.0, 0.0),
            drag_start_world: None,
            draft_box: None,
            marquee_box: None,
            move_orig: Vec::new(),
            polyline_pts: Vec::new(),
            pre_drag_snapshot: None,
            pending_undo_snapshot: None,
            model_textures: HashMap::new(),
        }
    }
}

impl Canvas2DState {
    pub fn fit_to_material(&mut self, rect: Rect, job_w: f64, job_h: f64) {
        let avail_w = (rect.width() - RULER_SIZE - 40.0).max(40.0);
        let avail_h = (rect.height() - RULER_SIZE - 40.0).max(40.0);
        let zx = avail_w / (job_w.max(1.0) as f32);
        let zy = avail_h / (job_h.max(1.0) as f32);
        self.zoom = zx.min(zy).clamp(0.15, 30.0);
        let draw_w = job_w as f32 * self.zoom;
        let draw_h = job_h as f32 * self.zoom;
        self.pan_x = (avail_w - draw_w) * 0.5 + 20.0;
        self.pan_y = (avail_h - draw_h) * 0.5 + 20.0;
        self.needs_initial_fit = false;
    }

    pub fn world_to_screen(&self, rect: Rect, wx: f64, wy: f64) -> Pos2 {
        let sx = rect.left() + RULER_SIZE + self.pan_x + wx as f32 * self.zoom;
        let sy = rect.bottom() - self.pan_y - wy as f32 * self.zoom;
        Pos2::new(sx, sy)
    }

    pub fn screen_to_world(&self, rect: Rect, pos: Pos2) -> (f64, f64) {
        let wx = ((pos.x - rect.left() - RULER_SIZE - self.pan_x) / self.zoom) as f64;
        let wy = ((rect.bottom() - self.pan_y - pos.y) / self.zoom) as f64;
        (wx, wy)
    }

    pub fn snap_pt(&self, wx: f64, wy: f64) -> (f64, f64) {
        if !self.snap_enabled || self.snap_step_mm <= 0.0 {
            return (wx, wy);
        }
        let s = self.snap_step_mm;
        ((wx / s).round() * s, (wy / s).round() * s)
    }

    pub fn finish_polyline(&mut self, state: &mut ProjectState) -> bool {
        if self.polyline_pts.len() >= 2 {
            self.pending_undo_snapshot = Some(clone_state_for_undo(state));
            let pts = std::mem::take(&mut self.polyline_pts);
            let shp = crate::importers::make_polyline_shape(
                new_id("shp"),
                format!("Polyline {}", state.shapes.len() + 1),
                vec![pts],
                false,
                "Default".into(),
            );
            state.selected_shape_ids = vec![shp.id.clone()];
            state.shapes.push(shp);
            return true;
        }
        self.polyline_pts.clear();
        false
    }

    /// Renders the 2D CAD canvas. Returns `true` if ProjectState was mutated (requiring toolpath recompute).
    pub fn show(
        &mut self,
        ui: &mut Ui,
        rect: Rect,
        state: &mut ProjectState,
        theme: &ThemePalette,
    ) -> (Response, bool) {
        if self.needs_initial_fit && rect.width() > 60.0 && rect.height() > 60.0 {
            self.fit_to_material(rect, state.job.width_mm, state.job.height_mm);
        }

        let resp = ui.allocate_rect(rect, Sense::click_and_drag());
        let mut mutated = false;

        // Track cursor world coords
        if let Some(hover) = resp.hover_pos() {
            let (wx, wy) = self.screen_to_world(rect, hover);
            self.cursor_mm = (wx, wy);
        }

        // Scroll zoom
        if resp.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll.abs() > 0.01 {
                if let Some(pos) = resp.hover_pos() {
                    let (wx, wy) = self.screen_to_world(rect, pos);
                    let factor = (1.0 + scroll * 0.0018).clamp(0.5, 2.0);
                    self.zoom = (self.zoom * factor).clamp(0.15, 40.0);
                    let new_s = self.world_to_screen(rect, wx, wy);
                    self.pan_x += pos.x - new_s.x;
                    self.pan_y -= pos.y - new_s.y;
                }
            }
        }

        // Middle / right mouse pan
        if resp.dragged_by(egui::PointerButton::Middle) || resp.dragged_by(egui::PointerButton::Secondary) {
            let d = resp.drag_delta();
            self.pan_x += d.x;
            self.pan_y -= d.y;
        }

        // Primary mouse interactions
        if resp.double_clicked() && self.active_tool == DrawTool::Polyline {
            mutated |= self.finish_polyline(state);
        } else if resp.clicked_by(egui::PointerButton::Primary) {
            if let Some(pos) = resp.interact_pointer_pos() {
                let (wx, wy) = self.screen_to_world(rect, pos);
                let (sx, sy) = self.snap_pt(wx, wy);
                match self.active_tool {
                    DrawTool::Select => {
                        let hit = hit_test_shape(state, wx, wy, 6.0 / self.zoom as f64);
                        if let Some(id) = hit {
                            let shift = ui.input(|i| i.modifiers.shift);
                            if shift {
                                if state.selected_shape_ids.contains(&id) {
                                    state.selected_shape_ids.retain(|s| s != &id);
                                } else {
                                    state.selected_shape_ids.push(id);
                                }
                            } else {
                                state.selected_shape_ids = vec![id];
                            }
                        } else {
                            state.selected_shape_ids.clear();
                        }
                    }
                    DrawTool::Polyline => {
                        self.polyline_pts.push((sx, sy));
                    }
                    DrawTool::Text => {
                        self.pending_undo_snapshot = Some(clone_state_for_undo(state));
                        let shp = Shape {
                            id: new_id("shp"),
                            name: format!("Text {}", state.shapes.len() + 1),
                            kind: "text".into(),
                            x: sx,
                            y: sy,
                            text: "CARVE".into(),
                            font_size_mm: 20.0,
                            ..Shape::default()
                        };
                        state.selected_shape_ids = vec![shp.id.clone()];
                        state.shapes.push(shp);
                        self.active_tool = DrawTool::Select;
                        mutated = true;
                    }
                    _ => {}
                }
            }
        }

        if resp.drag_started_by(egui::PointerButton::Primary) {
            if let Some(pos) = resp.interact_pointer_pos() {
                let (wx, wy) = self.screen_to_world(rect, pos);
                let (sx, sy) = self.snap_pt(wx, wy);
                self.pre_drag_snapshot = Some(clone_state_for_undo(state));
                if self.active_tool == DrawTool::Select {
                    if let Some(hit) = hit_test_shape(state, wx, wy, 6.0 / self.zoom as f64) {
                        self.drag_start_world = Some((sx, sy));
                        if !state.selected_shape_ids.contains(&hit) {
                            state.selected_shape_ids = vec![hit];
                        }
                        self.move_orig = state
                            .shapes
                            .iter()
                            .filter(|s| state.selected_shape_ids.contains(&s.id) && !s.locked)
                            .map(|s| (s.id.clone(), s.x, s.y))
                            .collect();
                        self.marquee_box = None;
                    } else {
                        // Started dragging on empty canvas -> marquee multi-select box
                        self.drag_start_world = Some((wx, wy));
                        self.move_orig.clear();
                        self.marquee_box = Some((wx, wy, wx, wy));
                    }
                } else {
                    self.drag_start_world = Some((sx, sy));
                }
            }
        }

        if resp.dragged_by(egui::PointerButton::Primary) {
            if let (Some(pos), Some((x0, y0))) = (resp.interact_pointer_pos(), self.drag_start_world) {
                let (wx, wy) = self.screen_to_world(rect, pos);
                let (sx, sy) = self.snap_pt(wx, wy);
                match self.active_tool {
                    DrawTool::Select => {
                        if self.marquee_box.is_some() {
                            self.marquee_box = Some((x0.min(wx), y0.min(wy), x0.max(wx), y0.max(wy)));
                        } else {
                            let dx = sx - x0;
                            let dy = sy - y0;
                            for (id, ox, oy) in &self.move_orig {
                                if let Some(shp) = state.shapes.iter_mut().find(|s| &s.id == id) {
                                    shp.x = ox + dx;
                                    shp.y = oy + dy;
                                }
                            }
                        }
                    }
                    DrawTool::Rect | DrawTool::Circle | DrawTool::Polygon => {
                        self.draft_box = Some((x0.min(sx), y0.min(sy), x0.max(sx), y0.max(sy)));
                    }
                    _ => {}
                }
            }
        }

        if resp.drag_stopped_by(egui::PointerButton::Primary) {
            if let Some((mx0, my0, mx1, my1)) = self.marquee_box.take() {
                if (mx1 - mx0).abs() > 0.5 || (my1 - my0).abs() > 0.5 {
                    let additive = ui.input(|i| i.modifiers.shift || i.modifiers.command);
                    if !additive {
                        state.selected_shape_ids.clear();
                    }
                    for shp in &state.shapes {
                        if !shp.visible || state.hidden_layers.contains(&shp.layer) {
                            continue;
                        }
                        let (bx0, by0, bx1, by1) = shape_bounds(shp);
                        let overlaps = bx1 >= mx0 && bx0 <= mx1 && by1 >= my0 && by0 <= my1;
                        if overlaps && !state.selected_shape_ids.contains(&shp.id) {
                            state.selected_shape_ids.push(shp.id.clone());
                        }
                    }
                }
            } else if self.active_tool == DrawTool::Select && !self.move_orig.is_empty() {
                let actually_moved = self.move_orig.iter().any(|(id, ox, oy)| {
                    state
                        .shapes
                        .iter()
                        .find(|s| &s.id == id)
                        .map_or(false, |s| (s.x - ox).abs() > 1e-4 || (s.y - oy).abs() > 1e-4)
                });
                if actually_moved {
                    self.pending_undo_snapshot = self.pre_drag_snapshot.take();
                    mutated = true;
                }
            }
            if let Some((x0, y0, x1, y1)) = self.draft_box.take() {
                let w = (x1 - x0).abs();
                let h = (y1 - y0).abs();
                if w > 1.0 && h > 1.0 {
                    self.pending_undo_snapshot = self.pre_drag_snapshot.take();
                    let kind = match self.active_tool {
                        DrawTool::Circle => "circle",
                        DrawTool::Polygon => "polygon",
                        _ => "rect",
                    };
                    let shp = Shape {
                        id: new_id("shp"),
                        name: format!("{} {}", kind, state.shapes.len() + 1),
                        kind: kind.into(),
                        x: 0.5 * (x0 + x1),
                        y: 0.5 * (y0 + y1),
                        width: w,
                        height: if kind == "circle" { w.max(h) } else { h },
                        ..Shape::default()
                    };
                    state.selected_shape_ids = vec![shp.id.clone()];
                    state.shapes.push(shp);
                    self.active_tool = DrawTool::Select;
                    mutated = true;
                }
            }
            self.pre_drag_snapshot = None;
            self.drag_start_world = None;
            self.move_orig.clear();
        }

        // ---- Painting ----
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 0.0, ThemePalette::rgb_to_color32(theme.canvas_bg, 1.0));

        let plot_rect = Rect::from_min_max(
            Pos2::new(rect.left() + RULER_SIZE, rect.top() + RULER_SIZE),
            rect.max,
        );
        let plot_painter = ui.painter_at(plot_rect);

        // Grid
        let step_mm = if self.zoom < 0.8 { 50.0 } else if self.zoom < 2.0 { 20.0 } else { 10.0 };
        let (vis_x0, vis_y1) = self.screen_to_world(rect, plot_rect.left_top());
        let (vis_x1, vis_y0) = self.screen_to_world(rect, plot_rect.right_bottom());
        let gx0 = (vis_x0 / step_mm).floor() as i32;
        let gx1 = (vis_x1 / step_mm).ceil() as i32;
        let gy0 = (vis_y0 / step_mm).floor() as i32;
        let gy1 = (vis_y1 / step_mm).ceil() as i32;
        let minor_col = ThemePalette::rgb_to_color32(theme.grid_minor, 1.0);
        let major_col = ThemePalette::rgb_to_color32(theme.grid_major, 1.0);

        for ix in gx0..=gx1 {
            let x = ix as f64 * step_mm;
            let p = self.world_to_screen(rect, x, 0.0);
            let col = if ix % 5 == 0 { major_col } else { minor_col };
            plot_painter.line_segment(
                [Pos2::new(p.x, plot_rect.top()), Pos2::new(p.x, plot_rect.bottom())],
                Stroke::new(1.0, col),
            );
        }
        for iy in gy0..=gy1 {
            let y = iy as f64 * step_mm;
            let p = self.world_to_screen(rect, 0.0, y);
            let col = if iy % 5 == 0 { major_col } else { minor_col };
            plot_painter.line_segment(
                [Pos2::new(plot_rect.left(), p.y), Pos2::new(plot_rect.right(), p.y)],
                Stroke::new(1.0, col),
            );
        }

        // Stock material rectangle
        let p_bl = self.world_to_screen(rect, 0.0, 0.0);
        let p_tr = self.world_to_screen(rect, state.job.width_mm, state.job.height_mm);
        let stock_rect = Rect::from_two_pos(p_bl, p_tr);
        plot_painter.rect_filled(stock_rect, 0.0, material_color(&state.job.material).linear_multiply(0.85));
        plot_painter.rect_stroke(stock_rect, 0.0, Stroke::new(1.5, theme.border_color()));

        // 3D Model relief thumbnails
        for m3 in &state.models3d {
            if !m3.visible || m3.grid_nx < 2 || m3.grid_ny < 2 || m3.grid_z.len() != m3.grid_nx * m3.grid_ny {
                continue;
            }
            let key = (m3.id.clone(), m3.grid_nx * 10000 + m3.grid_ny + (m3.rot_x_deg + m3.rot_y_deg + m3.rot_z_deg).unsigned_abs() as usize);
            let tex_id = self.model_textures.entry(key).or_insert_with(|| {
                let mut pixels = Vec::with_capacity(m3.grid_nx * m3.grid_ny);
                for iy in (0..m3.grid_ny).rev() {
                    for ix in 0..m3.grid_nx {
                        let z = m3.grid_z[iy * m3.grid_nx + ix] as f32;
                        let r = (70.0 + z * 165.0).clamp(0.0, 255.0) as u8;
                        let g = (95.0 + z * 140.0).clamp(0.0, 255.0) as u8;
                        let b = (155.0 + z * 95.0).clamp(0.0, 255.0) as u8;
                        let a = if z > 1e-4 { 220 } else { 45 };
                        pixels.push(Color32::from_rgba_unmultiplied(r, g, b, a));
                    }
                }
                let img = ColorImage {
                    size: [m3.grid_nx, m3.grid_ny],
                    pixels,
                };
                ui.ctx().load_texture(format!("m3d_{}", m3.id), img, TextureOptions::LINEAR)
            }).id();
            let m_bl = self.world_to_screen(rect, m3.x - 0.5 * m3.width, m3.y - 0.5 * m3.height);
            let m_tr = self.world_to_screen(rect, m3.x + 0.5 * m3.width, m3.y + 0.5 * m3.height);
            let m_rect = Rect::from_two_pos(m_bl, m_tr);
            plot_painter.image(tex_id, m_rect, Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)), Color32::WHITE);
            let sel = state.selected_model3d_id.as_deref() == Some(m3.id.as_str());
            plot_painter.rect_stroke(
                m_rect,
                0.0,
                Stroke::new(if sel { 2.0 } else { 1.0 }, if sel { theme.accent_color() } else { theme.border_color() }),
            );
        }

        // Toolpath previews
        if self.show_toolpaths {
            for tp in &state.toolpaths {
                if !tp.enabled {
                    continue;
                }
                let col = toolpath_color(&tp.kind);
                let tool_diam = state
                    .tools
                    .iter()
                    .find(|t| t.id == tp.tool_id)
                    .map(|t| t.diameter_mm as f32)
                    .unwrap_or(3.0);
                for pl in &tp.preview_polylines {
                    if pl.len() < 2 {
                        continue;
                    }
                    let screen_pts: Vec<Pos2> = pl
                        .iter()
                        .map(|&(x, y)| self.world_to_screen(rect, x, y))
                        .collect();
                    if self.show_bit_width {
                        plot_painter.add(egui::Shape::line(
                            screen_pts.clone(),
                            Stroke::new((tool_diam * self.zoom).clamp(1.5, 40.0), col.linear_multiply(0.18)),
                        ));
                    }
                    plot_painter.add(egui::Shape::line(screen_pts, Stroke::new(1.4, col)));
                }
            }
        }

        // 2D Shapes
        let idle_col = ThemePalette::rgb_to_color32(theme.vector_idle, 1.0);
        let sel_col = ThemePalette::rgb_to_color32(theme.vector_selected, 1.0);
        for shp in &state.shapes {
            if !shp.visible || state.hidden_layers.contains(&shp.layer) {
                continue;
            }
            let selected = state.selected_shape_ids.contains(&shp.id);
            let stroke = Stroke::new(if selected { 2.2 } else { 1.4 }, if selected { sel_col } else { idle_col });
            for pl in shape_to_polylines(shp) {
                if pl.len() < 2 {
                    continue;
                }
                let pts: Vec<Pos2> = pl.iter().map(|&(x, y)| self.world_to_screen(rect, x, y)).collect();
                plot_painter.add(egui::Shape::line(pts, stroke));
            }
            if selected {
                let (x0, y0, x1, y1) = shape_bounds(shp);
                let b_rect = Rect::from_two_pos(
                    self.world_to_screen(rect, x0, y0),
                    self.world_to_screen(rect, x1, y1),
                );
                plot_painter.rect_stroke(b_rect, 0.0, Stroke::new(1.0, sel_col.linear_multiply(0.7)));
            }
        }

        // Marquee multi-select box preview
        if let Some((x0, y0, x1, y1)) = self.marquee_box {
            let r = Rect::from_two_pos(
                self.world_to_screen(rect, x0, y0),
                self.world_to_screen(rect, x1, y1),
            );
            plot_painter.rect_filled(r, 0.0, sel_col.linear_multiply(0.14));
            plot_painter.rect_stroke(r, 0.0, Stroke::new(1.5_f32, sel_col));
        }

        // Draft shape preview
        if let Some((x0, y0, x1, y1)) = self.draft_box {
            let r = Rect::from_two_pos(
                self.world_to_screen(rect, x0, y0),
                self.world_to_screen(rect, x1, y1),
            );
            plot_painter.rect_stroke(r, 0.0, Stroke::new(1.6, sel_col));
        }
        if self.polyline_pts.len() >= 2 {
            let pts: Vec<Pos2> = self.polyline_pts.iter().map(|&(x, y)| self.world_to_screen(rect, x, y)).collect();
            plot_painter.add(egui::Shape::line(pts, Stroke::new(1.8, sel_col)));
        }

        // XY Datum marker
        let (dx, dy) = match state.job.xy_datum.as_str() {
            "top_left" => (0.0, state.job.height_mm),
            "top_right" => (state.job.width_mm, state.job.height_mm),
            "bottom_right" => (state.job.width_mm, 0.0),
            "center" => (0.5 * state.job.width_mm, 0.5 * state.job.height_mm),
            _ => (0.0, 0.0),
        };
        let dp = self.world_to_screen(rect, dx, dy);
        let dcol = ThemePalette::rgb_to_color32(theme.datum_color, 1.0);
        plot_painter.circle_stroke(dp, 6.0, Stroke::new(2.0, dcol));
        plot_painter.line_segment([dp - Vec2::new(10.0, 0.0), dp + Vec2::new(10.0, 0.0)], Stroke::new(1.6, dcol));
        plot_painter.line_segment([dp - Vec2::new(0.0, 10.0), dp + Vec2::new(0.0, 10.0)], Stroke::new(1.6, dcol));

        // Rulers
        let ruler_bg = ThemePalette::rgb_to_color32(theme.ruler_bg, 1.0);
        let ruler_fg = ThemePalette::rgb_to_color32(theme.ruler_fg, 1.0);
        painter.rect_filled(
            Rect::from_min_max(rect.left_top(), Pos2::new(rect.right(), rect.top() + RULER_SIZE)),
            0.0,
            ruler_bg,
        );
        painter.rect_filled(
            Rect::from_min_max(rect.left_top(), Pos2::new(rect.left() + RULER_SIZE, rect.bottom())),
            0.0,
            ruler_bg,
        );
        let scale_u = if state.job.unit == "in" { 1.0 / MM_PER_INCH } else { 1.0 };
        let font = FontId::monospace(10.0);
        for ix in gx0..=gx1 {
            if ix % 5 != 0 {
                continue;
            }
            let x = ix as f64 * step_mm;
            let p = self.world_to_screen(rect, x, 0.0);
            if p.x > rect.left() + RULER_SIZE && p.x < rect.right() - 12.0 {
                painter.text(
                    Pos2::new(p.x + 2.0, rect.top() + 6.0),
                    Align2::LEFT_TOP,
                    format!("{:.0}", x * scale_u),
                    font.clone(),
                    ruler_fg,
                );
            }
        }
        for iy in gy0..=gy1 {
            if iy % 5 != 0 {
                continue;
            }
            let y = iy as f64 * step_mm;
            let p = self.world_to_screen(rect, 0.0, y);
            if p.y > rect.top() + RULER_SIZE + 8.0 && p.y < rect.bottom() - 8.0 {
                painter.text(
                    Pos2::new(rect.left() + 2.0, p.y),
                    Align2::LEFT_CENTER,
                    format!("{:.0}", y * scale_u),
                    font.clone(),
                    ruler_fg,
                );
            }
        }
        painter.text(
            Pos2::new(rect.left() + 4.0, rect.top() + 5.0),
            Align2::LEFT_TOP,
            &state.job.unit,
            font,
            ruler_fg,
        );

        (resp, mutated)
    }
}

fn hit_test_shape(state: &ProjectState, wx: f64, wy: f64, tol: f64) -> Option<String> {
    for shp in state.shapes.iter().rev() {
        if !shp.visible || state.hidden_layers.contains(&shp.layer) {
            continue;
        }
        for pl in shape_to_polylines(shp) {
            if point_to_polygon_dist((wx, wy), &pl) <= tol || (shp.closed && point_in_polygon((wx, wy), &pl)) {
                return Some(shp.id.clone());
            }
        }
    }
    None
}
