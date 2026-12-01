//! Hardware-accelerated OpenGL 3.3 Core Profile 3D CNC Carve Simulation & Preview (via eframe::glow).

use std::sync::{Arc, Mutex};

use eframe::egui_glow;
use eframe::glow::{self, HasContext};
use egui::{Rect, Response, Sense, Ui};

use crate::models::ProjectState;
use crate::sim_volume::{
    build_sdf_from_state, build_zmap_rgba32f, generate_material_texture, pack_tool_segments,
    SpindleTip,
};
use crate::themes::ThemePalette;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SimMode {
    ZMap3Axis,
    SdfUndercut,
}

#[derive(Debug, Clone)]
pub struct Preview3DState {
    pub yaw_deg: f32,
    pub pitch_deg: f32,
    pub distance: f32,
    pub pan: [f32; 2],
    pub sim_progress: f32,
    pub sim_speed: f32,
    pub sim_mode: SimMode,
    pub show_toolpaths: bool,
    pub playing: bool,
    pub dirty: bool,
    pub last_material: String,
    pub last_segment_count: usize,
    pub last_total_moves: usize,
    pub active_tip: Option<SpindleTip>,
}

impl Default for Preview3DState {
    fn default() -> Self {
        Self {
            yaw_deg: -38.0,
            pitch_deg: 36.0,
            distance: 420.0,
            pan: [0.0, 0.0],
            sim_progress: 1.0,
            sim_speed: 1.0,
            sim_mode: SimMode::ZMap3Axis,
            show_toolpaths: true,
            playing: false,
            dirty: true,
            last_material: String::new(),
            last_segment_count: 0,
            last_total_moves: 0,
            active_tip: None,
        }
    }
}

impl Preview3DState {
    pub fn reset_view(&mut self, stock_w: f32, stock_h: f32) {
        self.yaw_deg = -38.0;
        self.pitch_deg = 36.0;
        self.distance = stock_w.hypot(stock_h) * 1.25;
        self.pan = [0.0, 0.0];
    }

    pub fn invalidate(&mut self) {
        self.dirty = true;
    }
}

struct GlResources {
    zmap_prog: glow::Program,
    mesh_prog: glow::Program,
    line_prog: glow::Program,
    bit_prog: glow::Program,
    vao_quad: glow::VertexArray,
    _vbo_quad: glow::Buffer,
    vao_mesh: glow::VertexArray,
    vbo_mesh: glow::Buffer,
    mesh_vert_count: i32,
    vao_lines: glow::VertexArray,
    vbo_lines: glow::Buffer,
    line_vert_count: i32,
    vao_bit: glow::VertexArray,
    vbo_bit: glow::Buffer,
    tex_zmap: glow::Texture,
    tex_mat: glow::Texture,
    zmap_nx: i32,
    zmap_ny: i32,
    uploaded_gen: u64,
}

#[derive(Default)]
struct CachedGpuData {
    zmap: Option<(usize, usize, Vec<f32>)>,
    sdf: Option<Vec<f32>>,
    lines: Vec<f32>, // [x, y, z, r, g, b]
}

#[derive(Clone)]
struct RenderPayload {
    stock_w: f32,
    stock_h: f32,
    stock_t: f32,
    yaw_deg: f32,
    pitch_deg: f32,
    distance: f32,
    pan: [f32; 2],
    bg_rgb: [f32; 3],
    sim_mode: SimMode,
    show_toolpaths: bool,
    material: String,
    active_tip: Option<SpindleTip>,
    data_gen: u64,
    gpu_data: Arc<CachedGpuData>,
    mat_tex_data: Option<(usize, Vec<u8>)>,
}

pub struct Preview3DRenderer {
    gl_res: Arc<Mutex<Option<GlResources>>>,
    data_gen: u64,
    cached_gpu: Arc<CachedGpuData>,
}

impl Default for Preview3DRenderer {
    fn default() -> Self {
        Self {
            gl_res: Arc::new(Mutex::new(None)),
            data_gen: 0,
            cached_gpu: Arc::new(CachedGpuData::default()),
        }
    }
}

impl Preview3DRenderer {
    pub fn rebuild_cpu_data(&mut self, state: &ProjectState, pstate: &mut Preview3DState) {
        let (_flat, segs, tip, total_moves) = pack_tool_segments(state, pstate.sim_progress);
        pstate.last_segment_count = segs.len();
        pstate.last_total_moves = total_moves;
        pstate.active_tip = tip;

        let w = state.job.width_mm.max(10.0) as f32;
        let h = state.job.height_mm.max(10.0) as f32;
        let t = state.job.thickness_mm.max(2.0) as f32;

        let (zmap_opt, sdf_opt) = match pstate.sim_mode {
            SimMode::ZMap3Axis => {
                // Use 512 during live playback for silky frame rates, full 1024 when paused/static
                let nx = if pstate.playing { 512usize } else { 1024usize };
                let ny = ((nx as f32 * (h / w)).round() as usize).clamp(240, nx);
                let zmap = build_zmap_rgba32f(w, h, t, &segs, nx, ny);
                (Some((nx, ny, zmap)), None)
            }
            SimMode::SdfUndercut => {
                let sdf = build_sdf_from_state(state, pstate.sim_progress);
                let mesh = sdf.extract_mesh(44, 32, 16);
                (None, Some(mesh))
            }
        };

        // Build 3D toolpath line vertices [x, y, z, r, g, b]
        let mut lines = Vec::new();
        for tp in &state.toolpaths {
            if !tp.enabled {
                continue;
            }
            let (fr, fg, fb) = match tp.kind.as_str() {
                "pocket" => (0.96, 0.62, 0.08),
                "vcarve" | "carve25d" => (0.91, 0.47, 0.97),
                "drill" => (0.20, 0.83, 0.60),
                "rough3d" => (0.94, 0.25, 0.38),
                "finish3d" => (0.96, 0.45, 0.72),
                _ => (0.22, 0.75, 0.98),
            };
            for mv in &tp.moves {
                let (r, g, b) = if mv.rapid { (0.35, 0.55, 0.75) } else { (fr, fg, fb) };
                lines.extend_from_slice(&[
                    mv.x0 as f32, mv.y0 as f32, mv.z0 as f32, r, g, b,
                    mv.x1 as f32, mv.y1 as f32, mv.z1 as f32, r, g, b,
                ]);
            }
        }
        self.data_gen = self.data_gen.wrapping_add(1).max(1);
        self.cached_gpu = Arc::new(CachedGpuData {
            zmap: zmap_opt,
            sdf: sdf_opt,
            lines,
        });
        pstate.dirty = false;
    }

    pub fn show(
        &mut self,
        ui: &mut Ui,
        rect: Rect,
        state: &ProjectState,
        pstate: &mut Preview3DState,
        theme: &ThemePalette,
    ) -> Response {
        let resp = ui.allocate_rect(rect, Sense::click_and_drag());

        if resp.dragged_by(egui::PointerButton::Primary) {
            let delta = resp.drag_delta();
            pstate.yaw_deg = (pstate.yaw_deg + delta.x * 0.45) % 360.0;
            pstate.pitch_deg = (pstate.pitch_deg + delta.y * 0.45).clamp(5.0, 88.0);
        }
        if resp.dragged_by(egui::PointerButton::Secondary) || resp.dragged_by(egui::PointerButton::Middle) {
            let delta = resp.drag_delta();
            let scale = pstate.distance * 0.0015;
            pstate.pan[0] -= delta.x * scale;
            pstate.pan[1] += delta.y * scale;
        }
        if resp.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll.abs() > 0.01 {
                pstate.distance = (pstate.distance * (1.0 - scroll * 0.0015)).clamp(40.0, 2500.0);
            }
        }
        if resp.double_clicked() {
            pstate.reset_view(state.job.width_mm as f32, state.job.height_mm as f32);
        }

        let mut need_mat_upload = false;
        if pstate.last_material != state.job.material {
            pstate.last_material = state.job.material.clone();
            need_mat_upload = true;
        }

        if pstate.dirty || self.data_gen == 0 {
            self.rebuild_cpu_data(state, pstate);
        }

        let mat_tex_data = if need_mat_upload {
            Some((128usize, generate_material_texture(&state.job.material, 128)))
        } else {
            None
        };

        let payload = RenderPayload {
            stock_w: state.job.width_mm.max(10.0) as f32,
            stock_h: state.job.height_mm.max(10.0) as f32,
            stock_t: state.job.thickness_mm.max(2.0) as f32,
            yaw_deg: pstate.yaw_deg,
            pitch_deg: pstate.pitch_deg,
            distance: pstate.distance,
            pan: pstate.pan,
            bg_rgb: theme.canvas_bg,
            sim_mode: pstate.sim_mode,
            show_toolpaths: pstate.show_toolpaths,
            material: state.job.material.clone(),
            active_tip: pstate.active_tip,
            data_gen: self.data_gen,
            gpu_data: Arc::clone(&self.cached_gpu),
            mat_tex_data,
        };

        let gl_res = Arc::clone(&self.gl_res);
        let cb = egui_glow::CallbackFn::new(move |info, painter| {
            let gl = painter.gl();
            let mut guard = gl_res.lock().unwrap();
            if guard.is_none() {
                if let Ok(res) = unsafe { init_gl_resources(gl, &payload.material) } {
                    *guard = Some(res);
                }
            }
            if let Some(res) = guard.as_mut() {
                unsafe {
                    render_gl(gl, res, &payload, &info);
                }
            }
        });

        ui.painter_at(rect).add(egui::PaintCallback {
            rect,
            callback: Arc::new(cb),
        });

        resp
    }
}

// ---------------------------------------------------------------------------
// OpenGL 3.3 Core Profile Shaders & Math
// ---------------------------------------------------------------------------

const ZMAP_VS: &str = r#"#version 330 core
layout(location = 0) in vec2 a_pos;
out vec2 v_ndc;
void main() {
    v_ndc = a_pos;
    gl_Position = vec4(a_pos, 0.0, 1.0);
}
"#;

const ZMAP_FS: &str = r#"#version 330 core
in vec2 v_ndc;
out vec4 frag_color;

uniform sampler2D u_zmap;
uniform sampler2D u_mat;
uniform vec3 u_stock;       // (W, H, T)
uniform vec3 u_cam_pos;
uniform vec3 u_cam_fwd;
uniform vec3 u_cam_right;
uniform vec3 u_cam_up;
uniform float u_tan_half_fov;
uniform float u_aspect;
uniform vec3 u_bg;

vec2 intersect_box(vec3 ro, vec3 rd, vec3 bmin, vec3 bmax) {
    vec3 inv = 1.0 / rd;
    vec3 t0 = (bmin - ro) * inv;
    vec3 t1 = (bmax - ro) * inv;
    vec3 tmin = min(t0, t1);
    vec3 tmax = max(t0, t1);
    float tn = max(max(tmin.x, tmin.y), tmin.z);
    float tf = min(min(tmax.x, tmax.y), tmax.z);
    return vec2(tn, tf);
}

vec4 sample_z(vec2 xy) {
    vec2 uv = clamp(xy / u_stock.xy, vec2(0.0), vec2(1.0));
    return texture(u_zmap, uv);
}

vec3 triplanar_mat(vec3 p, vec3 n, float cut_tag) {
    vec3 w = abs(n);
    w = max(w - 0.2, 0.001);
    w /= (w.x + w.y + w.z);
    float sc = 0.014;
    vec3 cx = texture(u_mat, p.yz * sc).rgb;
    vec3 cy = texture(u_mat, p.xz * sc).rgb;
    vec3 cz = texture(u_mat, p.xy * sc).rgb;
    vec3 col = cx * w.x + cy * w.y + cz * w.z;
    // Differentiate freshly carved wood/metal from uncut stock surface
    if (cut_tag > 0.5) {
        col = mix(col * 1.18 + vec3(0.04, 0.025, 0.01), col * 0.88, clamp(abs(n.z), 0.0, 1.0) * 0.2);
    }
    return col;
}

void main() {
    vec3 rd = normalize(
        u_cam_fwd
        + v_ndc.x * u_aspect * u_tan_half_fov * u_cam_right
        + v_ndc.y * u_tan_half_fov * u_cam_up
    );
    vec3 ro = u_cam_pos;
    vec3 bmin = vec3(0.0, 0.0, -u_stock.z);
    vec3 bmax = vec3(u_stock.x, u_stock.y, 0.0);

    vec2 hit = intersect_box(ro, rd, bmin, bmax);
    if (hit.y < max(hit.x, 0.0)) {
        // Subtle studio floor gradient
        float g = clamp(v_ndc.y * 0.5 + 0.5, 0.0, 1.0);
        frag_color = vec4(mix(u_bg * 0.85, u_bg * 1.15, g), 1.0);
        return;
    }

    float t_start = max(hit.x, 0.0);
    float t_end = hit.y;
    const int STEPS = 96;
    float dt = (t_end - t_start) / float(STEPS);

    bool found = false;
    float t_hit = t_start;
    vec3 p_hit = ro + rd * t_start;
    vec4 z_info = sample_z(p_hit.xy);

    // Check if entry point is already inside stock (side wall or top)
    if (p_hit.z <= z_info.r + 0.02) {
        found = true;
    } else {
        float prev_t = t_start;
        for (int i = 1; i <= STEPS; ++i) {
            float t = t_start + float(i) * dt;
            vec3 p = ro + rd * t;
            vec4 zi = sample_z(p.xy);
            if (p.z <= zi.r) {
                // Binary search refinement for crisp pocket walls & V-carve edges
                float lo = prev_t;
                float hi = t;
                for (int k = 0; k < 6; ++k) {
                    float mid = 0.5 * (lo + hi);
                    vec3 pm = ro + rd * mid;
                    if (pm.z <= sample_z(pm.xy).r) {
                        hi = mid;
                    } else {
                        lo = mid;
                    }
                }
                t_hit = hi;
                p_hit = ro + rd * t_hit;
                z_info = sample_z(p_hit.xy);
                found = true;
                break;
            }
            prev_t = t;
        }
    }

    if (!found) {
        frag_color = vec4(u_bg, 1.0);
        return;
    }

    // Compute crisp normal (side box walls vs carved heightfield)
    vec3 n;
    float eps = 0.15;
    if (p_hit.x <= eps) {
        n = vec3(-1.0, 0.0, 0.0);
    } else if (p_hit.x >= u_stock.x - eps) {
        n = vec3(1.0, 0.0, 0.0);
    } else if (p_hit.y <= eps) {
        n = vec3(0.0, -1.0, 0.0);
    } else if (p_hit.y >= u_stock.y - eps) {
        n = vec3(0.0, 1.0, 0.0);
    } else if (p_hit.z <= -u_stock.z + eps) {
        n = vec3(0.0, 0.0, -1.0);
    } else {
        float h_step = max(u_stock.x, u_stock.y) / 1024.0;
        // 3x3 Sobel normal filter for anti-aliased angled walls
        float z_tl = sample_z(p_hit.xy + vec2(-h_step,  h_step)).r;
        float z_t  = sample_z(p_hit.xy + vec2( 0.0,     h_step)).r;
        float z_tr = sample_z(p_hit.xy + vec2( h_step,  h_step)).r;
        float z_l  = sample_z(p_hit.xy + vec2(-h_step,  0.0   )).r;
        float z_r  = sample_z(p_hit.xy + vec2( h_step,  0.0   )).r;
        float z_bl = sample_z(p_hit.xy + vec2(-h_step, -h_step)).r;
        float z_b  = sample_z(p_hit.xy + vec2( 0.0,    -h_step)).r;
        float z_br = sample_z(p_hit.xy + vec2( h_step, -h_step)).r;
        float dzdx = (z_tr + 2.0 * z_r + z_br) - (z_tl + 2.0 * z_l + z_bl);
        float dzdy = (z_tl + 2.0 * z_t + z_tr) - (z_bl + 2.0 * z_b + z_br);
        n = normalize(vec3(-dzdx, -dzdy, 8.0 * h_step));
    }

    // Horizon AO approximation inside carved pockets
    float ao = 1.0;
    float ao_r = 2.5;
    float occ = 0.0;
    occ += max(0.0, sample_z(p_hit.xy + vec2(ao_r, 0.0)).r - p_hit.z);
    occ += max(0.0, sample_z(p_hit.xy - vec2(ao_r, 0.0)).r - p_hit.z);
    occ += max(0.0, sample_z(p_hit.xy + vec2(0.0, ao_r)).r - p_hit.z);
    occ += max(0.0, sample_z(p_hit.xy - vec2(0.0, ao_r)).r - p_hit.z);
    ao = clamp(1.0 - occ * 0.085, 0.35, 1.0);

    vec3 albedo = triplanar_mat(p_hit, n, z_info.g);
    vec3 l1 = normalize(vec3(0.55, -0.45, 0.72));
    vec3 l2 = normalize(vec3(-0.6, 0.5, 0.55));
    float diff1 = max(dot(n, l1), 0.0);
    float diff2 = max(dot(n, l2), 0.0) * 0.35;
    vec3 hvec = normalize(l1 - rd);
    float spec = pow(max(dot(n, hvec), 0.0), 32.0) * 0.18;
    vec3 color = albedo * (0.28 * ao + (diff1 + diff2) * ao) + vec3(spec);
    frag_color = vec4(color, 1.0);
}
"#;

const MESH_VS: &str = r#"#version 330 core
layout(location = 0) in vec3 a_pos;
layout(location = 1) in vec3 a_norm;
layout(location = 2) in float a_cut;
uniform mat4 u_mvp;
out vec3 v_pos;
out vec3 v_norm;
out float v_cut;
void main() {
    v_pos = a_pos;
    v_norm = a_norm;
    v_cut = a_cut;
    gl_Position = u_mvp * vec4(a_pos, 1.0);
}
"#;

const MESH_FS: &str = r#"#version 330 core
in vec3 v_pos;
in vec3 v_norm;
in float v_cut;
uniform sampler2D u_mat;
out vec4 frag_color;
void main() {
    vec3 n = normalize(v_norm);
    vec3 w = abs(n);
    w /= max(w.x + w.y + w.z, 0.001);
    float sc = 0.014;
    vec3 albedo = texture(u_mat, v_pos.yz * sc).rgb * w.x
                + texture(u_mat, v_pos.xz * sc).rgb * w.y
                + texture(u_mat, v_pos.xy * sc).rgb * w.z;
    if (v_cut > 0.5) albedo = albedo * 1.15 + vec3(0.03, 0.02, 0.01);
    vec3 l1 = normalize(vec3(0.55, -0.45, 0.72));
    float diff = max(dot(n, l1), 0.0);
    frag_color = vec4(albedo * (0.30 + 0.70 * diff), 1.0);
}
"#;

const LINE_VS: &str = r#"#version 330 core
layout(location = 0) in vec3 a_pos;
layout(location = 1) in vec3 a_col;
uniform mat4 u_mvp;
out vec3 v_col;
void main() {
    v_col = a_col;
    gl_Position = u_mvp * vec4(a_pos, 1.0);
}
"#;

const LINE_FS: &str = r#"#version 330 core
in vec3 v_col;
out vec4 frag_color;
void main() {
    frag_color = vec4(v_col, 0.85);
}
"#;

const BIT_VS: &str = r#"#version 330 core
layout(location = 0) in vec3 a_pos;
layout(location = 1) in vec3 a_norm;
layout(location = 2) in vec3 a_col;
uniform mat4 u_mvp;
out vec3 v_norm;
out vec3 v_col;
void main() {
    v_norm = a_norm;
    v_col = a_col;
    gl_Position = u_mvp * vec4(a_pos, 1.0);
}
"#;

const BIT_FS: &str = r#"#version 330 core
in vec3 v_norm;
in vec3 v_col;
out vec4 frag_color;
void main() {
    vec3 n = normalize(v_norm);
    vec3 l1 = normalize(vec3(0.55, -0.45, 0.72));
    vec3 l2 = normalize(vec3(-0.6, 0.5, 0.5));
    float diff = max(dot(n, l1), 0.0) * 0.75 + max(dot(n, l2), 0.0) * 0.25;
    vec3 h = normalize(l1 + vec3(0.0, -0.4, 0.9));
    float spec = pow(max(dot(n, h), 0.0), 36.0) * 0.55;
    frag_color = vec4(v_col * (0.28 + diff) + vec3(spec), 1.0);
}
"#;

/// Build a 3D metallic cutter bit + collet cylinder mesh centered at `(tip.x, tip.y, tip.z)`.
/// Interleaved layout: [x, y, z, nx, ny, nz, r, g, b] (9 floats per vertex).
fn build_tool_bit_mesh(tip: SpindleTip) -> Vec<f32> {
    let mut out = Vec::with_capacity(24 * 36 * 9);
    let r_bit = tip.radius_mm.max(0.8);
    let r_collet = (r_bit * 1.85).clamp(4.5, 14.0);
    let segs = 24usize;

    let push_tri = |buf: &mut Vec<f32>, a: [f32; 3], b: [f32; 3], c: [f32; 3], col: [f32; 3]| {
        let e1 = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let e2 = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        let n = normalize3(cross3(e1, e2));
        for p in [a, b, c] {
            buf.extend_from_slice(&[p[0], p[1], p[2], n[0], n[1], n[2], col[0], col[1], col[2]]);
        }
    };

    let push_frustum = |buf: &mut Vec<f32>, z0: f32, r0: f32, z1: f32, r1: f32, col: [f32; 3]| {
        for i in 0..segs {
            let a0 = std::f32::consts::TAU * (i as f32 / segs as f32);
            let a1 = std::f32::consts::TAU * ((i + 1) as f32 / segs as f32);
            let (c0, s0) = (a0.cos(), a0.sin());
            let (c1, s1) = (a1.cos(), a1.sin());
            let p00 = [tip.x + r0 * c0, tip.y + r0 * s0, z0];
            let p10 = [tip.x + r0 * c1, tip.y + r0 * s1, z0];
            let p01 = [tip.x + r1 * c0, tip.y + r1 * s0, z1];
            let p11 = [tip.x + r1 * c1, tip.y + r1 * s1, z1];
            if r0 > 1e-4 {
                push_tri(buf, p00, p10, p11, col);
            }
            if r1 > 1e-4 {
                push_tri(buf, p00, p11, p01, col);
            }
        }
    };

    let push_cap = |buf: &mut Vec<f32>, z: f32, r: f32, top: bool, col: [f32; 3]| {
        let center = [tip.x, tip.y, z];
        for i in 0..segs {
            let a0 = std::f32::consts::TAU * (i as f32 / segs as f32);
            let a1 = std::f32::consts::TAU * ((i + 1) as f32 / segs as f32);
            let p0 = [tip.x + r * a0.cos(), tip.y + r * a0.sin(), z];
            let p1 = [tip.x + r * a1.cos(), tip.y + r * a1.sin(), z];
            if top {
                push_tri(buf, center, p0, p1, col);
            } else {
                push_tri(buf, center, p1, p0, col);
            }
        }
    };

    let carbide_gold = [0.92, 0.76, 0.34]; // Bright TiN-coated carbide bit
    let steel_shank = [0.76, 0.80, 0.86];  // Polished steel shank
    let collet_dark = [0.24, 0.27, 0.33];  // Dark spindle collet nut

    let z_tip = tip.z;
    let z_flute_top = match tip.kind_code {
        3 | 4 => {
            // V-bit tapered cone tip
            let cone_h = (r_bit / tip.half_angle_rad.tan().max(0.15)).clamp(1.5, 16.0);
            push_frustum(&mut out, z_tip, 0.05, z_tip + cone_h, r_bit, carbide_gold);
            z_tip + cone_h
        }
        2 => {
            // Ball-nose hemisphere tip (4 rings)
            let rings = 4usize;
            for k in 0..rings {
                let t0 = (k as f32 / rings as f32) * std::f32::consts::FRAC_PI_2;
                let t1 = ((k + 1) as f32 / rings as f32) * std::f32::consts::FRAC_PI_2;
                let za = z_tip + r_bit * (1.0 - t0.cos());
                let zb = z_tip + r_bit * (1.0 - t1.cos());
                let ra = (r_bit * t0.sin()).max(0.05);
                let rb = r_bit * t1.sin();
                push_frustum(&mut out, za, ra, zb, rb, carbide_gold);
            }
            z_tip + r_bit
        }
        _ => {
            // Flat end mill / drill cylinder
            push_cap(&mut out, z_tip, r_bit, false, carbide_gold);
            push_frustum(&mut out, z_tip, r_bit, z_tip + 14.0, r_bit, carbide_gold);
            z_tip + 14.0
        }
    };

    // Cylindrical tool shank + collet holder
    let z_shank_top = z_flute_top + 16.0;
    push_frustum(&mut out, z_flute_top, r_bit, z_shank_top, r_bit, steel_shank);
    push_cap(&mut out, z_shank_top, r_collet, false, collet_dark);
    push_frustum(&mut out, z_shank_top, r_collet, z_shank_top + 14.0, r_collet, collet_dark);
    push_cap(&mut out, z_shank_top + 14.0, r_collet, true, collet_dark);

    out
}

unsafe fn compile_program(gl: &glow::Context, vs_src: &str, fs_src: &str) -> Result<glow::Program, String> {
    let prog = gl.create_program()?;
    let vs = gl.create_shader(glow::VERTEX_SHADER)?;
    gl.shader_source(vs, vs_src);
    gl.compile_shader(vs);
    if !gl.get_shader_compile_status(vs) {
        return Err(gl.get_shader_info_log(vs));
    }
    let fs = gl.create_shader(glow::FRAGMENT_SHADER)?;
    gl.shader_source(fs, fs_src);
    gl.compile_shader(fs);
    if !gl.get_shader_compile_status(fs) {
        return Err(gl.get_shader_info_log(fs));
    }
    gl.attach_shader(prog, vs);
    gl.attach_shader(prog, fs);
    gl.link_program(prog);
    if !gl.get_program_link_status(prog) {
        return Err(gl.get_program_info_log(prog));
    }
    gl.detach_shader(prog, vs);
    gl.detach_shader(prog, fs);
    gl.delete_shader(vs);
    gl.delete_shader(fs);
    Ok(prog)
}

unsafe fn init_gl_resources(gl: &glow::Context, material: &str) -> Result<GlResources, String> {
    let zmap_prog = compile_program(gl, ZMAP_VS, ZMAP_FS)?;
    let mesh_prog = compile_program(gl, MESH_VS, MESH_FS)?;
    let line_prog = compile_program(gl, LINE_VS, LINE_FS)?;
    let bit_prog = compile_program(gl, BIT_VS, BIT_FS)?;

    // Fullscreen quad for Z-map raymarching
    let quad_verts: [f32; 12] = [
        -1.0, -1.0, 1.0, -1.0, 1.0, 1.0,
        -1.0, -1.0, 1.0, 1.0, -1.0, 1.0,
    ];
    let vao_quad = gl.create_vertex_array()?;
    let vbo_quad = gl.create_buffer()?;
    gl.bind_vertex_array(Some(vao_quad));
    gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo_quad));
    gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, as_u8_slice(&quad_verts), glow::STATIC_DRAW);
    gl.enable_vertex_attrib_array(0);
    gl.vertex_attrib_pointer_f32(0, 2, glow::FLOAT, false, 8, 0);

    // SDF mesh VAO/VBO
    let vao_mesh = gl.create_vertex_array()?;
    let vbo_mesh = gl.create_buffer()?;
    gl.bind_vertex_array(Some(vao_mesh));
    gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo_mesh));
    gl.enable_vertex_attrib_array(0);
    gl.vertex_attrib_pointer_f32(0, 3, glow::FLOAT, false, 28, 0);
    gl.enable_vertex_attrib_array(1);
    gl.vertex_attrib_pointer_f32(1, 3, glow::FLOAT, false, 28, 12);
    gl.enable_vertex_attrib_array(2);
    gl.vertex_attrib_pointer_f32(2, 1, glow::FLOAT, false, 28, 24);

    // Toolpath lines VAO/VBO
    let vao_lines = gl.create_vertex_array()?;
    let vbo_lines = gl.create_buffer()?;
    gl.bind_vertex_array(Some(vao_lines));
    gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo_lines));
    gl.enable_vertex_attrib_array(0);
    gl.vertex_attrib_pointer_f32(0, 3, glow::FLOAT, false, 24, 0);
    gl.enable_vertex_attrib_array(1);
    gl.vertex_attrib_pointer_f32(1, 3, glow::FLOAT, false, 24, 12);

    // Moving 3D tool bit cylinder VAO/VBO ([x, y, z, nx, ny, nz, r, g, b], stride = 36)
    let vao_bit = gl.create_vertex_array()?;
    let vbo_bit = gl.create_buffer()?;
    gl.bind_vertex_array(Some(vao_bit));
    gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo_bit));
    gl.enable_vertex_attrib_array(0);
    gl.vertex_attrib_pointer_f32(0, 3, glow::FLOAT, false, 36, 0);
    gl.enable_vertex_attrib_array(1);
    gl.vertex_attrib_pointer_f32(1, 3, glow::FLOAT, false, 36, 12);
    gl.enable_vertex_attrib_array(2);
    gl.vertex_attrib_pointer_f32(2, 3, glow::FLOAT, false, 36, 24);

    gl.bind_vertex_array(None);

    // Z-map texture
    let tex_zmap = gl.create_texture()?;
    gl.bind_texture(glow::TEXTURE_2D, Some(tex_zmap));
    gl.tex_parameter_i32(glow::TEXTURE_2D, glow::TEXTURE_MIN_FILTER, glow::LINEAR as i32);
    gl.tex_parameter_i32(glow::TEXTURE_2D, glow::TEXTURE_MAG_FILTER, glow::LINEAR as i32);
    gl.tex_parameter_i32(glow::TEXTURE_2D, glow::TEXTURE_WRAP_S, glow::CLAMP_TO_EDGE as i32);
    gl.tex_parameter_i32(glow::TEXTURE_2D, glow::TEXTURE_WRAP_T, glow::CLAMP_TO_EDGE as i32);
    let init_z = [0.0f32, 0.0, 0.0, 1.0];
    gl.tex_image_2d(glow::TEXTURE_2D, 0, glow::RGBA32F as i32, 1, 1, 0, glow::RGBA, glow::FLOAT, Some(as_u8_slice(&init_z)));

    // Material texture
    let tex_mat = gl.create_texture()?;
    gl.bind_texture(glow::TEXTURE_2D, Some(tex_mat));
    gl.tex_parameter_i32(glow::TEXTURE_2D, glow::TEXTURE_MIN_FILTER, glow::LINEAR as i32);
    gl.tex_parameter_i32(glow::TEXTURE_2D, glow::TEXTURE_MAG_FILTER, glow::LINEAR as i32);
    gl.tex_parameter_i32(glow::TEXTURE_2D, glow::TEXTURE_WRAP_S, glow::REPEAT as i32);
    gl.tex_parameter_i32(glow::TEXTURE_2D, glow::TEXTURE_WRAP_T, glow::REPEAT as i32);
    let mat_bytes = generate_material_texture(material, 128);
    gl.tex_image_2d(glow::TEXTURE_2D, 0, glow::RGBA8 as i32, 128, 128, 0, glow::RGBA, glow::UNSIGNED_BYTE, Some(&mat_bytes));

    Ok(GlResources {
        zmap_prog,
        mesh_prog,
        line_prog,
        bit_prog,
        vao_quad,
        _vbo_quad: vbo_quad,
        vao_mesh,
        vbo_mesh,
        mesh_vert_count: 0,
        vao_lines,
        vbo_lines,
        line_vert_count: 0,
        vao_bit,
        vbo_bit,
        tex_zmap,
        tex_mat,
        zmap_nx: 1,
        zmap_ny: 1,
        uploaded_gen: 0,
    })
}

fn as_u8_slice<T>(slice: &[T]) -> &[u8] {
    unsafe { std::slice::from_raw_parts(slice.as_ptr() as *const u8, std::mem::size_of_val(slice)) }
}

fn normalize3(v: [f32; 3]) -> [f32; 3] {
    let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt().max(1e-7);
    [v[0] / l, v[1] / l, v[2] / l]
}

fn cross3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn dot3(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn build_mvp(eye: [f32; 3], target: [f32; 3], aspect: f32, fov_deg: f32) -> ([f32; 16], [f32; 3], [f32; 3], [f32; 3]) {
    let fwd = normalize3([target[0] - eye[0], target[1] - eye[1], target[2] - eye[2]]);
    let right = normalize3(cross3(fwd, [0.0, 0.0, 1.0]));
    let up = normalize3(cross3(right, fwd));

    let view = [
        right[0], up[0], -fwd[0], 0.0,
        right[1], up[1], -fwd[1], 0.0,
        right[2], up[2], -fwd[2], 0.0,
        -dot3(right, eye), -dot3(up, eye), dot3(fwd, eye), 1.0,
    ];

    let f = 1.0 / (0.5 * fov_deg.to_radians()).tan();
    let near = 1.0f32;
    let far = 5000.0f32;
    let proj = [
        f / aspect.max(0.01), 0.0, 0.0, 0.0,
        0.0, f, 0.0, 0.0,
        0.0, 0.0, (far + near) / (near - far), -1.0,
        0.0, 0.0, (2.0 * far * near) / (near - far), 0.0,
    ];

    let mut mvp = [0.0f32; 16];
    for c in 0..4 {
        for r in 0..4 {
            mvp[c * 4 + r] = proj[r] * view[c * 4]
                + proj[4 + r] * view[c * 4 + 1]
                + proj[8 + r] * view[c * 4 + 2]
                + proj[12 + r] * view[c * 4 + 3];
        }
    }
    (mvp, fwd, right, up)
}

unsafe fn render_gl(
    gl: &glow::Context,
    res: &mut GlResources,
    p: &RenderPayload,
    info: &egui::PaintCallbackInfo,
) {
    if res.uploaded_gen != p.data_gen {
        if let Some((nx, ny, ref zdata)) = p.gpu_data.zmap {
            gl.bind_texture(glow::TEXTURE_2D, Some(res.tex_zmap));
            gl.tex_image_2d(
                glow::TEXTURE_2D,
                0,
                glow::RGBA32F as i32,
                nx as i32,
                ny as i32,
                0,
                glow::RGBA,
                glow::FLOAT,
                Some(as_u8_slice(zdata)),
            );
            res.zmap_nx = nx as i32;
            res.zmap_ny = ny as i32;
        }
        if let Some(ref mesh) = p.gpu_data.sdf {
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(res.vbo_mesh));
            gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, as_u8_slice(mesh), glow::DYNAMIC_DRAW);
            res.mesh_vert_count = (mesh.len() / 7) as i32;
        }
        gl.bind_buffer(glow::ARRAY_BUFFER, Some(res.vbo_lines));
        gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, as_u8_slice(&p.gpu_data.lines), glow::DYNAMIC_DRAW);
        res.line_vert_count = (p.gpu_data.lines.len() / 6) as i32;
        res.uploaded_gen = p.data_gen;
    }
    if let Some((sz, ref mdata)) = p.mat_tex_data {
        gl.bind_texture(glow::TEXTURE_2D, Some(res.tex_mat));
        gl.tex_image_2d(
            glow::TEXTURE_2D,
            0,
            glow::RGBA8 as i32,
            sz as i32,
            sz as i32,
            0,
            glow::RGBA,
            glow::UNSIGNED_BYTE,
            Some(mdata),
        );
    }

    let yaw = p.yaw_deg.to_radians();
    let pitch = p.pitch_deg.to_radians();
    let target = [
        0.5 * p.stock_w + p.pan[0],
        0.5 * p.stock_h + p.pan[1],
        -0.3 * p.stock_t,
    ];
    let eye = [
        target[0] + p.distance * pitch.cos() * yaw.sin(),
        target[1] - p.distance * pitch.cos() * yaw.cos(),
        target[2] + p.distance * pitch.sin(),
    ];
    let vp = info.viewport_in_pixels();
    let clip = info.clip_rect_in_pixels();
    let aspect = (vp.width_px as f32 / (vp.height_px.max(1) as f32)).max(0.1);
    let fov_deg = 42.0f32;
    let (mvp, fwd, right, up) = build_mvp(eye, target, aspect, fov_deg);

    // Intersect clip_rect and viewport strictly so gl.clear can NEVER touch pixels outside the 3D pane
    let sc_left = clip.left_px.max(vp.left_px);
    let sc_bottom = clip.from_bottom_px.max(vp.from_bottom_px);
    let sc_right = (clip.left_px + clip.width_px).min(vp.left_px + vp.width_px);
    let sc_top = (clip.from_bottom_px + clip.height_px).min(vp.from_bottom_px + vp.height_px);
    let sc_w = (sc_right - sc_left).max(0);
    let sc_h = (sc_top - sc_bottom).max(0);
    if sc_w == 0 || sc_h == 0 {
        return;
    }

    gl.enable(glow::SCISSOR_TEST);
    gl.scissor(sc_left, sc_bottom, sc_w, sc_h);
    gl.viewport(vp.left_px, vp.from_bottom_px, vp.width_px, vp.height_px);
    gl.clear_color(p.bg_rgb[0], p.bg_rgb[1], p.bg_rgb[2], 1.0);
    gl.clear(glow::COLOR_BUFFER_BIT | glow::DEPTH_BUFFER_BIT);

    if p.sim_mode == SimMode::ZMap3Axis {
        gl.disable(glow::DEPTH_TEST);
        gl.use_program(Some(res.zmap_prog));
        gl.active_texture(glow::TEXTURE0);
        gl.bind_texture(glow::TEXTURE_2D, Some(res.tex_zmap));
        gl.active_texture(glow::TEXTURE1);
        gl.bind_texture(glow::TEXTURE_2D, Some(res.tex_mat));

        if let Some(loc) = gl.get_uniform_location(res.zmap_prog, "u_zmap") {
            gl.uniform_1_i32(Some(&loc), 0);
        }
        if let Some(loc) = gl.get_uniform_location(res.zmap_prog, "u_mat") {
            gl.uniform_1_i32(Some(&loc), 1);
        }
        if let Some(loc) = gl.get_uniform_location(res.zmap_prog, "u_stock") {
            gl.uniform_3_f32(Some(&loc), p.stock_w, p.stock_h, p.stock_t);
        }
        if let Some(loc) = gl.get_uniform_location(res.zmap_prog, "u_cam_pos") {
            gl.uniform_3_f32(Some(&loc), eye[0], eye[1], eye[2]);
        }
        if let Some(loc) = gl.get_uniform_location(res.zmap_prog, "u_cam_fwd") {
            gl.uniform_3_f32(Some(&loc), fwd[0], fwd[1], fwd[2]);
        }
        if let Some(loc) = gl.get_uniform_location(res.zmap_prog, "u_cam_right") {
            gl.uniform_3_f32(Some(&loc), right[0], right[1], right[2]);
        }
        if let Some(loc) = gl.get_uniform_location(res.zmap_prog, "u_cam_up") {
            gl.uniform_3_f32(Some(&loc), up[0], up[1], up[2]);
        }
        if let Some(loc) = gl.get_uniform_location(res.zmap_prog, "u_tan_half_fov") {
            gl.uniform_1_f32(Some(&loc), (0.5 * fov_deg.to_radians()).tan());
        }
        if let Some(loc) = gl.get_uniform_location(res.zmap_prog, "u_aspect") {
            gl.uniform_1_f32(Some(&loc), aspect);
        }
        if let Some(loc) = gl.get_uniform_location(res.zmap_prog, "u_bg") {
            gl.uniform_3_f32(Some(&loc), p.bg_rgb[0], p.bg_rgb[1], p.bg_rgb[2]);
        }

        gl.bind_vertex_array(Some(res.vao_quad));
        gl.draw_arrays(glow::TRIANGLES, 0, 6);
    } else if res.mesh_vert_count > 0 {
        gl.enable(glow::DEPTH_TEST);
        gl.use_program(Some(res.mesh_prog));
        gl.active_texture(glow::TEXTURE0);
        gl.bind_texture(glow::TEXTURE_2D, Some(res.tex_mat));
        if let Some(loc) = gl.get_uniform_location(res.mesh_prog, "u_mat") {
            gl.uniform_1_i32(Some(&loc), 0);
        }
        if let Some(loc) = gl.get_uniform_location(res.mesh_prog, "u_mvp") {
            gl.uniform_matrix_4_f32_slice(Some(&loc), false, &mvp);
        }
        gl.bind_vertex_array(Some(res.vao_mesh));
        gl.draw_arrays(glow::TRIANGLES, 0, res.mesh_vert_count);
    }

    if p.show_toolpaths && res.line_vert_count > 0 {
        gl.disable(glow::DEPTH_TEST);
        gl.use_program(Some(res.line_prog));
        if let Some(loc) = gl.get_uniform_location(res.line_prog, "u_mvp") {
            gl.uniform_matrix_4_f32_slice(Some(&loc), false, &mvp);
        }
        gl.bind_vertex_array(Some(res.vao_lines));
        gl.draw_arrays(glow::LINES, 0, res.line_vert_count);
    }

    // Render 3D cutting bit cylinder + collet at the active simulation tip
    if let Some(tip) = p.active_tip {
        let bit_verts = build_tool_bit_mesh(tip);
        let vcount = (bit_verts.len() / 9) as i32;
        if vcount > 0 {
            gl.clear(glow::DEPTH_BUFFER_BIT);
            gl.enable(glow::DEPTH_TEST);
            gl.use_program(Some(res.bit_prog));
            if let Some(loc) = gl.get_uniform_location(res.bit_prog, "u_mvp") {
                gl.uniform_matrix_4_f32_slice(Some(&loc), false, &mvp);
            }
            gl.bind_vertex_array(Some(res.vao_bit));
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(res.vbo_bit));
            gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, as_u8_slice(&bit_verts), glow::DYNAMIC_DRAW);
            gl.draw_arrays(glow::TRIANGLES, 0, vcount);
        }
    }

    gl.active_texture(glow::TEXTURE0);
    gl.disable(glow::DEPTH_TEST);
    gl.bind_vertex_array(None);
    gl.use_program(None);
}
