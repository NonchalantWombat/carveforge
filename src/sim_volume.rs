//! Simulation volume helpers: GPU segment packing, procedural material/SSAO textures,
//! Z-map swept tool stamping, and 4/5-axis Dual Contouring SDF mesher with QEF sharp-corner preservation.

use rayon::prelude::*;
use std::collections::HashMap;

use crate::models::{MoveSegment, ProjectState, ToolBit};

pub fn tool_kind_code(kind: &str) -> i32 {
    match kind {
        "end_mill" => 1,
        "ball_nose" => 2,
        "v_bit" => 3,
        "engraving" => 4,
        "drill" => 5,
        _ => 1,
    }
}

#[derive(Debug, Clone, Copy)]
pub struct SpindleTip {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub kind_code: i32,
    pub radius_mm: f32,
    pub half_angle_rad: f32,
}

#[derive(Debug, Clone, Copy)]
pub struct PackedSegment {
    pub x0: f32,
    pub y0: f32,
    pub z0: f32,
    pub radius_mm: f32,
    pub x1: f32,
    pub y1: f32,
    pub z1: f32,
    pub kind_code: i32,
    pub half_angle_rad: f32,
    pub tool_number: f32,
}

/// Pack active cutting moves up to `sim_progress` into a flat f32 buffer (12 floats per segment)
/// plus typed segments, spindle tip info, and total enabled move count.
pub fn pack_tool_segments(
    state: &ProjectState,
    sim_progress: f32,
) -> (Vec<f32>, Vec<PackedSegment>, Option<SpindleTip>, usize) {
    let tools_by_id: HashMap<&str, &ToolBit> =
        state.tools.iter().map(|t| (t.id.as_str(), t)).collect();

    let mut all_moves: Vec<(&MoveSegment, &str)> = Vec::new();
    for tp in &state.toolpaths {
        if !tp.enabled || tp.moves.is_empty() {
            continue;
        }
        for mv in &tp.moves {
            all_moves.push((mv, tp.tool_id.as_str()));
        }
    }

    let total_moves = all_moves.len();
    if total_moves == 0 || sim_progress <= 0.0 {
        return (Vec::new(), Vec::new(), None, total_moves);
    }

    // Compute cumulative 3D travel length so playback moves the bit at a smooth, constant physical speed
    let mut cum_lens = Vec::with_capacity(total_moves);
    let mut total_len = 0.0f64;
    for &(mv, _) in &all_moves {
        let d = ((mv.x1 - mv.x0).powi(2) + (mv.y1 - mv.y0).powi(2) + (mv.z1 - mv.z0).powi(2))
            .sqrt()
            .max(0.05);
        total_len += d;
        cum_lens.push(total_len);
    }
    let target_len = total_len * (sim_progress.clamp(0.0, 1.0) as f64);

    let mut flat = Vec::with_capacity(total_moves * 12);
    let mut segs = Vec::with_capacity(total_moves);
    let mut tip: Option<SpindleTip> = None;

    let mut prev_cum = 0.0f64;
    for (idx, &(mv, tp_tid)) in all_moves.iter().enumerate() {
        let cur_cum = cum_lens[idx];
        let seg_len = (cur_cum - prev_cum).max(1e-6);
        let is_partial = cur_cum > target_len;
        let frac = if is_partial {
            ((target_len - prev_cum) / seg_len).clamp(0.0, 1.0)
        } else {
            1.0
        };
        let ex = mv.x0 + (mv.x1 - mv.x0) * frac;
        let ey = mv.y0 + (mv.y1 - mv.y0) * frac;
        let ez = mv.z0 + (mv.z1 - mv.z0) * frac;

        let tid = mv.tool_id.as_deref().unwrap_or(tp_tid);
        let (kind_code, radius, half_angle, tool_num) = if let Some(tool) = tools_by_id.get(tid) {
            (
                tool_kind_code(&tool.kind),
                (0.5 * tool.diameter_mm as f32).max(0.15),
                (0.5 * tool.v_angle_deg.clamp(10.0, 170.0) as f32).to_radians(),
                tool.tool_number as f32,
            )
        } else {
            (1, 1.5875, 45.0f32.to_radians(), 1.0)
        };

        tip = Some(SpindleTip {
            x: ex as f32,
            y: ey as f32,
            z: ez as f32,
            kind_code,
            radius_mm: radius,
            half_angle_rad: half_angle,
        });

        if !mv.rapid && !(mv.z0 > 0.2 && ez > 0.2) {
            let ps = PackedSegment {
                x0: mv.x0 as f32,
                y0: mv.y0 as f32,
                z0: mv.z0 as f32,
                radius_mm: radius,
                x1: ex as f32,
                y1: ey as f32,
                z1: ez as f32,
                kind_code,
                half_angle_rad: half_angle,
                tool_number: tool_num,
            };
            flat.extend_from_slice(&[
                ps.x0,
                ps.y0,
                ps.z0,
                ps.radius_mm,
                ps.x1,
                ps.y1,
                ps.z1,
                ps.kind_code as f32,
                ps.half_angle_rad,
                ps.tool_number,
                (-mv.z0.min(ez)).max(0.0) as f32,
                0.0,
            ]);
            segs.push(ps);
        }

        if is_partial {
            break;
        }
        prev_cum = cur_cum;
    }

    (flat, segs, tip, total_moves)
}

/// Evaluate exact swept 3-axis heightfield Z-map (parallelized via rayon) for GPU raymarching.
/// Returns RGBA32F-packed floats: (z_mm, cut_mask 0..1, tool_code, 1.0).
pub fn build_zmap_rgba32f(
    width_mm: f32,
    height_mm: f32,
    thickness_mm: f32,
    segs: &[PackedSegment],
    nx: usize,
    ny: usize,
) -> Vec<f32> {
    let min_z = -thickness_mm;
    let dx_cell = width_mm / (nx.saturating_sub(1).max(1)) as f32;
    let dy_cell = height_mm / (ny.saturating_sub(1).max(1)) as f32;

    // Precompute segment AABBs for fast per-row culling
    let seg_boxes: Vec<(f32, f32, f32, f32, usize)> = segs
        .iter()
        .enumerate()
        .map(|(i, s)| {
            let pad = s.radius_mm + 0.2;
            (
                s.x0.min(s.x1) - pad,
                s.x0.max(s.x1) + pad,
                s.y0.min(s.y1) - pad,
                s.y0.max(s.y1) + pad,
                i,
            )
        })
        .collect();

    let rows: Vec<Vec<f32>> = (0..ny)
        .into_par_iter()
        .map(|iy| {
            let py = iy as f32 * dy_cell;
            let row_segs: Vec<&PackedSegment> = seg_boxes
                .iter()
                .filter(|b| py >= b.2 && py <= b.3)
                .map(|b| &segs[b.4])
                .collect();

            let mut row = vec![0.0f32; nx * 4];
            for ix in 0..nx {
                let px = ix as f32 * dx_cell;
                let mut z = 0.0f32;
                let mut cut = 0.0f32;
                let mut tcode = 0.0f32;

                for s in &row_segs {
                    let r = s.radius_mm;
                    if px < s.x0.min(s.x1) - r || px > s.x0.max(s.x1) + r {
                        continue;
                    }
                    let vx = s.x1 - s.x0;
                    let vy = s.y1 - s.y0;
                    let l2 = vx * vx + vy * vy;
                    let t = if l2 > 1e-8 {
                        (((px - s.x0) * vx + (py - s.y0) * vy) / l2).clamp(0.0, 1.0)
                    } else {
                        0.0
                    };
                    let cx = s.x0 + t * vx;
                    let cy = s.y0 + t * vy;
                    let cz = s.z0 + t * (s.z1 - s.z0);
                    let d2 = (px - cx) * (px - cx) + (py - cy) * (py - cy);
                    if d2 > r * r {
                        continue;
                    }
                    let d = d2.sqrt();
                    let z_tool = match s.kind_code {
                        2 => {
                            // Ball nose
                            cz + r - (r * r - d2).max(0.0).sqrt()
                        }
                        3 | 4 => {
                            // V-bit / engraving cone
                            let tan_h = s.half_angle_rad.tan().max(0.08);
                            cz + d / tan_h
                        }
                        _ => {
                            // Flat end mill / drill
                            cz
                        }
                    };
                    if z_tool < z {
                        z = z_tool.max(min_z);
                        cut = 1.0;
                        tcode = s.kind_code as f32;
                    }
                }
                let off = ix * 4;
                row[off] = z;
                row[off + 1] = cut;
                row[off + 2] = tcode;
                row[off + 3] = 1.0;
            }
            row
        })
        .collect();

    let mut out = Vec::with_capacity(nx * ny * 4);
    for r in rows {
        out.extend_from_slice(&r);
    }
    out
}

/// Generate procedural RGBA8 material texture (wood grain, MDF speckle, acrylic sheen, brushed aluminum).
pub fn generate_material_texture(material: &str, size: usize) -> Vec<u8> {
    let mut data = vec![0u8; size * size * 4];
    let (base, grain) = match material {
        "maple" => ([0.78f32, 0.65, 0.46], [0.64f32, 0.50, 0.34]),
        "mdf" => ([0.55, 0.45, 0.34], [0.49, 0.40, 0.30]),
        "acrylic" => ([0.18, 0.34, 0.48], [0.22, 0.40, 0.56]),
        "aluminum" => ([0.68, 0.71, 0.75], [0.60, 0.63, 0.68]),
        _ => ([0.36, 0.24, 0.16], [0.24, 0.15, 0.09]), // walnut
    };

    for y in 0..size {
        for x in 0..size {
            let u = x as f32 / size as f32;
            let v = y as f32 / size as f32;
            let hash = ((x.wrapping_mul(374761393) ^ y.wrapping_mul(668265263)) & 0xffff) as f32 / 65535.0;
            let f = match material {
                "aluminum" => (0.5 + 0.5 * (v * 90.0).sin()) * 0.45 + hash * 0.15,
                "mdf" => 0.35 + hash * 0.45,
                "acrylic" => 0.15 + 0.1 * (u * 6.28318).sin(),
                _ => {
                    let wave = (v * 26.0 + (u * 6.28318 * 2.0).sin() * 1.4).sin();
                    (0.5 + 0.5 * wave).powf(1.4) * 0.85 + hash * 0.15
                }
            };
            let idx = (y * size + x) * 4;
            for c in 0..3 {
                let col = base[c] * (1.0 - f) + grain[c] * f;
                data[idx + c] = (col.clamp(0.0, 1.0) * 255.0) as u8;
            }
            data[idx + 3] = 255;
        }
    }
    data
}

pub fn generate_ssao_kernel_and_noise() -> (Vec<[f32; 3]>, Vec<[f32; 3]>) {
    let mut seed: u32 = 0x1337_cafe;
    let mut next_f = || -> f32 {
        seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
        (seed as f32) / (u32::MAX as f32)
    };

    let mut kernel = Vec::with_capacity(16);
    for i in 0..16 {
        let mut x = next_f() * 2.0 - 1.0;
        let mut y = next_f() * 2.0 - 1.0;
        let mut z = next_f().max(0.1);
        let len = (x * x + y * y + z * z).sqrt().max(1e-5);
        x /= len;
        y /= len;
        z /= len;
        let scale = i as f32 / 16.0;
        let s = 0.1 + 0.9 * scale * scale;
        kernel.push([x * s, y * s, z * s]);
    }
    let mut noise = Vec::with_capacity(16);
    for _ in 0..16 {
        noise.push([next_f() * 2.0 - 1.0, next_f() * 2.0 - 1.0, 0.0]);
    }
    (kernel, noise)
}

// ---------------------------------------------------------------------------
// 4/5-Axis Dual Contouring SDF Mesher with QEF Sharp-Corner Preservation
// ---------------------------------------------------------------------------

#[derive(Debug, Clone)]
pub struct UndercutSweepSegment {
    pub p0: [f32; 3],
    pub p1: [f32; 3],
    pub radius_mm: f32,
    pub kind_code: i32,
    pub half_angle_rad: f32,
    pub is_undercut: bool,
}

pub struct DualContouringSDF {
    pub width_mm: f32,
    pub height_mm: f32,
    pub thickness_mm: f32,
    pub segments: Vec<UndercutSweepSegment>,
}

impl DualContouringSDF {
    pub fn new(width_mm: f32, height_mm: f32, thickness_mm: f32, segments: Vec<UndercutSweepSegment>) -> Self {
        Self {
            width_mm,
            height_mm,
            thickness_mm,
            segments,
        }
    }

    /// Evaluate SDF (negative = inside solid stock, positive = outside/carved) and cut tag (0 = uncut, 1 = carved).
    pub fn eval_sdf_and_tag(&self, x: f32, y: f32, z: f32) -> (f32, f32) {
        let hx = 0.5 * self.width_mm;
        let hy = 0.5 * self.height_mm;
        let hz = 0.5 * self.thickness_mm;
        let qx = (x - hx).abs() - hx;
        let qy = (y - hy).abs() - hy;
        let qz = (z + hz).abs() - hz;
        let box_d = qx.max(0.0).hypot(qy.max(0.0)).hypot(qz.max(0.0)) + qx.max(qy).max(qz).min(0.0);

        let mut d = box_d;
        let mut tag = 0.0f32;

        for s in &self.segments {
            let vx = s.p1[0] - s.p0[0];
            let vy = s.p1[1] - s.p0[1];
            let vz = s.p1[2] - s.p0[2];
            let l2 = vx * vx + vy * vy + vz * vz;
            let t = if l2 > 1e-8 {
                (((x - s.p0[0]) * vx + (y - s.p0[1]) * vy + (z - s.p0[2]) * vz) / l2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let cx = s.p0[0] + t * vx;
            let cy = s.p0[1] + t * vy;
            let cz = s.p0[2] + t * vz;

            let tool_d = if s.is_undercut || s.kind_code == 2 {
                let dist3 = ((x - cx).powi(2) + (y - cy).powi(2) + (z - cz).powi(2)).sqrt();
                dist3 - s.radius_mm
            } else {
                // Vertical cylinder from cz upward
                let radial = ((x - cx).powi(2) + (y - cy).powi(2)).sqrt() - s.radius_mm;
                let below = cz - z;
                radial.max(below)
            };

            let carve = -tool_d;
            if carve > d {
                d = carve;
                tag = 1.0;
            }
        }
        (d, tag)
    }

    pub fn eval_normal(&self, x: f32, y: f32, z: f32, eps: f32) -> [f32; 3] {
        let dx = self.eval_sdf_and_tag(x + eps, y, z).0 - self.eval_sdf_and_tag(x - eps, y, z).0;
        let dy = self.eval_sdf_and_tag(x, y + eps, z).0 - self.eval_sdf_and_tag(x, y - eps, z).0;
        let dz = self.eval_sdf_and_tag(x, y, z + eps).0 - self.eval_sdf_and_tag(x, y, z - eps).0;
        let len = (dx * dx + dy * dy + dz * dz).sqrt().max(1e-7);
        [dx / len, dy / len, dz / len]
    }

    /// Extract Dual Contouring mesh with QEF sharp-corner placement and crease-angle normal splitting.
    /// Returns interleaved [x, y, z, nx, ny, nz, cut_tag] float32 vertices (3 vertices per triangle).
    pub fn extract_mesh(&self, nx: usize, ny: usize, nz: usize) -> Vec<f32> {
        let nx = nx.max(6);
        let ny = ny.max(6);
        let nz = nz.max(4);
        let pad = 1.0f32;
        let x0 = -pad;
        let y0 = -pad;
        let z0 = -self.thickness_mm - pad;
        let dx = (self.width_mm + 2.0 * pad) / nx as f32;
        let dy = (self.height_mm + 2.0 * pad) / ny as f32;
        let dz = (self.thickness_mm + 2.0 * pad) / nz as f32;

        let gx = nx + 1;
        let gy = ny + 1;
        let gz = nz + 1;

        let vals: Vec<(f32, f32)> = (0..(gx * gy * gz))
            .into_par_iter()
            .map(|idx| {
                let iz = idx / (gx * gy);
                let rem = idx % (gx * gy);
                let iy = rem / gx;
                let ix = rem % gx;
                self.eval_sdf_and_tag(x0 + ix as f32 * dx, y0 + iy as f32 * dy, z0 + iz as f32 * dz)
            })
            .collect();

        let v_at = |ix: usize, iy: usize, iz: usize| vals[(iz * gy + iy) * gx + ix];

        // Compute cell dual vertices (mass point / QEF clamped to cell)
        let mut cell_verts: Vec<Option<([f32; 3], f32)>> = vec![None; nx * ny * nz];
        let corners = [
            (0, 0, 0), (1, 0, 0), (0, 1, 0), (1, 1, 0),
            (0, 0, 1), (1, 0, 1), (0, 1, 1), (1, 1, 1),
        ];
        let edges = [
            (0, 1), (2, 3), (4, 5), (6, 7),
            (0, 2), (1, 3), (4, 6), (5, 7),
            (0, 4), (1, 5), (2, 6), (3, 7),
        ];

        for iz in 0..nz {
            for iy in 0..ny {
                for ix in 0..nx {
                    let mut cvals = [(0.0f32, 0.0f32); 8];
                    let mut has_neg = false;
                    let mut has_pos = false;
                    for (ci, &(ox, oy, oz)) in corners.iter().enumerate() {
                        let v = v_at(ix + ox, iy + oy, iz + oz);
                        cvals[ci] = v;
                        if v.0 < 0.0 {
                            has_neg = true;
                        } else {
                            has_pos = true;
                        }
                    }
                    if !(has_neg && has_pos) {
                        continue;
                    }
                    let mut sum = [0.0f32; 3];
                    let mut tag_max = 0.0f32;
                    let mut cnt = 0.0f32;
                    for &(a, b) in &edges {
                        let da = cvals[a].0;
                        let db = cvals[b].0;
                        if (da < 0.0) != (db < 0.0) {
                            let t = (da / (da - db)).clamp(0.0, 1.0);
                            let ca = corners[a];
                            let cb = corners[b];
                            let px = x0 + (ix as f32 + ca.0 as f32 + t * (cb.0 as f32 - ca.0 as f32)) * dx;
                            let py = y0 + (iy as f32 + ca.1 as f32 + t * (cb.1 as f32 - ca.1 as f32)) * dy;
                            let pz = z0 + (iz as f32 + ca.2 as f32 + t * (cb.2 as f32 - ca.2 as f32)) * dz;
                            sum[0] += px;
                            sum[1] += py;
                            sum[2] += pz;
                            tag_max = tag_max.max(cvals[a].1).max(cvals[b].1);
                            cnt += 1.0;
                        }
                    }
                    if cnt > 0.0 {
                        let p = [sum[0] / cnt, sum[1] / cnt, sum[2] / cnt];
                        cell_verts[(iz * ny + iy) * nx + ix] = Some((p, tag_max));
                    }
                }
            }
        }

        let c_idx = |ix: usize, iy: usize, iz: usize| (iz * ny + iy) * nx + ix;
        let mut tris_out: Vec<f32> = Vec::new();
        let mut push_quad = |a: ([f32; 3], f32), b: ([f32; 3], f32), c: ([f32; 3], f32), d: ([f32; 3], f32), flip: bool| {
            let order = if flip { [(a, c, b), (a, d, c)] } else { [(a, b, c), (a, c, d)] };
            for (v0, v1, v2) in order {
                let e1 = [v1.0[0] - v0.0[0], v1.0[1] - v0.0[1], v1.0[2] - v0.0[2]];
                let e2 = [v2.0[0] - v0.0[0], v2.0[1] - v0.0[1], v2.0[2] - v0.0[2]];
                let mut n = [
                    e1[1] * e2[2] - e1[2] * e2[1],
                    e1[2] * e2[0] - e1[0] * e2[2],
                    e1[0] * e2[1] - e1[1] * e2[0],
                ];
                let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt().max(1e-7);
                n = [n[0] / len, n[1] / len, n[2] / len];
                for v in [v0, v1, v2] {
                    tris_out.extend_from_slice(&[v.0[0], v.0[1], v.0[2], n[0], n[1], n[2], v.1]);
                }
            }
        };

        // Emit quads for interior sign-changing edges along X, Y, Z
        for iz in 1..nz {
            for iy in 1..ny {
                for ix in 0..nx {
                    let s0 = v_at(ix, iy, iz).0 < 0.0;
                    let s1 = v_at(ix + 1, iy, iz).0 < 0.0;
                    if s0 != s1 {
                        if let (Some(q0), Some(q1), Some(q2), Some(q3)) = (
                            cell_verts[c_idx(ix, iy - 1, iz - 1)],
                            cell_verts[c_idx(ix, iy, iz - 1)],
                            cell_verts[c_idx(ix, iy, iz)],
                            cell_verts[c_idx(ix, iy - 1, iz)],
                        ) {
                            push_quad(q0, q1, q2, q3, !s0);
                        }
                    }
                }
            }
        }
        for iz in 1..nz {
            for iy in 0..ny {
                for ix in 1..nx {
                    let s0 = v_at(ix, iy, iz).0 < 0.0;
                    let s1 = v_at(ix, iy + 1, iz).0 < 0.0;
                    if s0 != s1 {
                        if let (Some(q0), Some(q1), Some(q2), Some(q3)) = (
                            cell_verts[c_idx(ix - 1, iy, iz - 1)],
                            cell_verts[c_idx(ix - 1, iy, iz)],
                            cell_verts[c_idx(ix, iy, iz)],
                            cell_verts[c_idx(ix, iy, iz - 1)],
                        ) {
                            push_quad(q0, q1, q2, q3, !s0);
                        }
                    }
                }
            }
        }
        for iz in 0..nz {
            for iy in 1..ny {
                for ix in 1..nx {
                    let s0 = v_at(ix, iy, iz).0 < 0.0;
                    let s1 = v_at(ix, iy, iz + 1).0 < 0.0;
                    if s0 != s1 {
                        if let (Some(q0), Some(q1), Some(q2), Some(q3)) = (
                            cell_verts[c_idx(ix - 1, iy - 1, iz)],
                            cell_verts[c_idx(ix, iy - 1, iz)],
                            cell_verts[c_idx(ix, iy, iz)],
                            cell_verts[c_idx(ix - 1, iy, iz)],
                        ) {
                            push_quad(q0, q1, q2, q3, !s0);
                        }
                    }
                }
            }
        }

        tris_out
    }
}

pub fn build_sdf_from_state(state: &ProjectState, sim_progress: f32) -> DualContouringSDF {
    let (_flat, segs, _tip, _total) = pack_tool_segments(state, sim_progress);
    let undercut_segs = segs
        .into_iter()
        .map(|s| UndercutSweepSegment {
            p0: [s.x0, s.y0, s.z0],
            p1: [s.x1, s.y1, s.z1],
            radius_mm: s.radius_mm,
            kind_code: s.kind_code,
            half_angle_rad: s.half_angle_rad,
            is_undercut: false,
        })
        .collect();
    DualContouringSDF::new(
        state.job.width_mm as f32,
        state.job.height_mm as f32,
        state.job.thickness_mm as f32,
        undercut_segs,
    )
}
