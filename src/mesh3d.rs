//! Exact 3D triangle mesh drop-cutter, horizontal slicing, and OpenGL mesh buffers.

use rayon::prelude::*;
use std::collections::HashMap;

use crate::models::{Model3D, ToolBit};

pub type Vec3 = [f64; 3];
pub type Triangle = [Vec3; 3];

pub fn triangles_to_indexed_mesh(tris: &[Triangle]) -> (Vec<Vec3>, Vec<[usize; 3]>) {
    let mut vert_map: HashMap<(i64, i64, i64), usize> = HashMap::with_capacity(tris.len());
    let mut verts: Vec<Vec3> = Vec::with_capacity(tris.len());
    let mut faces: Vec<[usize; 3]> = Vec::with_capacity(tris.len());

    let quant = |v: Vec3| -> (i64, i64, i64) {
        (
            (v[0] * 1e6).round() as i64,
            (v[1] * 1e6).round() as i64,
            (v[2] * 1e6).round() as i64,
        )
    };

    for tri in tris {
        let mut idx = [0usize; 3];
        for k in 0..3 {
            let key = quant(tri[k]);
            let id = *vert_map.entry(key).or_insert_with(|| {
                let i = verts.len();
                verts.push(tri[k]);
                i
            });
            idx[k] = id;
        }
        if idx[0] != idx[1] && idx[1] != idx[2] && idx[2] != idx[0] {
            faces.push(idx);
        }
    }
    (verts, faces)
}

pub fn indexed_mesh_to_triangles(verts: &[Vec3], faces: &[[usize; 3]]) -> Vec<Triangle> {
    let mut out = Vec::with_capacity(faces.len());
    for &[i0, i1, i2] in faces {
        if i0 < verts.len() && i1 < verts.len() && i2 < verts.len() {
            out.push([verts[i0], verts[i1], verts[i2]]);
        }
    }
    out
}

#[derive(Debug, Clone)]
struct TriAccel {
    v0: Vec3,
    v1: Vec3,
    v2: Vec3,
    normal: Vec3, // unit normal with nz >= 0
    min_x: f64,
    max_x: f64,
    min_y: f64,
    max_y: f64,
    max_z: f64,
    denom_xy: f64,
}

pub struct MeshDropCutter {
    tris: Vec<TriAccel>,
    grid_nx: usize,
    grid_ny: usize,
    min_x: f64,
    min_y: f64,
    cell_x: f64,
    cell_y: f64,
    cells: Vec<Vec<usize>>,
    pub z_floor: f64,
    pub z_top: f64,
}

impl MeshDropCutter {
    pub fn from_model(model: &Model3D) -> Self {
        let raw_tris = indexed_mesh_to_triangles(&model.mesh_vertices, &model.mesh_faces);
        Self::from_raw_triangles(&raw_tris, model)
    }

    pub fn from_raw_triangles(raw_tris: &[Triangle], model: &Model3D) -> Self {
        let z_top = -model.base_z_mm;
        let z_floor = -(model.base_z_mm + model.relief_height_mm);

        if raw_tris.is_empty() {
            return Self {
                tris: Vec::new(),
                grid_nx: 1,
                grid_ny: 1,
                min_x: model.x - 0.5 * model.width,
                min_y: model.y - 0.5 * model.height,
                cell_x: model.width.max(1.0),
                cell_y: model.height.max(1.0),
                cells: vec![Vec::new()],
                z_floor,
                z_top,
            };
        }

        let m = model.orient_matrix;
        let apply_orient = |v: Vec3| -> Vec3 {
            [
                m[0] as f64 * v[0] + m[1] as f64 * v[1] + m[2] as f64 * v[2],
                m[3] as f64 * v[0] + m[4] as f64 * v[1] + m[5] as f64 * v[2],
                m[6] as f64 * v[0] + m[7] as f64 * v[1] + m[8] as f64 * v[2],
            ]
        };

        let oriented: Vec<Triangle> = raw_tris
            .iter()
            .map(|t| [apply_orient(t[0]), apply_orient(t[1]), apply_orient(t[2])])
            .collect();

        let (mut rmin_x, mut rmax_x) = (f64::INFINITY, f64::NEG_INFINITY);
        let (mut rmin_y, mut rmax_y) = (f64::INFINITY, f64::NEG_INFINITY);
        let (mut rmin_z, mut rmax_z) = (f64::INFINITY, f64::NEG_INFINITY);
        for t in &oriented {
            for v in t {
                rmin_x = rmin_x.min(v[0]);
                rmax_x = rmax_x.max(v[0]);
                rmin_y = rmin_y.min(v[1]);
                rmax_y = rmax_y.max(v[1]);
                rmin_z = rmin_z.min(v[2]);
                rmax_z = rmax_z.max(v[2]);
            }
        }
        let sx = (rmax_x - rmin_x).max(1e-6);
        let sy = (rmax_y - rmin_y).max(1e-6);
        let sz = (rmax_z - rmin_z).max(1e-6);

        let rot_rad = model.rotation_deg.to_radians();
        let (ca, sa) = (rot_rad.cos(), rot_rad.sin());

        let to_world = |v: Vec3| -> Vec3 {
            let lx = ((v[0] - rmin_x) / sx - 0.5) * model.width;
            let ly = ((v[1] - rmin_y) / sy - 0.5) * model.height;
            let lz_norm = ((v[2] - rmin_z) / sz).clamp(0.0, 1.0);
            let wx = model.x + lx * ca - ly * sa;
            let wy = model.y + lx * sa + ly * ca;
            let wz = z_floor + lz_norm * model.relief_height_mm;
            [wx, wy, wz]
        };

        let mut accels = Vec::with_capacity(oriented.len());
        let (mut wmin_x, mut wmax_x) = (f64::INFINITY, f64::NEG_INFINITY);
        let (mut wmin_y, mut wmax_y) = (f64::INFINITY, f64::NEG_INFINITY);

        for t in &oriented {
            let v0 = to_world(t[0]);
            let v1 = to_world(t[1]);
            let v2 = to_world(t[2]);
            let e1 = [v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2]];
            let e2 = [v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2]];
            let mut n = [
                e1[1] * e2[2] - e1[2] * e2[1],
                e1[2] * e2[0] - e1[0] * e2[2],
                e1[0] * e2[1] - e1[1] * e2[0],
            ];
            let nlen = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
            if nlen < 1e-12 {
                continue;
            }
            n[0] /= nlen;
            n[1] /= nlen;
            n[2] /= nlen;
            if n[2] < 0.0 {
                n = [-n[0], -n[1], -n[2]];
            }
            let min_x = v0[0].min(v1[0]).min(v2[0]);
            let max_x = v0[0].max(v1[0]).max(v2[0]);
            let min_y = v0[1].min(v1[1]).min(v2[1]);
            let max_y = v0[1].max(v1[1]).max(v2[1]);
            let max_z = v0[2].max(v1[2]).max(v2[2]);
            wmin_x = wmin_x.min(min_x);
            wmax_x = wmax_x.max(max_x);
            wmin_y = wmin_y.min(min_y);
            wmax_y = wmax_y.max(max_y);

            let denom_xy = (v1[1] - v2[1]) * (v0[0] - v2[0]) + (v2[0] - v1[0]) * (v0[1] - v2[1]);
            accels.push(TriAccel {
                v0,
                v1,
                v2,
                normal: n,
                min_x,
                max_x,
                min_y,
                max_y,
                max_z,
                denom_xy,
            });
        }

        let span_x = (wmax_x - wmin_x).max(1e-3);
        let span_y = (wmax_y - wmin_y).max(1e-3);
        let grid_n = ((accels.len() as f64).sqrt().clamp(8.0, 64.0)) as usize;
        let grid_nx = grid_n;
        let grid_ny = grid_n;
        let cell_x = span_x / grid_nx as f64;
        let cell_y = span_y / grid_ny as f64;
        let mut cells = vec![Vec::new(); grid_nx * grid_ny];

        for (idx, t) in accels.iter().enumerate() {
            let ix0 = (((t.min_x - wmin_x) / cell_x).floor() as isize).clamp(0, (grid_nx - 1) as isize) as usize;
            let ix1 = (((t.max_x - wmin_x) / cell_x).floor() as isize).clamp(0, (grid_nx - 1) as isize) as usize;
            let iy0 = (((t.min_y - wmin_y) / cell_y).floor() as isize).clamp(0, (grid_ny - 1) as isize) as usize;
            let iy1 = (((t.max_y - wmin_y) / cell_y).floor() as isize).clamp(0, (grid_ny - 1) as isize) as usize;
            for iy in iy0..=iy1 {
                for ix in ix0..=ix1 {
                    cells[iy * grid_nx + ix].push(idx);
                }
            }
        }

        Self {
            tris: accels,
            grid_nx,
            grid_ny,
            min_x: wmin_x,
            min_y: wmin_y,
            cell_x,
            cell_y,
            cells,
            z_floor,
            z_top,
        }
    }

    pub fn is_empty(&self) -> bool {
        self.tris.is_empty()
    }

    pub fn sample_z_exact(&self, x: f64, y: f64) -> Option<f64> {
        if self.tris.is_empty() {
            return None;
        }
        let ix = ((x - self.min_x) / self.cell_x).floor() as isize;
        let iy = ((y - self.min_y) / self.cell_y).floor() as isize;
        if ix < 0 || iy < 0 || ix >= self.grid_nx as isize || iy >= self.grid_ny as isize {
            return None;
        }
        let bucket = &self.cells[iy as usize * self.grid_nx + ix as usize];
        let mut best: Option<f64> = None;
        for &ti in bucket {
            let t = &self.tris[ti];
            if x < t.min_x - 1e-6 || x > t.max_x + 1e-6 || y < t.min_y - 1e-6 || y > t.max_y + 1e-6 {
                continue;
            }
            if t.denom_xy.abs() < 1e-12 {
                continue;
            }
            let inv_d = 1.0 / t.denom_xy;
            let w0 = ((t.v1[1] - t.v2[1]) * (x - t.v2[0]) + (t.v2[0] - t.v1[0]) * (y - t.v2[1])) * inv_d;
            let w1 = ((t.v2[1] - t.v0[1]) * (x - t.v2[0]) + (t.v0[0] - t.v2[0]) * (y - t.v2[1])) * inv_d;
            let w2 = 1.0 - w0 - w1;
            if w0 >= -1e-5 && w1 >= -1e-5 && w2 >= -1e-5 {
                let z = w0 * t.v0[2] + w1 * t.v1[2] + w2 * t.v2[2];
                best = Some(best.map_or(z, |b| b.max(z)));
            }
        }
        best
    }

    /// Exact drop-cutter height for a single (x, y) position using tool geometry (end_mill, ball_nose, v_bit).
    pub fn drop_cutter_single(&self, x: f64, y: f64, tool: &ToolBit, allowance_mm: f64) -> f64 {
        let mut z_best = self.z_floor;
        if self.tris.is_empty() {
            return z_best;
        }
        let r = (0.5 * tool.diameter_mm + allowance_mm).max(0.05);
        let r2 = r * r;
        let is_ball = tool.kind == "ball_nose";
        let is_vbit = tool.kind == "v_bit" || tool.kind == "engraving";
        let tan_half = (0.5 * tool.v_angle_deg.clamp(10.0, 170.0)).to_radians().tan().max(0.05);

        let ix0 = (((x - r - self.min_x) / self.cell_x).floor() as isize).clamp(0, (self.grid_nx - 1) as isize) as usize;
        let ix1 = (((x + r - self.min_x) / self.cell_x).floor() as isize).clamp(0, (self.grid_nx - 1) as isize) as usize;
        let iy0 = (((y - r - self.min_y) / self.cell_y).floor() as isize).clamp(0, (self.grid_ny - 1) as isize) as usize;
        let iy1 = (((y + r - self.min_y) / self.cell_y).floor() as isize).clamp(0, (self.grid_ny - 1) as isize) as usize;

        for iy in iy0..=iy1 {
            for ix in ix0..=ix1 {
                for &ti in &self.cells[iy * self.grid_nx + ix] {
                    let t = &self.tris[ti];
                    if t.max_z + allowance_mm <= z_best {
                        continue;
                    }
                    if x + r < t.min_x || x - r > t.max_x || y + r < t.min_y || y - r > t.max_y {
                        continue;
                    }

                    // 1. Vertex contacts
                    for v in [t.v0, t.v1, t.v2] {
                        let dx = x - v[0];
                        let dy = y - v[1];
                        let d2 = dx * dx + dy * dy;
                        if d2 <= r2 {
                            let zc = if is_ball {
                                v[2] + (r2 - d2).max(0.0).sqrt() - r + allowance_mm
                            } else if is_vbit {
                                v[2] - d2.sqrt() / tan_half + allowance_mm
                            } else {
                                v[2] + allowance_mm
                            };
                            if zc > z_best {
                                z_best = zc;
                            }
                        }
                    }

                    // 2. Edge contacts
                    let edges = [(t.v0, t.v1), (t.v1, t.v2), (t.v2, t.v0)];
                    for (a, b) in edges {
                        let ex = b[0] - a[0];
                        let ey = b[1] - a[1];
                        let ez = b[2] - a[2];
                        let len2 = ex * ex + ey * ey;
                        if len2 < 1e-12 {
                            continue;
                        }
                        let t_proj = (((x - a[0]) * ex + (y - a[1]) * ey) / len2).clamp(0.0, 1.0);
                        let px = a[0] + t_proj * ex;
                        let py = a[1] + t_proj * ey;
                        let pz = a[2] + t_proj * ez;
                        let dx = x - px;
                        let dy = y - py;
                        let d2 = dx * dx + dy * dy;
                        if d2 <= r2 {
                            if is_ball {
                                // Solve sphere-segment contact along edge slope
                                let edge_len = len2.sqrt();
                                let ux = ex / edge_len;
                                let uy = ey / edge_len;
                                let dz_ds = ez / edge_len;
                                let perp = (x - a[0]) * (-uy) + (y - a[1]) * ux;
                                let rem = r2 - perp * perp;
                                if rem > 0.0 {
                                    // Optimal shift along edge for sloped ball contact
                                    let s0 = (x - a[0]) * ux + (y - a[1]) * uy;
                                    let slope_shift = (rem.sqrt() * dz_ds / (1.0 + dz_ds * dz_ds).sqrt()).clamp(-r, r);
                                    let s_opt = (s0 + slope_shift).clamp(0.0, edge_len);
                                    let ds = s_opt - s0;
                                    let horiz2 = perp * perp + ds * ds;
                                    if horiz2 <= r2 {
                                        let ze = a[2] + (s_opt / edge_len) * ez;
                                        let zc = ze + (r2 - horiz2).max(0.0).sqrt() - r + allowance_mm;
                                        if zc > z_best {
                                            z_best = zc;
                                        }
                                    }
                                }
                            } else if is_vbit {
                                let zc = pz - d2.sqrt() / tan_half + allowance_mm;
                                if zc > z_best {
                                    z_best = zc;
                                }
                            } else {
                                // Flat endmill: highest point on edge within radius r of (x, y)
                                let s0 = ((x - a[0]) * ex + (y - a[1]) * ey) / len2;
                                let perp2 = d2;
                                let chord_half = ((r2 - perp2).max(0.0) / len2).sqrt();
                                let t_hi = if ez >= 0.0 {
                                    (s0 + chord_half).clamp(0.0, 1.0)
                                } else {
                                    (s0 - chord_half).clamp(0.0, 1.0)
                                };
                                let zc = a[2] + t_hi * ez + allowance_mm;
                                if zc > z_best {
                                    z_best = zc;
                                }
                            }
                        }
                    }

                    // 3. Facet interior contact
                    if t.normal[2] > 1e-4 && t.denom_xy.abs() > 1e-12 {
                        let (cx, cy, z_offset) = if is_ball {
                            // Contact point on facet is shifted by -R * (nx, ny)
                            let cx = x - r * t.normal[0];
                            let cy = y - r * t.normal[1];
                            (cx, cy, r * t.normal[2] - r + allowance_mm)
                        } else if is_vbit {
                            // Cone touches facet at tip or along steepest ascent if slope > cone angle
                            let slope_xy = (t.normal[0] * t.normal[0] + t.normal[1] * t.normal[1]).sqrt();
                            let facet_tan = slope_xy / t.normal[2];
                            if facet_tan <= 1.0 / tan_half {
                                (x, y, allowance_mm)
                            } else {
                                let inv_s = 1.0 / slope_xy.max(1e-9);
                                let cx = x - r * t.normal[0] * inv_s;
                                let cy = y - r * t.normal[1] * inv_s;
                                (cx, cy, -r / tan_half + allowance_mm)
                            }
                        } else {
                            // Flat endmill: shift uphill along (-nx, -ny) by radius r
                            let slope_xy = (t.normal[0] * t.normal[0] + t.normal[1] * t.normal[1]).sqrt();
                            if slope_xy > 1e-6 {
                                let inv_s = 1.0 / slope_xy;
                                (x - r * t.normal[0] * inv_s, y - r * t.normal[1] * inv_s, allowance_mm)
                            } else {
                                (x, y, allowance_mm)
                            }
                        };

                        let inv_d = 1.0 / t.denom_xy;
                        let w0 = ((t.v1[1] - t.v2[1]) * (cx - t.v2[0]) + (t.v2[0] - t.v1[0]) * (cy - t.v2[1])) * inv_d;
                        let w1 = ((t.v2[1] - t.v0[1]) * (cx - t.v2[0]) + (t.v0[0] - t.v2[0]) * (cy - t.v2[1])) * inv_d;
                        let w2 = 1.0 - w0 - w1;
                        if w0 >= -1e-5 && w1 >= -1e-5 && w2 >= -1e-5 {
                            let z_face = w0 * t.v0[2] + w1 * t.v1[2] + w2 * t.v2[2];
                            let zc = z_face + z_offset;
                            if zc > z_best {
                                z_best = zc;
                            }
                        }
                    }
                }
            }
        }

        z_best.min(self.z_top + allowance_mm)
    }

    pub fn drop_cutter_batch(&self, pts: &[(f64, f64)], tool: &ToolBit, allowance_mm: f64) -> Vec<f64> {
        pts.par_iter()
            .map(|&(x, y)| self.drop_cutter_single(x, y, tool, allowance_mm))
            .collect()
    }

    pub fn get_world_triangles_stock_z(&self) -> Vec<Triangle> {
        self.tris.iter().map(|t| [t.v0, t.v1, t.v2]).collect()
    }

    /// Returns interleaved [x, y, z, nx, ny, nz] float32 buffer for OpenGL rendering.
    pub fn get_opengl_mesh_buffers(&self) -> Vec<f32> {
        let mut out = Vec::with_capacity(self.tris.len() * 18);
        for t in &self.tris {
            for v in [t.v0, t.v1, t.v2] {
                out.push(v[0] as f32);
                out.push(v[1] as f32);
                out.push(v[2] as f32);
                out.push(t.normal[0] as f32);
                out.push(t.normal[1] as f32);
                out.push(t.normal[2] as f32);
            }
        }
        out
    }
}
