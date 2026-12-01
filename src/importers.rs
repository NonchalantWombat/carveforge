//! Importers for SVG, DXF, STL (binary & ASCII), and OBJ files, plus exact 90-degree 3D orientation transforms.

use std::collections::HashMap;
use std::fs;
use std::path::Path;

use crate::mesh3d::{triangles_to_indexed_mesh, MeshDropCutter, Triangle, Vec3};
use crate::models::{new_id, Model3D, Shape};

pub type Pt = (f64, f64);

/// Construct a normalized `"polyline"` Shape whose `points` are centered at `(0, 0)` in local space
/// and whose `x`, `y`, `width`, `height` reflect its world position and extents so it can be freely
/// repositioned, scaled, and rotated.
pub fn make_polyline_shape(
    id: String,
    name: String,
    raw_polylines: Vec<Vec<Pt>>,
    closed: bool,
    layer: String,
) -> Shape {
    let (mut min_x, mut max_x) = (f64::INFINITY, f64::NEG_INFINITY);
    let (mut min_y, mut max_y) = (f64::INFINITY, f64::NEG_INFINITY);
    for pl in &raw_polylines {
        for &(px, py) in pl {
            min_x = min_x.min(px);
            max_x = max_x.max(px);
            min_y = min_y.min(py);
            max_y = max_y.max(py);
        }
    }
    if !min_x.is_finite() {
        return Shape {
            id,
            name,
            kind: "polyline".into(),
            points: raw_polylines,
            closed,
            layer,
            ..Shape::default()
        };
    }
    let cx = 0.5 * (min_x + max_x);
    let cy = 0.5 * (min_y + max_y);
    let w = (max_x - min_x).max(0.1);
    let h = (max_y - min_y).max(0.1);
    let local_polys: Vec<Vec<Pt>> = raw_polylines
        .into_iter()
        .map(|pl| pl.into_iter().map(|(px, py)| (px - cx, py - cy)).collect())
        .collect();
    Shape {
        id,
        name,
        kind: "polyline".into(),
        x: cx,
        y: cy,
        width: w,
        height: h,
        points: local_polys,
        closed,
        layer,
        ..Shape::default()
    }
}

fn fit_and_center_shapes(shapes: &mut [Shape], job_w: f64, job_h: f64) {
    if shapes.is_empty() || job_w <= 0.0 || job_h <= 0.0 {
        return;
    }
    let (mut min_x, mut max_x) = (f64::INFINITY, f64::NEG_INFINITY);
    let (mut min_y, mut max_y) = (f64::INFINITY, f64::NEG_INFINITY);
    for s in shapes.iter() {
        min_x = min_x.min(s.x - 0.5 * s.width);
        max_x = max_x.max(s.x + 0.5 * s.width);
        min_y = min_y.min(s.y - 0.5 * s.height);
        max_y = max_y.max(s.y + 0.5 * s.height);
    }
    if !min_x.is_finite() {
        return;
    }
    let span_x = (max_x - min_x).max(1e-6);
    let span_y = (max_y - min_y).max(1e-6);
    let cx = 0.5 * (min_x + max_x);
    let cy = 0.5 * (min_y + max_y);

    let scale = if span_x > job_w * 0.92 || span_y > job_h * 0.92 {
        ((job_w * 0.80) / span_x).min((job_h * 0.80) / span_y)
    } else {
        1.0
    };
    let out_of_bounds = min_x < 0.0 || min_y < 0.0 || max_x > job_w || max_y > job_h || scale < 1.0;
    if !out_of_bounds {
        return;
    }
    let target_cx = 0.5 * job_w;
    let target_cy = 0.5 * job_h;
    for s in shapes.iter_mut() {
        s.x = target_cx + (s.x - cx) * scale;
        s.y = target_cy + (s.y - cy) * scale;
        s.width *= scale;
        s.height *= scale;
    }
}

// ---------------------------------------------------------------------------
// Exact 90-degree 3D Orientation Matrices
// ---------------------------------------------------------------------------

pub const IDENTITY_MAT3: [i32; 9] = [1, 0, 0, 0, 1, 0, 0, 0, 1];

pub fn matmul3(a: [i32; 9], b: [i32; 9]) -> [i32; 9] {
    let mut out = [0i32; 9];
    for r in 0..3 {
        for c in 0..3 {
            out[r * 3 + c] = a[r * 3] * b[c] + a[r * 3 + 1] * b[3 + c] + a[r * 3 + 2] * b[6 + c];
        }
    }
    out
}

pub fn axis_rotation_matrix_90(axis: char, steps_90: i32) -> [i32; 9] {
    let k = steps_90.rem_euclid(4);
    let base = match axis.to_ascii_lowercase() {
        'x' => [1, 0, 0, 0, 0, -1, 0, 1, 0],
        'y' => [0, 0, 1, 0, 1, 0, -1, 0, 0],
        'z' => [0, -1, 0, 1, 0, 0, 0, 0, 1],
        _ => IDENTITY_MAT3,
    };
    let mut out = IDENTITY_MAT3;
    for _ in 0..k {
        out = matmul3(base, out);
    }
    out
}

pub fn euler_xyz_matrix_90(rot_x_deg: i32, rot_y_deg: i32, rot_z_deg: i32) -> [i32; 9] {
    let rx = axis_rotation_matrix_90('x', (rot_x_deg as f64 / 90.0).round() as i32);
    let ry = axis_rotation_matrix_90('y', (rot_y_deg as f64 / 90.0).round() as i32);
    let rz = axis_rotation_matrix_90('z', (rot_z_deg as f64 / 90.0).round() as i32);
    matmul3(rz, matmul3(ry, rx))
}

pub fn orient_matrix_to_euler_90(mat: [i32; 9]) -> (i32, i32, i32) {
    let mut best: Option<(i32, i32, i32, i32, i32)> = None;
    for rx in [0, 90, 180, 270] {
        for ry in [0, 90, 180, 270] {
            for rz in [0, 90, 180, 270] {
                if euler_xyz_matrix_90(rx, ry, rz) == mat {
                    let nz = i32::from(rx != 0) + i32::from(ry != 0) + i32::from(rz != 0);
                    let cost = rx.min(360 - rx) + ry.min(360 - ry) + rz.min(360 - rz);
                    let cand = (nz, cost, rx, ry, rz);
                    if best.map_or(true, |b| cand < b) {
                        best = Some(cand);
                    }
                }
            }
        }
    }
    best.map(|(_, _, rx, ry, rz)| (rx, ry, rz)).unwrap_or((0, 0, 0))
}

fn apply_orient_matrix(tris: &[Triangle], mat: [i32; 9]) -> Vec<Triangle> {
    if mat == IDENTITY_MAT3 {
        return tris.to_vec();
    }
    let m = mat.map(|v| v as f64);
    let xform = |v: Vec3| -> Vec3 {
        [
            m[0] * v[0] + m[1] * v[1] + m[2] * v[2],
            m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
            m[6] * v[0] + m[7] * v[1] + m[8] * v[2],
        ]
    };
    tris.iter().map(|t| [xform(t[0]), xform(t[1]), xform(t[2])]).collect()
}

// ---------------------------------------------------------------------------
// STL & OBJ Loader
// ---------------------------------------------------------------------------

fn load_stl_triangles(bytes: &[u8]) -> Result<Vec<Triangle>, String> {
    // Check binary STL: 80-byte header + 4-byte tri count + count*50 bytes
    if bytes.len() >= 84 {
        let count = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize;
        let expected = 84usize.saturating_add(count.saturating_mul(50));
        if count > 0 && expected == bytes.len() {
            let mut tris = Vec::with_capacity(count);
            for i in 0..count {
                let off = 84 + i * 50 + 12; // skip 12-byte normal
                let rf = |o: usize| -> f64 {
                    f32::from_le_bytes([bytes[o], bytes[o + 1], bytes[o + 2], bytes[o + 3]]) as f64
                };
                let v0 = [rf(off), rf(off + 4), rf(off + 8)];
                let v1 = [rf(off + 12), rf(off + 16), rf(off + 20)];
                let v2 = [rf(off + 24), rf(off + 28), rf(off + 32)];
                tris.push([v0, v1, v2]);
            }
            return Ok(tris);
        }
    }

    // ASCII STL fallback
    let text = String::from_utf8_lossy(bytes);
    let mut tris = Vec::new();
    let mut cur: Vec<Vec3> = Vec::with_capacity(3);
    for line in text.lines() {
        let trimmed = line.trim();
        if let Some(rest) = trimmed.strip_prefix("vertex") {
            let nums: Vec<f64> = rest
                .split_whitespace()
                .filter_map(|s| s.parse::<f64>().ok())
                .collect();
            if nums.len() >= 3 {
                cur.push([nums[0], nums[1], nums[2]]);
                if cur.len() == 3 {
                    tris.push([cur[0], cur[1], cur[2]]);
                    cur.clear();
                }
            }
        }
    }
    if tris.is_empty() {
        Err("No triangles found in STL file".into())
    } else {
        Ok(tris)
    }
}

fn load_obj_triangles(text: &str) -> Result<Vec<Triangle>, String> {
    let mut verts: Vec<Vec3> = Vec::new();
    let mut tris: Vec<Triangle> = Vec::new();
    for line in text.lines() {
        let trimmed = line.trim();
        if let Some(rest) = trimmed.strip_prefix("v ") {
            let nums: Vec<f64> = rest
                .split_whitespace()
                .filter_map(|s| s.parse::<f64>().ok())
                .collect();
            if nums.len() >= 3 {
                verts.push([nums[0], nums[1], nums[2]]);
            }
        } else if let Some(rest) = trimmed.strip_prefix("f ") {
            let mut idxs: Vec<usize> = Vec::new();
            for tok in rest.split_whitespace() {
                if let Some(first) = tok.split('/').next() {
                    if let Ok(raw_i) = first.parse::<isize>() {
                        let resolved = if raw_i < 0 {
                            (verts.len() as isize + raw_i) as usize
                        } else {
                            (raw_i - 1) as usize
                        };
                        if resolved < verts.len() {
                            idxs.push(resolved);
                        }
                    }
                }
            }
            for i in 1..idxs.len().saturating_sub(1) {
                tris.push([verts[idxs[0]], verts[idxs[i]], verts[idxs[i + 1]]]);
            }
        }
    }
    if tris.is_empty() {
        Err("No triangles found in OBJ file".into())
    } else {
        Ok(tris)
    }
}

pub fn load_3d_triangles(path: &Path) -> Result<Vec<Triangle>, String> {
    let ext = path
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    if ext == "obj" {
        let text = fs::read_to_string(path).map_err(|e| e.to_string())?;
        load_obj_triangles(&text)
    } else {
        let bytes = fs::read(path).map_err(|e| e.to_string())?;
        load_stl_triangles(&bytes)
    }
}

fn rasterize_triangles(tris: &[Triangle], max_dim: usize) -> (usize, usize, Vec<f64>, (f64, f64, f64)) {
    let (mut min_x, mut max_x) = (f64::INFINITY, f64::NEG_INFINITY);
    let (mut min_y, mut max_y) = (f64::INFINITY, f64::NEG_INFINITY);
    let (mut min_z, mut max_z) = (f64::INFINITY, f64::NEG_INFINITY);
    for t in tris {
        for v in t {
            min_x = min_x.min(v[0]);
            max_x = max_x.max(v[0]);
            min_y = min_y.min(v[1]);
            max_y = max_y.max(v[1]);
            min_z = min_z.min(v[2]);
            max_z = max_z.max(v[2]);
        }
    }
    let sx = (max_x - min_x).max(1e-6);
    let sy = (max_y - min_y).max(1e-6);
    let sz = (max_z - min_z).max(1e-6);

    let (nx, ny) = if sx >= sy {
        (max_dim, ((max_dim as f64 * sy / sx).round() as usize).max(16))
    } else {
        (((max_dim as f64 * sx / sy).round() as usize).max(16), max_dim)
    };

    let mut grid = vec![0.0f64; nx * ny];
    let inv_sx = (nx - 1) as f64 / sx;
    let inv_sy = (ny - 1) as f64 / sy;

    for &[v0, v1, v2] in tris {
        let (x0, y0, z0) = ((v0[0] - min_x) * inv_sx, (v0[1] - min_y) * inv_sy, (v0[2] - min_z) / sz);
        let (x1, y1, z1) = ((v1[0] - min_x) * inv_sx, (v1[1] - min_y) * inv_sy, (v1[2] - min_z) / sz);
        let (x2, y2, z2) = ((v2[0] - min_x) * inv_sx, (v2[1] - min_y) * inv_sy, (v2[2] - min_z) / sz);

        let ix0 = (x0.min(x1).min(x2).floor() as isize).clamp(0, (nx - 1) as isize) as usize;
        let ix1 = (x0.max(x1).max(x2).ceil() as isize).clamp(0, (nx - 1) as isize) as usize;
        let iy0 = (y0.min(y1).min(y2).floor() as isize).clamp(0, (ny - 1) as isize) as usize;
        let iy1 = (y0.max(y1).max(y2).ceil() as isize).clamp(0, (ny - 1) as isize) as usize;

        let denom = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2);
        if denom.abs() < 1e-12 {
            continue;
        }
        let inv_d = 1.0 / denom;
        for iy in iy0..=iy1 {
            let py = iy as f64;
            let row = iy * nx;
            for ix in ix0..=ix1 {
                let px = ix as f64;
                let w0 = ((y1 - y2) * (px - x2) + (x2 - x1) * (py - y2)) * inv_d;
                let w1 = ((y2 - y0) * (px - x2) + (x0 - x2) * (py - y2)) * inv_d;
                let w2 = 1.0 - w0 - w1;
                if w0 >= -1e-4 && w1 >= -1e-4 && w2 >= -1e-4 {
                    let zv = (w0 * z0 + w1 * z1 + w2 * z2).clamp(0.0, 1.0);
                    if zv > grid[row + ix] {
                        grid[row + ix] = zv;
                    }
                }
            }
        }
    }

    (nx, ny, grid, (sx, sy, sz))
}

fn fit_model_dimensions(sx: f64, sy: f64, sz: f64, job_w: f64, job_h: f64, job_t: f64) -> (f64, f64, f64, f64) {
    let mut scale = 1.0;
    if sx > job_w * 0.85 || sy > job_h * 0.85 {
        scale = ((job_w * 0.75) / sx.max(1e-6)).min((job_h * 0.75) / sy.max(1e-6));
    }
    let w_mm = (sx * scale).max(1.0);
    let h_mm = (sy * scale).max(1.0);
    let relief_mm = (sz * scale).max(1.0).min((job_t * 0.8).max(2.0));
    (w_mm, h_mm, relief_mm, scale)
}

pub fn build_model3d_from_triangles(
    tris: &[Triangle],
    name: &str,
    source_path: &str,
    job_w: f64,
    job_h: f64,
    job_t: f64,
    orient_matrix: [i32; 9],
    max_dim: usize,
) -> Result<Model3D, String> {
    if tris.is_empty() {
        return Err(format!("No 3D triangles found in {name}"));
    }
    let (rx, ry, rz) = orient_matrix_to_euler_90(orient_matrix);
    let (mesh_verts, mesh_faces) = triangles_to_indexed_mesh(tris);
    let oriented = apply_orient_matrix(tris, orient_matrix);
    let (nx, ny, grid, (sx, sy, sz)) = rasterize_triangles(&oriented, max_dim);
    let (w_mm, h_mm, relief_mm, scale) = fit_model_dimensions(sx, sy, sz, job_w, job_h, job_t);

    Ok(Model3D {
        id: new_id("m3d"),
        name: name.to_string(),
        source_path: source_path.to_string(),
        x: 0.5 * job_w,
        y: 0.5 * job_h,
        width: w_mm,
        height: h_mm,
        relief_height_mm: relief_mm,
        base_z_mm: 0.0,
        rotation_deg: 0.0,
        rot_x_deg: rx,
        rot_y_deg: ry,
        rot_z_deg: rz,
        orient_matrix,
        raw_scale: scale,
        mesh_vertices: mesh_verts,
        mesh_faces,
        grid_nx: nx,
        grid_ny: ny,
        grid_z: grid,
        triangle_count: tris.len(),
        visible: true,
    })
}

pub fn import_3d_model_file(
    path: &Path,
    job_w: f64,
    job_h: f64,
    job_t: f64,
    orient_matrix: Option<[i32; 9]>,
) -> Result<Model3D, String> {
    let tris = load_3d_triangles(path)?;
    let name = path
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("3D Model");
    build_model3d_from_triangles(
        &tris,
        name,
        &path.to_string_lossy(),
        job_w,
        job_h,
        job_t,
        orient_matrix.unwrap_or(IDENTITY_MAT3),
        420,
    )
}

pub fn apply_3d_model_orientation(model: &mut Model3D, orient_matrix: [i32; 9], job_w: f64, job_h: f64, job_t: f64) {
    let raw_tris = crate::mesh3d::indexed_mesh_to_triangles(&model.mesh_vertices, &model.mesh_faces);
    if raw_tris.is_empty() {
        return;
    }
    let (rx, ry, rz) = orient_matrix_to_euler_90(orient_matrix);
    let oriented = apply_orient_matrix(&raw_tris, orient_matrix);
    let (nx, ny, grid, (sx, sy, sz)) = rasterize_triangles(&oriented, 420);
    let (w_mm, h_mm, relief_mm, scale) = fit_model_dimensions(sx, sy, sz, job_w, job_h, job_t);
    model.orient_matrix = orient_matrix;
    model.rot_x_deg = rx;
    model.rot_y_deg = ry;
    model.rot_z_deg = rz;
    model.width = w_mm;
    model.height = h_mm;
    model.relief_height_mm = relief_mm;
    model.raw_scale = scale;
    model.grid_nx = nx;
    model.grid_ny = ny;
    model.grid_z = grid;
}

pub fn rotate_3d_model(model: &mut Model3D, axis: char, steps_90: i32, job_w: f64, job_h: f64, job_t: f64) {
    let delta = axis_rotation_matrix_90(axis, steps_90);
    let next = matmul3(delta, model.orient_matrix);
    apply_3d_model_orientation(model, next, job_w, job_h, job_t);
}

pub fn reset_3d_model_orientation(model: &mut Model3D, job_w: f64, job_h: f64, job_t: f64) {
    apply_3d_model_orientation(model, IDENTITY_MAT3, job_w, job_h, job_t);
}

pub fn sample_model3d_z_mm(model: &Model3D, x: f64, y: f64) -> f64 {
    if !model.mesh_vertices.is_empty() && !model.mesh_faces.is_empty() {
        let dc = MeshDropCutter::from_model(model);
        if let Some(z) = dc.sample_z_exact(x, y) {
            return z;
        }
        return dc.z_floor;
    }
    let z_floor = -(model.base_z_mm + model.relief_height_mm);
    if model.grid_nx < 2 || model.grid_ny < 2 || model.grid_z.len() != model.grid_nx * model.grid_ny {
        return z_floor;
    }
    let dx = x - model.x;
    let dy = y - model.y;
    let ang = (-model.rotation_deg).to_radians();
    let lx = dx * ang.cos() - dy * ang.sin();
    let ly = dx * ang.sin() + dy * ang.cos();
    let u = lx / model.width.max(1e-6) + 0.5;
    let v = ly / model.height.max(1e-6) + 0.5;
    if !(0.0..=1.0).contains(&u) || !(0.0..=1.0).contains(&v) {
        return z_floor;
    }
    let fx = u * (model.grid_nx - 1) as f64;
    let fy = v * (model.grid_ny - 1) as f64;
    let ix0 = (fx.floor() as usize).min(model.grid_nx - 2);
    let iy0 = (fy.floor() as usize).min(model.grid_ny - 2);
    let tx = fx - ix0 as f64;
    let ty = fy - iy0 as f64;
    let g = &model.grid_z;
    let nx = model.grid_nx;
    let z00 = g[iy0 * nx + ix0];
    let z10 = g[iy0 * nx + ix0 + 1];
    let z01 = g[(iy0 + 1) * nx + ix0];
    let z11 = g[(iy0 + 1) * nx + ix0 + 1];
    let z_norm = (z00 * (1.0 - tx) + z10 * tx) * (1.0 - ty) + (z01 * (1.0 - tx) + z11 * tx) * ty;
    z_floor + z_norm * model.relief_height_mm
}

// ---------------------------------------------------------------------------
// SVG Importer
// ---------------------------------------------------------------------------

fn parse_svg_len(raw: &str) -> f64 {
    let s = raw.trim();
    let num_end = s
        .find(|c: char| !(c.is_ascii_digit() || c == '.' || c == '-' || c == '+' || c == 'e' || c == 'E'))
        .unwrap_or(s.len());
    let val: f64 = s[..num_end].parse().unwrap_or(0.0);
    match s[num_end..].trim() {
        "mm" => val,
        "cm" => val * 10.0,
        "in" => val * 25.4,
        "pt" => val * 25.4 / 72.0,
        "pc" => val * 25.4 / 6.0,
        _ => val * 25.4 / 96.0,
    }
}

fn parse_attrs(tag_body: &str) -> HashMap<String, String> {
    let mut map = HashMap::new();
    let bytes = tag_body.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        while i < bytes.len() && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        let k_start = i;
        while i < bytes.len() && bytes[i] != b'=' && !bytes[i].is_ascii_whitespace() && bytes[i] != b'/' {
            i += 1;
        }
        let key = tag_body[k_start..i].to_string();
        while i < bytes.len() && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if i < bytes.len() && bytes[i] == b'=' {
            i += 1;
            while i < bytes.len() && bytes[i].is_ascii_whitespace() {
                i += 1;
            }
            if i < bytes.len() && (bytes[i] == b'"' || bytes[i] == b'\'') {
                let q = bytes[i];
                i += 1;
                let v_start = i;
                while i < bytes.len() && bytes[i] != q {
                    i += 1;
                }
                let val = tag_body[v_start..i].to_string();
                if i < bytes.len() {
                    i += 1;
                }
                if !key.is_empty() {
                    map.insert(key, val);
                }
            }
        } else {
            i += 1;
        }
    }
    map
}

fn tokenize_svg_path(d: &str) -> Vec<String> {
    let mut toks = Vec::new();
    let mut cur = String::new();
    let chars: Vec<char> = d.chars().collect();
    let mut i = 0;
    while i < chars.len() {
        let c = chars[i];
        if c.is_ascii_alphabetic() && c != 'e' && c != 'E' {
            if !cur.is_empty() {
                toks.push(std::mem::take(&mut cur));
            }
            toks.push(c.to_string());
            i += 1;
        } else if c.is_ascii_whitespace() || c == ',' {
            if !cur.is_empty() {
                toks.push(std::mem::take(&mut cur));
            }
            i += 1;
        } else if (c == '-' || c == '+') && !cur.is_empty() && !cur.ends_with('e') && !cur.ends_with('E') {
            toks.push(std::mem::take(&mut cur));
            cur.push(c);
            i += 1;
        } else {
            cur.push(c);
            i += 1;
        }
    }
    if !cur.is_empty() {
        toks.push(cur);
    }
    toks
}

fn parse_svg_path_d(d: &str) -> Vec<(Vec<Pt>, bool)> {
    let toks = tokenize_svg_path(d);
    let mut subpaths: Vec<(Vec<Pt>, bool)> = Vec::new();
    let mut cur_pts: Vec<Pt> = Vec::new();
    let mut cx = 0.0f64;
    let mut cy = 0.0f64;
    let mut sx = 0.0f64;
    let mut sy = 0.0f64;
    let mut cmd = ' ';
    let mut i = 0usize;

    let next_f = |toks: &[String], idx: &mut usize| -> Option<f64> {
        if *idx < toks.len() {
            if let Ok(v) = toks[*idx].parse::<f64>() {
                *idx += 1;
                return Some(v);
            }
        }
        None
    };

    while i < toks.len() {
        let t = &toks[i];
        if t.len() == 1 && t.chars().next().unwrap().is_ascii_alphabetic() {
            cmd = t.chars().next().unwrap();
            i += 1;
            if cmd == 'Z' || cmd == 'z' {
                if !cur_pts.is_empty() {
                    cur_pts.push((sx, sy));
                    subpaths.push((std::mem::take(&mut cur_pts), true));
                }
                cx = sx;
                cy = sy;
                continue;
            }
        }
        match cmd {
            'M' | 'm' => {
                if let (Some(x), Some(y)) = (next_f(&toks, &mut i), next_f(&toks, &mut i)) {
                    if !cur_pts.is_empty() {
                        subpaths.push((std::mem::take(&mut cur_pts), false));
                    }
                    if cmd == 'm' {
                        cx += x;
                        cy += y;
                    } else {
                        cx = x;
                        cy = y;
                    }
                    sx = cx;
                    sy = cy;
                    cur_pts.push((cx, cy));
                    cmd = if cmd == 'm' { 'l' } else { 'L' };
                } else {
                    i += 1;
                }
            }
            'L' | 'l' => {
                if let (Some(x), Some(y)) = (next_f(&toks, &mut i), next_f(&toks, &mut i)) {
                    if cmd == 'l' {
                        cx += x;
                        cy += y;
                    } else {
                        cx = x;
                        cy = y;
                    }
                    cur_pts.push((cx, cy));
                } else {
                    i += 1;
                }
            }
            'H' | 'h' => {
                if let Some(x) = next_f(&toks, &mut i) {
                    cx = if cmd == 'h' { cx + x } else { x };
                    cur_pts.push((cx, cy));
                } else {
                    i += 1;
                }
            }
            'V' | 'v' => {
                if let Some(y) = next_f(&toks, &mut i) {
                    cy = if cmd == 'v' { cy + y } else { y };
                    cur_pts.push((cx, cy));
                } else {
                    i += 1;
                }
            }
            'C' | 'c' => {
                if let (Some(x1), Some(y1), Some(x2), Some(y2), Some(x3), Some(y3)) = (
                    next_f(&toks, &mut i),
                    next_f(&toks, &mut i),
                    next_f(&toks, &mut i),
                    next_f(&toks, &mut i),
                    next_f(&toks, &mut i),
                    next_f(&toks, &mut i),
                ) {
                    let (p0, p1, p2, p3) = if cmd == 'c' {
                        ((cx, cy), (cx + x1, cy + y1), (cx + x2, cy + y2), (cx + x3, cy + y3))
                    } else {
                        ((cx, cy), (x1, y1), (x2, y2), (x3, y3))
                    };
                    for step in 1..=14 {
                        let t = step as f64 / 14.0;
                        let mt = 1.0 - t;
                        let px = mt.powi(3) * p0.0 + 3.0 * mt.powi(2) * t * p1.0 + 3.0 * mt * t.powi(2) * p2.0 + t.powi(3) * p3.0;
                        let py = mt.powi(3) * p0.1 + 3.0 * mt.powi(2) * t * p1.1 + 3.0 * mt * t.powi(2) * p2.1 + t.powi(3) * p3.1;
                        cur_pts.push((px, py));
                    }
                    cx = p3.0;
                    cy = p3.1;
                } else {
                    i += 1;
                }
            }
            'Q' | 'q' => {
                if let (Some(x1), Some(y1), Some(x2), Some(y2)) = (
                    next_f(&toks, &mut i),
                    next_f(&toks, &mut i),
                    next_f(&toks, &mut i),
                    next_f(&toks, &mut i),
                ) {
                    let (p0, p1, p2) = if cmd == 'q' {
                        ((cx, cy), (cx + x1, cy + y1), (cx + x2, cy + y2))
                    } else {
                        ((cx, cy), (x1, y1), (x2, y2))
                    };
                    for step in 1..=10 {
                        let t = step as f64 / 10.0;
                        let mt = 1.0 - t;
                        let px = mt * mt * p0.0 + 2.0 * mt * t * p1.0 + t * t * p2.0;
                        let py = mt * mt * p0.1 + 2.0 * mt * t * p1.1 + t * t * p2.1;
                        cur_pts.push((px, py));
                    }
                    cx = p2.0;
                    cy = p2.1;
                } else {
                    i += 1;
                }
            }
            'A' | 'a' => {
                if let (Some(rx_in), Some(ry_in), Some(rot_deg), Some(large_arc), Some(sweep_flag), Some(ex), Some(ey)) = (
                    next_f(&toks, &mut i),
                    next_f(&toks, &mut i),
                    next_f(&toks, &mut i),
                    next_f(&toks, &mut i),
                    next_f(&toks, &mut i),
                    next_f(&toks, &mut i),
                    next_f(&toks, &mut i),
                ) {
                    let (x2, y2) = if cmd == 'a' { (cx + ex, cy + ey) } else { (ex, ey) };
                    tessellate_svg_arc((cx, cy), (x2, y2), rx_in.abs(), ry_in.abs(), rot_deg, large_arc > 0.5, sweep_flag > 0.5, &mut cur_pts);
                    cx = x2;
                    cy = y2;
                } else {
                    i += 1;
                }
            }
            _ => {
                i += 1;
            }
        }
    }
    if !cur_pts.is_empty() {
        subpaths.push((cur_pts, false));
    }
    subpaths
}

fn tessellate_svg_arc(
    p1: Pt,
    p2: Pt,
    mut rx: f64,
    mut ry: f64,
    rot_deg: f64,
    large_arc: bool,
    sweep: bool,
    out: &mut Vec<Pt>,
) {
    if ((p2.0 - p1.0).hypot(p2.1 - p1.1)) < 1e-6 || rx < 1e-6 || ry < 1e-6 {
        out.push(p2);
        return;
    }
    let phi = rot_deg.to_radians();
    let (cp, sp) = (phi.cos(), phi.sin());
    let dx2 = 0.5 * (p1.0 - p2.0);
    let dy2 = 0.5 * (p1.1 - p2.1);
    let x1p = cp * dx2 + sp * dy2;
    let y1p = -sp * dx2 + cp * dy2;

    let lam = (x1p * x1p) / (rx * rx) + (y1p * y1p) / (ry * ry);
    if lam > 1.0 {
        let s = lam.sqrt();
        rx *= s;
        ry *= s;
    }
    let rx2 = rx * rx;
    let ry2 = ry * ry;
    let num = (rx2 * ry2 - rx2 * y1p * y1p - ry2 * x1p * x1p).max(0.0);
    let den = (rx2 * y1p * y1p + ry2 * x1p * x1p).max(1e-12);
    let mut coef = (num / den).sqrt();
    if large_arc == sweep {
        coef = -coef;
    }
    let cxp = coef * (rx * y1p / ry);
    let cyp = coef * (-ry * x1p / rx);
    let cx = cp * cxp - sp * cyp + 0.5 * (p1.0 + p2.0);
    let cy = sp * cxp + cp * cyp + 0.5 * (p1.1 + p2.1);

    let angle = |ux: f64, uy: f64, vx: f64, vy: f64| -> f64 {
        let dot = ux * vx + uy * vy;
        let len = (ux * ux + uy * uy).sqrt() * (vx * vx + vy * vy).sqrt();
        let a = (dot / len.max(1e-12)).clamp(-1.0, 1.0).acos();
        if ux * vy - uy * vx < 0.0 { -a } else { a }
    };
    let t1 = angle(1.0, 0.0, (x1p - cxp) / rx, (y1p - cyp) / ry);
    let mut dt = angle((x1p - cxp) / rx, (y1p - cyp) / ry, (-x1p - cxp) / rx, (-y1p - cyp) / ry);
    if !sweep && dt > 0.0 {
        dt -= std::f64::consts::TAU;
    } else if sweep && dt < 0.0 {
        dt += std::f64::consts::TAU;
    }
    let steps = ((dt.abs().to_degrees() / 10.0).ceil() as usize).clamp(4, 36);
    for s in 1..=steps {
        let a = t1 + dt * (s as f64 / steps as f64);
        let (ca, sa) = (a.cos(), a.sin());
        let px = cp * (rx * ca) - sp * (ry * sa) + cx;
        let py = sp * (rx * ca) + cp * (ry * sa) + cy;
        out.push((px, py));
    }
}

fn parse_svg_transform(raw: &str) -> [f64; 6] {
    let mut m = [1.0, 0.0, 0.0, 1.0, 0.0, 0.0];
    let mul = |m1: [f64; 6], m2: [f64; 6]| -> [f64; 6] {
        [
            m1[0] * m2[0] + m1[2] * m2[1],
            m1[1] * m2[0] + m1[3] * m2[1],
            m1[0] * m2[2] + m1[2] * m2[3],
            m1[1] * m2[2] + m1[3] * m2[3],
            m1[0] * m2[4] + m1[2] * m2[5] + m1[4],
            m1[1] * m2[4] + m1[3] * m2[5] + m1[5],
        ]
    };
    let mut pos = 0;
    while let Some(op) = raw[pos..].find('(') {
        let fn_name = raw[pos..pos + op].trim().rsplit(|c: char| !c.is_ascii_alphabetic()).next().unwrap_or("");
        let start = pos + op + 1;
        let Some(cl) = raw[start..].find(')') else { break; };
        let args_s = &raw[start..start + cl];
        pos = start + cl + 1;
        let nums: Vec<f64> = args_s
            .split(|c: char| c.is_ascii_whitespace() || c == ',')
            .filter_map(|s| s.parse().ok())
            .collect();
        match fn_name {
            "matrix" if nums.len() >= 6 => m = mul(m, [nums[0], nums[1], nums[2], nums[3], nums[4], nums[5]]),
            "translate" if !nums.is_empty() => {
                let tx = nums[0];
                let ty = nums.get(1).copied().unwrap_or(0.0);
                m = mul(m, [1.0, 0.0, 0.0, 1.0, tx, ty]);
            }
            "scale" if !nums.is_empty() => {
                let sx = nums[0];
                let sy = nums.get(1).copied().unwrap_or(sx);
                m = mul(m, [sx, 0.0, 0.0, sy, 0.0, 0.0]);
            }
            "rotate" if !nums.is_empty() => {
                let ang = nums[0].to_radians();
                let (ca, sa) = (ang.cos(), ang.sin());
                if nums.len() >= 3 {
                    let (cx, cy) = (nums[1], nums[2]);
                    m = mul(m, [1.0, 0.0, 0.0, 1.0, cx, cy]);
                    m = mul(m, [ca, sa, -sa, ca, 0.0, 0.0]);
                    m = mul(m, [1.0, 0.0, 0.0, 1.0, -cx, -cy]);
                } else {
                    m = mul(m, [ca, sa, -sa, ca, 0.0, 0.0]);
                }
            }
            _ => {}
        }
    }
    m
}

fn apply_svg_mat(m: [f64; 6], p: Pt) -> Pt {
    (m[0] * p.0 + m[2] * p.1 + m[4], m[1] * p.0 + m[3] * p.1 + m[5])
}

pub fn import_svg_file(path: &Path, job_w: f64, job_h: f64) -> Result<Vec<Shape>, String> {
    let text = fs::read_to_string(path).map_err(|e| e.to_string())?;
    import_svg_str(&text, job_w, job_h)
}

pub fn import_svg_str(text: &str, job_w: f64, job_h: f64) -> Result<Vec<Shape>, String> {
    let mut shapes = Vec::new();
    let mut svg_h = 100.0f64;

    // Scan XML tags
    let mut pos = 0usize;
    while let Some(lt) = text[pos..].find('<') {
        let start = pos + lt + 1;
        let Some(gt_rel) = text[start..].find('>') else {
            break;
        };
        let tag_str = text[start..start + gt_rel].trim();
        pos = start + gt_rel + 1;
        if tag_str.starts_with('/') || tag_str.starts_with('!') || tag_str.starts_with('?') {
            continue;
        }
        let name_end = tag_str
            .find(|c: char| c.is_ascii_whitespace() || c == '/')
            .unwrap_or(tag_str.len());
        let tag_name = tag_str[..name_end].rsplit(':').next().unwrap_or("");
        let attrs = parse_attrs(&tag_str[name_end..]);
        let elem_mat = attrs
            .get("transform")
            .map(|t| parse_svg_transform(t))
            .unwrap_or([1.0, 0.0, 0.0, 1.0, 0.0, 0.0]);

        match tag_name {
            "svg" => {
                if let Some(vb) = attrs.get("viewBox") {
                    let nums: Vec<f64> = vb
                        .split(|c: char| c.is_ascii_whitespace() || c == ',')
                        .filter_map(|s| s.parse().ok())
                        .collect();
                    if nums.len() >= 4 && nums[3] > 0.0 {
                        svg_h = nums[3];
                        continue;
                    }
                }
                if let Some(h) = attrs.get("height") {
                    let parsed = parse_svg_len(h);
                    if parsed > 0.0 {
                        svg_h = parsed;
                    }
                }
            }
            "rect" => {
                let x = attrs.get("x").map(|s| s.parse().unwrap_or(0.0)).unwrap_or(0.0);
                let y = attrs.get("y").map(|s| s.parse().unwrap_or(0.0)).unwrap_or(0.0);
                let w = attrs.get("width").map(|s| s.parse().unwrap_or(0.0)).unwrap_or(0.0);
                let h = attrs.get("height").map(|s| s.parse().unwrap_or(0.0)).unwrap_or(0.0);
                let rx = attrs.get("rx").map(|s| s.parse().unwrap_or(0.0)).unwrap_or(0.0);
                if w > 0.0 && h > 0.0 {
                    shapes.push(Shape {
                        id: new_id("svg"),
                        name: attrs.get("id").cloned().unwrap_or_else(|| "SVG Rect".into()),
                        kind: "rect".into(),
                        x: x + 0.5 * w,
                        y: svg_h - (y + 0.5 * h),
                        width: w,
                        height: h,
                        corner_radius: rx,
                        closed: true,
                        layer: "SVG".into(),
                        ..Shape::default()
                    });
                }
            }
            "circle" => {
                let cx = attrs.get("cx").map(|s| s.parse().unwrap_or(0.0)).unwrap_or(0.0);
                let cy = attrs.get("cy").map(|s| s.parse().unwrap_or(0.0)).unwrap_or(0.0);
                let r = attrs.get("r").map(|s| s.parse().unwrap_or(0.0)).unwrap_or(0.0);
                if r > 0.0 {
                    shapes.push(Shape {
                        id: new_id("svg"),
                        name: attrs.get("id").cloned().unwrap_or_else(|| "SVG Circle".into()),
                        kind: "circle".into(),
                        x: cx,
                        y: svg_h - cy,
                        width: 2.0 * r,
                        height: 2.0 * r,
                        closed: true,
                        layer: "SVG".into(),
                        ..Shape::default()
                    });
                }
            }
            "ellipse" => {
                let cx = attrs.get("cx").map(|s| s.parse().unwrap_or(0.0)).unwrap_or(0.0);
                let cy = attrs.get("cy").map(|s| s.parse().unwrap_or(0.0)).unwrap_or(0.0);
                let rx = attrs.get("rx").map(|s| s.parse().unwrap_or(0.0)).unwrap_or(0.0);
                let ry = attrs.get("ry").map(|s| s.parse().unwrap_or(0.0)).unwrap_or(0.0);
                if rx > 0.0 && ry > 0.0 {
                    shapes.push(Shape {
                        id: new_id("svg"),
                        name: attrs.get("id").cloned().unwrap_or_else(|| "SVG Ellipse".into()),
                        kind: "ellipse".into(),
                        x: cx,
                        y: svg_h - cy,
                        width: 2.0 * rx,
                        height: 2.0 * ry,
                        closed: true,
                        layer: "SVG".into(),
                        ..Shape::default()
                    });
                }
            }
            "path" => {
                if let Some(d) = attrs.get("d") {
                    let base_name = attrs
                        .get("aria-label")
                        .or_else(|| attrs.get("id"))
                        .cloned()
                        .unwrap_or_else(|| "SVG Path".into());
                    let subpaths = parse_svg_path_d(d);
                    let multi = subpaths.len() > 1;
                    for (si, (pts, closed)) in subpaths.into_iter().enumerate() {
                        if pts.len() >= 2 {
                            let flipped: Vec<Pt> = pts
                                .into_iter()
                                .map(|p| {
                                    let tp = apply_svg_mat(elem_mat, p);
                                    (tp.0, svg_h - tp.1)
                                })
                                .collect();
                            let name = if multi {
                                format!("{base_name} #{}", si + 1)
                            } else {
                                base_name.clone()
                            };
                            shapes.push(make_polyline_shape(
                                new_id("svg"),
                                name,
                                vec![flipped],
                                closed,
                                "SVG".into(),
                            ));
                        }
                    }
                }
            }
            "polygon" | "polyline" => {
                if let Some(pstr) = attrs.get("points") {
                    let nums: Vec<f64> = pstr
                        .split(|c: char| c.is_ascii_whitespace() || c == ',')
                        .filter_map(|s| s.parse::<f64>().ok())
                        .collect();
                    let mut pts = Vec::new();
                    for chunk in nums.chunks_exact(2) {
                        pts.push((chunk[0], svg_h - chunk[1]));
                    }
                    if pts.len() >= 2 {
                        let closed = tag_name == "polygon";
                        if closed {
                            pts.push(pts[0]);
                        }
                        shapes.push(make_polyline_shape(
                            new_id("svg"),
                            attrs.get("id").cloned().unwrap_or_else(|| "SVG Poly".into()),
                            vec![pts],
                            closed,
                            "SVG".into(),
                        ));
                    }
                }
            }
            "text" => {
                // Extract inner text content (stripping nested <tspan> tags) until </text>
                if !tag_str.ends_with('/') {
                    if let Some(end_rel) = text[pos..].find("</text>") {
                        let raw_inner = &text[pos..pos + end_rel];
                        pos = pos + end_rel + "</text>".len();
                        let mut plain = String::new();
                        let mut in_tag = false;
                        for ch in raw_inner.chars() {
                            if ch == '<' {
                                in_tag = true;
                            } else if ch == '>' {
                                in_tag = false;
                            } else if !in_tag {
                                plain.push(ch);
                            }
                        }
                        let decoded = plain
                            .replace("&amp;", "&")
                            .replace("&lt;", "<")
                            .replace("&gt;", ">")
                            .replace("&quot;", "\"")
                            .replace("&apos;", "'");
                        let content = decoded.trim();
                        if !content.is_empty() {
                            let x = attrs.get("x").map(|s| parse_svg_len(s)).unwrap_or(0.0);
                            let y = attrs.get("y").map(|s| parse_svg_len(s)).unwrap_or(0.0);
                            let mut font_sz = attrs
                                .get("font-size")
                                .map(|s| parse_svg_len(s))
                                .unwrap_or(0.0);
                            if font_sz <= 0.0 {
                                if let Some(style) = attrs.get("style") {
                                    for decl in style.split(';') {
                                        if let Some((k, v)) = decl.split_once(':') {
                                            if k.trim().eq_ignore_ascii_case("font-size") {
                                                font_sz = parse_svg_len(v.trim());
                                            }
                                        }
                                    }
                                }
                            }
                            if font_sz <= 0.5 {
                                font_sz = 16.0;
                            }
                            let est_w = (content.chars().count() as f64) * font_sz * 0.72;
                            let anchor = attrs.get("text-anchor").map(|s| s.as_str()).unwrap_or("start");
                            let cx = match anchor {
                                "middle" => x,
                                "end" => x - 0.5 * est_w,
                                _ => x + 0.5 * est_w,
                            };
                            let cy = svg_h - y + 0.35 * font_sz;
                            shapes.push(Shape {
                                id: new_id("svg"),
                                name: attrs
                                    .get("id")
                                    .cloned()
                                    .unwrap_or_else(|| format!("SVG Text ({content})")),
                                kind: "text".into(),
                                x: cx,
                                y: cy,
                                width: est_w.max(4.0),
                                height: font_sz,
                                text: content.to_string(),
                                font_size_mm: font_sz,
                                closed: true,
                                layer: "SVG".into(),
                                ..Shape::default()
                            });
                        }
                    }
                }
            }
            _ => {}
        }
    }

    fit_and_center_shapes(&mut shapes, job_w, job_h);
    Ok(shapes)
}

// ---------------------------------------------------------------------------
// DXF Importer (R12 & R14: LINE, ARC, CIRCLE, ELLIPSE, LWPOLYLINE+bulge, POLYLINE/VERTEX, SPLINE)
// ---------------------------------------------------------------------------

fn tessellate_bulge_segment(p0: Pt, p1: Pt, bulge: f64, out: &mut Vec<Pt>) {
    if bulge.abs() < 1e-6 {
        out.push(p1);
        return;
    }
    let dx = p1.0 - p0.0;
    let dy = p1.1 - p0.1;
    let chord = dx.hypot(dy);
    if chord < 1e-7 {
        out.push(p1);
        return;
    }
    let theta = 4.0 * bulge.atan();
    let half_t = 0.5 * theta;
    let sin_ht = half_t.sin();
    if sin_ht.abs() < 1e-7 {
        out.push(p1);
        return;
    }
    let r = (0.5 * chord) / sin_ht.abs();
    let sagitta_offset = (0.5 * chord) / half_t.tan();
    let mx = 0.5 * (p0.0 + p1.0);
    let my = 0.5 * (p0.1 + p1.1);
    let nx = -dy / chord;
    let ny = dx / chord;
    let cx = mx + nx * sagitta_offset;
    let cy = my + ny * sagitta_offset;
    let a0 = (p0.1 - cy).atan2(p0.0 - cx);
    let steps = ((theta.abs().to_degrees() / 8.0).ceil() as usize).clamp(4, 48);
    for s in 1..=steps {
        let a = a0 + theta * (s as f64 / steps as f64);
        out.push((cx + r * a.cos(), cy + r * a.sin()));
    }
}

fn build_bulge_polyline(verts: &[(f64, f64, f64)], closed: bool) -> Vec<Pt> {
    if verts.len() < 2 {
        return Vec::new();
    }
    let mut pts = Vec::with_capacity(verts.len() * 4);
    pts.push((verts[0].0, verts[0].1));
    let n = verts.len();
    let seg_count = if closed { n } else { n - 1 };
    for i in 0..seg_count {
        let a = verts[i];
        let b = verts[(i + 1) % n];
        tessellate_bulge_segment((a.0, a.1), (b.0, b.1), a.2, &mut pts);
    }
    pts
}

fn eval_bspline(ctrl: &[Pt], knots: &[f64], degree: usize) -> Vec<Pt> {
    let n = ctrl.len();
    if n < 2 {
        return ctrl.to_vec();
    }
    let p = degree.clamp(1, n - 1);
    // Build clamped uniform knot vector if DXF knots are missing or mismatched
    let k: Vec<f64> = if knots.len() == n + p + 1 {
        knots.to_vec()
    } else {
        let m = n + p + 1;
        let mut kv = Vec::with_capacity(m);
        for i in 0..m {
            if i <= p {
                kv.push(0.0);
            } else if i >= m - p - 1 {
                kv.push(1.0);
            } else {
                kv.push((i - p) as f64 / (n - p) as f64);
            }
        }
        kv
    };
    let t_min = k[p];
    let t_max = k[n];
    if (t_max - t_min).abs() < 1e-12 {
        return ctrl.to_vec();
    }
    let samples = (n * 8).clamp(24, 240);
    let mut out = Vec::with_capacity(samples + 1);
    for s in 0..=samples {
        let mut t = t_min + (t_max - t_min) * (s as f64 / samples as f64);
        if s == samples {
            t = t_max - 1e-9 * (t_max - t_min);
        }
        // Find knot span
        let mut span = p;
        for i in p..n {
            if t >= k[i] && t < k[i + 1] {
                span = i;
                break;
            }
        }
        // De Boor's algorithm
        let mut d: Vec<Pt> = (0..=p).map(|j| ctrl[(span + j - p).min(n - 1)]).collect();
        for r in 1..=p {
            for j in (r..=p).rev() {
                let left = k[span + j - p];
                let right = k[span + 1 + j - r];
                let denom = right - left;
                let alpha = if denom.abs() > 1e-12 { (t - left) / denom } else { 0.0 };
                d[j] = (
                    (1.0 - alpha) * d[j - 1].0 + alpha * d[j].0,
                    (1.0 - alpha) * d[j - 1].1 + alpha * d[j].1,
                );
            }
        }
        out.push(d[p]);
    }
    out
}

/// Stitch loose DXF LINE/ARC segments on the same layer into individual connected sub-paths (open or closed).
fn stitch_open_segments(segs: Vec<Vec<Pt>>, tol: f64) -> Vec<(Vec<Pt>, bool)> {
    let mut used = vec![false; segs.len()];
    let mut chains: Vec<(Vec<Pt>, bool)> = Vec::new();
    let d2 = |a: Pt, b: Pt| ((a.0 - b.0).powi(2) + (a.1 - b.1).powi(2)).sqrt();

    for start in 0..segs.len() {
        if used[start] || segs[start].len() < 2 {
            continue;
        }
        used[start] = true;
        let mut chain = segs[start].clone();
        loop {
            let mut grew = false;
            let tail = *chain.last().unwrap();
            let head = chain[0];
            for i in 0..segs.len() {
                if used[i] || segs[i].len() < 2 {
                    continue;
                }
                let s_head = segs[i][0];
                let s_tail = *segs[i].last().unwrap();
                if d2(tail, s_head) <= tol {
                    used[i] = true;
                    chain.extend_from_slice(&segs[i][1..]);
                    grew = true;
                    break;
                } else if d2(tail, s_tail) <= tol {
                    used[i] = true;
                    let mut rev = segs[i].clone();
                    rev.reverse();
                    chain.extend_from_slice(&rev[1..]);
                    grew = true;
                    break;
                } else if d2(head, s_tail) <= tol {
                    used[i] = true;
                    let mut pref = segs[i][..segs[i].len() - 1].to_vec();
                    pref.extend(chain);
                    chain = pref;
                    grew = true;
                    break;
                } else if d2(head, s_head) <= tol {
                    used[i] = true;
                    let mut pref = segs[i].clone();
                    pref.reverse();
                    pref.pop();
                    pref.extend(chain);
                    chain = pref;
                    grew = true;
                    break;
                }
            }
            if !grew {
                break;
            }
        }
        let closed = chain.len() >= 4 && d2(chain[0], *chain.last().unwrap()) <= tol;
        if closed {
            let first = chain[0];
            *chain.last_mut().unwrap() = first;
        }
        chains.push((chain, closed));
    }
    chains
}

pub fn import_dxf_file(path: &Path, job_w: f64, job_h: f64) -> Result<Vec<Shape>, String> {
    let text = fs::read_to_string(path).map_err(|e| e.to_string())?;
    let lines: Vec<&str> = text.lines().map(|l| l.trim()).collect();
    let mut pairs: Vec<(i32, &str)> = Vec::new();
    let mut i = 0;
    while i + 1 < lines.len() {
        if let Ok(code) = lines[i].parse::<i32>() {
            pairs.push((code, lines[i + 1]));
        }
        i += 2;
    }

    let stem = path.file_stem().and_then(|s| s.to_str()).unwrap_or("DXF");
    let mut shapes = Vec::new();
    // Loose LINE/ARC segments per layer are stitched into individual connected sub-paths
    let mut loose_order: Vec<String> = Vec::new();
    let mut loose_by_layer: HashMap<String, Vec<Vec<Pt>>> = HashMap::new();
    let mut push_loose = |layer: String, pts: Vec<Pt>| {
        if !loose_by_layer.contains_key(&layer) {
            loose_order.push(layer.clone());
        }
        loose_by_layer.entry(layer).or_default().push(pts);
    };

    // Track R12/R14 POLYLINE -> VERTEX -> SEQEND state
    let mut in_polyline = false;
    let mut poly_layer = "DXF".to_string();
    let mut poly_closed = false;
    let mut poly_verts: Vec<(f64, f64, f64)> = Vec::new();

    let mut in_entities = false;
    let mut idx = 0;
    while idx < pairs.len() {
        let (code, val) = pairs[idx];
        if code == 2 && val == "ENTITIES" {
            in_entities = true;
            idx += 1;
            continue;
        }
        if code == 0 && val == "ENDSEC" && in_entities {
            break;
        }
        if !in_entities || code != 0 {
            idx += 1;
            continue;
        }
        let etype = val;
        idx += 1;

        let mut layer = "DXF".to_string();
        let (mut x0, mut y0, mut x1, mut y1, mut r) = (0.0, 0.0, 0.0, 0.0, 0.0);
        let (mut a0, mut a1): (f64, f64) = (0.0, 360.0);
        let (mut p41, mut p42): (f64, f64) = (0.0, std::f64::consts::TAU);
        let mut flags = 0i32;
        let mut degree = 3usize;
        let mut bulge_cur = 0.0f64;

        // Per-vertex paired LWPOLYLINE (x, y, bulge) and SPLINE buffers
        let mut lw_verts: Vec<(f64, f64, f64)> = Vec::new();
        let mut spline_ctrl: Vec<Pt> = Vec::new();
        let mut spline_fit: Vec<Pt> = Vec::new();
        let mut spline_knots: Vec<f64> = Vec::new();
        let mut pending_x: Option<f64> = None;
        let mut pending_fit_x: Option<f64> = None;

        while idx < pairs.len() && pairs[idx].0 != 0 {
            let (c, v) = pairs[idx];
            match c {
                8 => layer = v.to_string(),
                10 => {
                    let f = v.parse().unwrap_or(0.0);
                    x0 = f;
                    pending_x = Some(f);
                }
                20 => {
                    let f = v.parse().unwrap_or(0.0);
                    y0 = f;
                    if let Some(px) = pending_x.take() {
                        lw_verts.push((px, f, 0.0));
                        spline_ctrl.push((px, f));
                    }
                }
                11 => {
                    let f = v.parse().unwrap_or(0.0);
                    x1 = f;
                    pending_fit_x = Some(f);
                }
                21 => {
                    let f = v.parse().unwrap_or(0.0);
                    y1 = f;
                    if let Some(fx) = pending_fit_x.take() {
                        spline_fit.push((fx, f));
                    }
                }
                40 => {
                    let f = v.parse().unwrap_or(0.0);
                    r = f;
                    spline_knots.push(f);
                }
                41 => p41 = v.parse().unwrap_or(0.0),
                42 => {
                    let f = v.parse().unwrap_or(0.0);
                    p42 = f;
                    bulge_cur = f;
                    if let Some(last) = lw_verts.last_mut() {
                        last.2 = f;
                    }
                }
                50 => a0 = v.parse().unwrap_or(0.0),
                51 => a1 = v.parse().unwrap_or(360.0),
                70 => flags = v.parse().unwrap_or(0),
                71 => degree = v.parse().unwrap_or(3),
                _ => {}
            }
            idx += 1;
        }

        match etype {
            "POLYLINE" => {
                in_polyline = true;
                poly_layer = layer;
                poly_closed = (flags & 1) != 0;
                poly_verts.clear();
            }
            "VERTEX" if in_polyline => {
                poly_verts.push((x0, y0, bulge_cur));
            }
            "SEQEND" if in_polyline => {
                in_polyline = false;
                let pts = build_bulge_polyline(&poly_verts, poly_closed);
                if pts.len() >= 2 {
                    shapes.push(make_polyline_shape(
                        new_id("dxf"),
                        format!("{stem} Path {}", shapes.len() + 1),
                        vec![pts],
                        poly_closed,
                        poly_layer.clone(),
                    ));
                }
                poly_verts.clear();
            }
            "LINE" => {
                push_loose(layer, vec![(x0, y0), (x1, y1)]);
            }
            "CIRCLE" if r > 0.0 => {
                shapes.push(Shape {
                    id: new_id("dxf"),
                    name: format!("{stem} Circle {}", shapes.len() + 1),
                    kind: "circle".into(),
                    x: x0,
                    y: y0,
                    width: 2.0 * r,
                    height: 2.0 * r,
                    closed: true,
                    layer,
                    ..Shape::default()
                });
            }
            "ELLIPSE" => {
                let maj_len = x1.hypot(y1);
                if maj_len > 1e-5 && r > 1e-5 {
                    let min_len = maj_len * r;
                    let ang_maj = y1.atan2(x1);
                    let (ca, sa) = (ang_maj.cos(), ang_maj.sin());
                    let mut sweep = p42 - p41;
                    if sweep <= 1e-6 {
                        sweep += std::f64::consts::TAU;
                    }
                    let closed = (sweep - std::f64::consts::TAU).abs() < 1e-3;
                    let steps = ((sweep.to_degrees() / 7.5).ceil() as usize).clamp(16, 64);
                    let mut pts = Vec::with_capacity(steps + 1);
                    for s in 0..=steps {
                        let t = p41 + sweep * (s as f64 / steps as f64);
                        let lx = maj_len * t.cos();
                        let ly = min_len * t.sin();
                        pts.push((x0 + lx * ca - ly * sa, y0 + lx * sa + ly * ca));
                    }
                    shapes.push(make_polyline_shape(
                        new_id("dxf"),
                        format!("{stem} Ellipse {}", shapes.len() + 1),
                        vec![pts],
                        closed,
                        layer,
                    ));
                }
            }
            "ARC" if r > 0.0 => {
                let mut sweep = a1 - a0;
                if sweep <= 0.0 {
                    sweep += 360.0;
                }
                let steps = ((sweep / 8.0).ceil() as usize).clamp(8, 64);
                let mut pts = Vec::with_capacity(steps + 1);
                for s in 0..=steps {
                    let ang = (a0 + sweep * (s as f64 / steps as f64)).to_radians();
                    pts.push((x0 + r * ang.cos(), y0 + r * ang.sin()));
                }
                push_loose(layer, pts);
            }
            "LWPOLYLINE" if lw_verts.len() >= 2 => {
                let closed = (flags & 1) != 0;
                let pts = build_bulge_polyline(&lw_verts, closed);
                if pts.len() >= 2 {
                    shapes.push(make_polyline_shape(
                        new_id("dxf"),
                        format!("{stem} Polyline {}", shapes.len() + 1),
                        vec![pts],
                        closed,
                        layer,
                    ));
                }
            }
            "SPLINE" => {
                let closed = (flags & 1) != 0;
                let pts = if spline_ctrl.len() >= 2 {
                    eval_bspline(&spline_ctrl, &spline_knots, degree)
                } else {
                    spline_fit
                };
                if pts.len() >= 2 {
                    shapes.push(make_polyline_shape(
                        new_id("dxf"),
                        format!("{stem} Spline {}", shapes.len() + 1),
                        vec![pts],
                        closed,
                        layer,
                    ));
                }
            }
            _ => {}
        }
    }

    // Stitch loose LINE/ARC segments per layer into independent selectable sub-paths
    for layer in loose_order {
        if let Some(segs) = loose_by_layer.remove(&layer) {
            for (chain, closed) in stitch_open_segments(segs, 0.05) {
                if chain.len() >= 2 {
                    shapes.push(make_polyline_shape(
                        new_id("dxf"),
                        format!("{stem} ({layer}) #{}", shapes.len() + 1),
                        vec![chain],
                        closed,
                        layer.clone(),
                    ));
                }
            }
        }
    }

    fit_and_center_shapes(&mut shapes, job_w, job_h);
    Ok(shapes)
}
