//! 2D geometry utilities, vector text rendering, and 2D/2.5D/3D CAM toolpath generation.

use rayon::prelude::*;
use std::f64::consts::PI;

use crate::mesh3d::MeshDropCutter;
use crate::models::{JobSetup, Model3D, MoveSegment, ProjectState, Shape, ToolBit, Toolpath};

pub type Pt = (f64, f64);

pub fn dist(a: Pt, b: Pt) -> f64 {
    ((b.0 - a.0).powi(2) + (b.1 - a.1).powi(2)).sqrt()
}

pub fn polyline_length(pts: &[Pt]) -> f64 {
    pts.windows(2).map(|w| dist(w[0], w[1])).sum()
}

pub fn signed_area(pts: &[Pt]) -> f64 {
    if pts.len() < 3 {
        return 0.0;
    }
    let mut area = 0.0;
    let n = pts.len();
    for i in 0..n {
        let (x0, y0) = pts[i];
        let (x1, y1) = pts[(i + 1) % n];
        area += x0 * y1 - x1 * y0;
    }
    0.5 * area
}

pub fn strip_duplicate_end(pts: &[Pt]) -> Vec<Pt> {
    let mut out = pts.to_vec();
    while out.len() >= 2 && dist(out[0], *out.last().unwrap()) < 1e-6 {
        out.pop();
    }
    out
}

pub fn close_loop(pts: &[Pt]) -> Vec<Pt> {
    let mut out = strip_duplicate_end(pts);
    if out.len() >= 2 {
        out.push(out[0]);
    }
    out
}

pub fn ensure_ccw(pts: &[Pt]) -> Vec<Pt> {
    let mut clean = strip_duplicate_end(pts);
    if signed_area(&clean) < 0.0 {
        clean.reverse();
    }
    clean
}

pub fn rotate_point(p: Pt, center: Pt, deg: f64) -> Pt {
    if deg.abs() < 1e-9 {
        return p;
    }
    let rad = deg.to_radians();
    let (c, s) = (rad.cos(), rad.sin());
    let dx = p.0 - center.0;
    let dy = p.1 - center.1;
    (center.0 + dx * c - dy * s, center.1 + dx * s + dy * c)
}

pub fn point_in_polygon(p: Pt, poly: &[Pt]) -> bool {
    let clean = strip_duplicate_end(poly);
    let n = clean.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let (xi, yi) = clean[i];
        let (xj, yj) = clean[j];
        let intersect = ((yi > p.1) != (yj > p.1))
            && (p.0 < (xj - xi) * (p.1 - yi) / (yj - yi + 1e-18) + xi);
        if intersect {
            inside = !inside;
        }
        j = i;
    }
    inside
}

pub fn point_to_segment_dist(p: Pt, a: Pt, b: Pt) -> f64 {
    let vx = b.0 - a.0;
    let vy = b.1 - a.1;
    let l2 = vx * vx + vy * vy;
    if l2 < 1e-12 {
        return dist(p, a);
    }
    let t = (((p.0 - a.0) * vx + (p.1 - a.1) * vy) / l2).clamp(0.0, 1.0);
    dist(p, (a.0 + t * vx, a.1 + t * vy))
}

pub fn point_to_polygon_dist(p: Pt, poly: &[Pt]) -> f64 {
    let clean = strip_duplicate_end(poly);
    if clean.len() < 2 {
        return f64::INFINITY;
    }
    let mut best = f64::INFINITY;
    for i in 0..clean.len() {
        let a = clean[i];
        let b = clean[(i + 1) % clean.len()];
        best = best.min(point_to_segment_dist(p, a, b));
    }
    best
}

// ---------------------------------------------------------------------------
// Exact 2D Polygon Signed Distance Field + Marching Squares Iso-Contours
// (Self-intersection-free inward offsetting, full pocket coverage, and 2.5D Carve)
// ---------------------------------------------------------------------------

struct PolySDF2D {
    x0: f64,
    y0: f64,
    dx: f64,
    dy: f64,
    nx: usize,
    ny: usize,
    vals: Vec<f64>, // > 0 inside polygon, < 0 outside
    pub max_dist: f64,
}

impl PolySDF2D {
    fn build(poly: &[Pt], target_cell_mm: f64) -> Option<Self> {
        Self::build_with_holes(poly, &[], target_cell_mm)
    }

    /// Build an exact 2D Signed Distance Field for an outer boundary polygon with optional inner hole polygons.
    /// Positive inside `(outer \ union(holes))`, negative outside `outer` OR inside any hole.
    fn build_with_holes(outer: &[Pt], holes: &[Vec<Pt>], target_cell_mm: f64) -> Option<Self> {
        let ccw = ensure_ccw(outer);
        if ccw.len() < 3 {
            return None;
        }
        let clean_holes: Vec<Vec<Pt>> = holes
            .iter()
            .map(|h| ensure_ccw(h))
            .filter(|h| h.len() >= 3)
            .collect();

        let (mut min_x, mut max_x) = (f64::INFINITY, f64::NEG_INFINITY);
        let (mut min_y, mut max_y) = (f64::INFINITY, f64::NEG_INFINITY);
        for &(x, y) in &ccw {
            min_x = min_x.min(x);
            max_x = max_x.max(x);
            min_y = min_y.min(y);
            max_y = max_y.max(y);
        }
        let w = max_x - min_x;
        let h = max_y - min_y;
        if w < 1e-3 || h < 1e-3 {
            return None;
        }

        let cell = target_cell_mm.max(w.max(h) / 180.0).clamp(0.12, 1.5);
        let pad = cell * 2.0;
        let x0 = min_x - pad;
        let y0 = min_y - pad;
        let span_x = w + 2.0 * pad;
        let span_y = h + 2.0 * pad;
        let nx = ((span_x / cell).ceil() as usize).clamp(16, 200);
        let ny = ((span_y / cell).ceil() as usize).clamp(16, 200);
        let dx = span_x / (nx - 1) as f64;
        let dy = span_y / (ny - 1) as f64;

        let vals: Vec<f64> = (0..(nx * ny))
            .into_par_iter()
            .map(|idx| {
                let iy = idx / nx;
                let ix = idx % nx;
                let p = (x0 + ix as f64 * dx, y0 + iy as f64 * dy);
                let mut d = point_to_polygon_dist(p, &ccw);
                for hole in &clean_holes {
                    d = d.min(point_to_polygon_dist(p, hole));
                }
                let inside_outer = point_in_polygon(p, &ccw);
                let inside_hole = inside_outer && clean_holes.iter().any(|hole| point_in_polygon(p, hole));
                if inside_outer && !inside_hole {
                    d
                } else {
                    -d
                }
            })
            .collect();

        let max_dist = vals.iter().copied().fold(0.0f64, f64::max);
        Some(Self {
            x0,
            y0,
            dx,
            dy,
            nx,
            ny,
            vals,
            max_dist,
        })
    }

    fn val(&self, ix: usize, iy: usize) -> f64 {
        self.vals[iy * self.nx + ix]
    }

    fn sample(&self, x: f64, y: f64) -> f64 {
        let fx = (x - self.x0) / self.dx;
        let fy = (y - self.y0) / self.dy;
        if fx < 0.0 || fy < 0.0 || fx >= (self.nx - 1) as f64 || fy >= (self.ny - 1) as f64 {
            return -1.0;
        }
        let ix = fx.floor() as usize;
        let iy = fy.floor() as usize;
        let tx = fx - ix as f64;
        let ty = fy - iy as f64;
        let v00 = self.val(ix, iy);
        let v10 = self.val(ix + 1, iy);
        let v01 = self.val(ix, iy + 1);
        let v11 = self.val(ix + 1, iy + 1);
        (v00 * (1.0 - tx) + v10 * tx) * (1.0 - ty) + (v01 * (1.0 - tx) + v11 * tx) * ty
    }

    /// Extract clean, non-self-intersecting iso-contours where SDF == `level` (> 0).
    fn extract_iso_contours(&self, level: f64) -> Vec<Vec<Pt>> {
        if level >= self.max_dist - 1e-4 {
            return Vec::new();
        }
        let mut segs: Vec<(Pt, Pt)> = Vec::new();

        for iy in 0..(self.ny - 1) {
            let py0 = self.y0 + iy as f64 * self.dy;
            let py1 = py0 + self.dy;
            for ix in 0..(self.nx - 1) {
                let px0 = self.x0 + ix as f64 * self.dx;
                let px1 = px0 + self.dx;

                let v0 = self.val(ix, iy) - level;         // BL
                let v1 = self.val(ix + 1, iy) - level;     // BR
                let v2 = self.val(ix + 1, iy + 1) - level; // TR
                let v3 = self.val(ix, iy + 1) - level;     // TL

                let mut mask = 0u8;
                if v0 >= 0.0 { mask |= 1; }
                if v1 >= 0.0 { mask |= 2; }
                if v2 >= 0.0 { mask |= 4; }
                if v3 >= 0.0 { mask |= 8; }
                if mask == 0 || mask == 15 {
                    continue;
                }

                let interp = |a: Pt, b: Pt, va: f64, vb: f64| -> Pt {
                    let denom = va - vb;
                    let t = if denom.abs() > 1e-12 { (va / denom).clamp(0.0, 1.0) } else { 0.5 };
                    (a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1))
                };

                let e_bot = interp((px0, py0), (px1, py0), v0, v1);
                let e_right = interp((px1, py0), (px1, py1), v1, v2);
                let e_top = interp((px1, py1), (px0, py1), v2, v3);
                let e_left = interp((px0, py1), (px0, py0), v3, v0);

                match mask {
                    1 | 14 => segs.push((e_left, e_bot)),
                    2 | 13 => segs.push((e_bot, e_right)),
                    3 | 12 => segs.push((e_left, e_right)),
                    4 | 11 => segs.push((e_right, e_top)),
                    5 => {
                        let center = 0.25 * (v0 + v1 + v2 + v3);
                        if center >= 0.0 {
                            segs.push((e_left, e_top));
                            segs.push((e_bot, e_right));
                        } else {
                            segs.push((e_left, e_bot));
                            segs.push((e_right, e_top));
                        }
                    }
                    6 | 9 => segs.push((e_bot, e_top)),
                    7 | 8 => segs.push((e_left, e_top)),
                    10 => {
                        let center = 0.25 * (v0 + v1 + v2 + v3);
                        if center >= 0.0 {
                            segs.push((e_left, e_bot));
                            segs.push((e_right, e_top));
                        } else {
                            segs.push((e_left, e_top));
                            segs.push((e_bot, e_right));
                        }
                    }
                    _ => {}
                }
            }
        }

        let chained = chain_segments(&segs, (self.dx.min(self.dy) * 0.35).max(0.02));
        let simp_tol = (self.dx.min(self.dy) * 0.20).clamp(0.02, 0.12);
        let mut out = Vec::new();
        for mut loop_pts in chained {
            if loop_pts.len() < 4 {
                continue;
            }
            let closed = dist(loop_pts[0], *loop_pts.last().unwrap()) < self.dx.max(self.dy) * 1.5;
            if closed {
                loop_pts = strip_duplicate_end(&loop_pts);
                if loop_pts.len() >= 3 {
                    let simp = simplify_2d_polyline(&close_loop(&loop_pts), simp_tol);
                    if simp.len() >= 4 && signed_area(&strip_duplicate_end(&simp)).abs() > 0.05 {
                        out.push(close_loop(&ensure_ccw(&simp)));
                    }
                }
            }
        }
        out
    }

    /// Extract interior medial-axis / ridge spine polylines for points with SDF >= `min_d`.
    /// Used both to eliminate any narrow uncut center core in pockets AND for true 2.5D V-carve corner ramps.
    fn extract_medial_spines(&self, min_d: f64) -> Vec<Vec<Pt>> {
        let mut ridge_pts: Vec<Pt> = Vec::new();
        for iy in 1..(self.ny - 1) {
            for ix in 1..(self.nx - 1) {
                let c = self.val(ix, iy);
                if c < min_d {
                    continue;
                }
                let l = self.val(ix - 1, iy);
                let r = self.val(ix + 1, iy);
                let d = self.val(ix, iy - 1);
                let u = self.val(ix, iy + 1);
                let is_x_ridge = c >= l && c >= r && (c > l || c > r);
                let is_y_ridge = c >= d && c >= u && (c > d || c > u);
                if is_x_ridge || is_y_ridge {
                    ridge_pts.push((self.x0 + ix as f64 * self.dx, self.y0 + iy as f64 * self.dy));
                }
            }
        }
        if ridge_pts.is_empty() {
            return Vec::new();
        }
        let max_link = self.dx.hypot(self.dy) * 1.65;
        let mut used = vec![false; ridge_pts.len()];
        let mut chains: Vec<Vec<Pt>> = Vec::new();
        for start in 0..ridge_pts.len() {
            if used[start] {
                continue;
            }
            used[start] = true;
            let mut chain = vec![ridge_pts[start]];
            // Grow forward
            loop {
                let last = *chain.last().unwrap();
                let mut best_i = None;
                let mut best_d = max_link;
                for (i, &p) in ridge_pts.iter().enumerate() {
                    if !used[i] {
                        let dd = dist(last, p);
                        if dd <= best_d {
                            best_d = dd;
                            best_i = Some(i);
                        }
                    }
                }
                if let Some(ni) = best_i {
                    used[ni] = true;
                    chain.push(ridge_pts[ni]);
                } else {
                    break;
                }
            }
            if chain.len() >= 2 {
                chains.push(simplify_2d_polyline(&chain, (self.dx.min(self.dy) * 0.35).max(0.05)));
            }
        }
        chains
    }
}

fn chain_segments(segs: &[(Pt, Pt)], tol: f64) -> Vec<Vec<Pt>> {
    if segs.is_empty() {
        return Vec::new();
    }
    let mut used = vec![false; segs.len()];
    let mut chains = Vec::new();
    for start in 0..segs.len() {
        if used[start] {
            continue;
        }
        used[start] = true;
        let mut chain = vec![segs[start].0, segs[start].1];
        loop {
            let mut extended = false;
            let tail = *chain.last().unwrap();
            let head = chain[0];
            for i in 0..segs.len() {
                if used[i] {
                    continue;
                }
                let (a, b) = segs[i];
                if dist(tail, a) <= tol {
                    used[i] = true;
                    chain.push(b);
                    extended = true;
                    break;
                } else if dist(tail, b) <= tol {
                    used[i] = true;
                    chain.push(a);
                    extended = true;
                    break;
                } else if dist(head, b) <= tol {
                    used[i] = true;
                    chain.insert(0, a);
                    extended = true;
                    break;
                } else if dist(head, a) <= tol {
                    used[i] = true;
                    chain.insert(0, b);
                    extended = true;
                    break;
                }
            }
            if !extended {
                break;
            }
        }
        chains.push(chain);
    }
    chains
}

fn simplify_2d_polyline(pts: &[Pt], tol: f64) -> Vec<Pt> {
    if pts.len() <= 2 {
        return pts.to_vec();
    }
    let mut keep = vec![false; pts.len()];
    keep[0] = true;
    keep[pts.len() - 1] = true;
    let mut stack = vec![(0usize, pts.len() - 1)];
    while let Some((s, e)) = stack.pop() {
        if e <= s + 1 {
            continue;
        }
        let a = pts[s];
        let b = pts[e];
        let mut max_d = 0.0;
        let mut max_i = s;
        for i in (s + 1)..e {
            let d = point_to_segment_dist(pts[i], a, b);
            if d > max_d {
                max_d = d;
                max_i = i;
            }
        }
        if max_d > tol {
            keep[max_i] = true;
            stack.push((s, max_i));
            stack.push((max_i, e));
        }
    }
    pts.iter()
        .enumerate()
        .filter_map(|(i, &p)| if keep[i] { Some(p) } else { None })
        .collect()
}

/// Offset a closed CCW polygon outward by `delta` (> 0 expands, < 0 shrinks).
/// Inward offsets use exact 2D SDF Marching Squares so filleted corners and narrow pockets never self-intersect.
pub fn offset_polygon(poly: &[Pt], delta: f64) -> Vec<Vec<Pt>> {
    let ccw = ensure_ccw(poly);
    let n = ccw.len();
    if n < 3 {
        return Vec::new();
    }
    if delta.abs() < 1e-6 {
        return vec![close_loop(&ccw)];
    }

    if delta < 0.0 {
        let inset = -delta;
        let cell = (inset * 0.25).clamp(0.18, 0.8);
        if let Some(sdf) = PolySDF2D::build(&ccw, cell) {
            return sdf.extract_iso_contours(inset);
        }
        return Vec::new();
    }

    // Build vertex offsets with rounded outer corners and mitered inner corners
    let mut out: Vec<Pt> = Vec::with_capacity(n * 2);
    for i in 0..n {
        let prev = ccw[(i + n - 1) % n];
        let curr = ccw[i];
        let next = ccw[(i + 1) % n];

        let e0 = (curr.0 - prev.0, curr.1 - prev.1);
        let e1 = (next.0 - curr.0, next.1 - curr.1);
        let l0 = (e0.0 * e0.0 + e0.1 * e0.1).sqrt();
        let l1 = (e1.0 * e1.0 + e1.1 * e1.1).sqrt();
        if l0 < 1e-9 || l1 < 1e-9 {
            continue;
        }
        // Outward normals for CCW polygon: (dy, -dx) / len
        let n0 = (e0.1 / l0, -e0.0 / l0);
        let n1 = (e1.1 / l1, -e1.0 / l1);

        let cross = n0.0 * n1.1 - n0.1 * n1.0;
        let dot = (n0.0 * n1.0 + n0.1 * n1.1).clamp(-1.0, 1.0);
        let is_convex_turn = (delta > 0.0 && cross > 1e-3) || (delta < 0.0 && cross < -1e-3);

        if is_convex_turn && dot < 0.96 {
            // Smooth arc around convex corner
            let a0 = (n0.1 * delta.signum()).atan2(n0.0 * delta.signum());
            let mut a1 = (n1.1 * delta.signum()).atan2(n1.0 * delta.signum());
            let r = delta.abs();
            let mut da = a1 - a0;
            if delta > 0.0 {
                if da < 0.0 {
                    da += 2.0 * PI;
                }
            } else if da > 0.0 {
                da -= 2.0 * PI;
            }
            a1 = a0 + da;
            let steps = ((da.abs() / (PI / 8.0)).ceil() as usize).clamp(2, 10);
            for s in 0..=steps {
                let a = a0 + (a1 - a0) * (s as f64 / steps as f64);
                out.push((curr.0 + r * a.cos(), curr.1 + r * a.sin()));
            }
        } else {
            let bx = n0.0 + n1.0;
            let by = n0.1 + n1.1;
            let blen = (bx * bx + by * by).sqrt();
            if blen < 1e-6 {
                out.push((curr.0 + n0.0 * delta, curr.1 + n0.1 * delta));
            } else {
                let ux = bx / blen;
                let uy = by / blen;
                let cos_half = (ux * n0.0 + uy * n0.1).max(0.25);
                let miter = (delta / cos_half).clamp(-delta.abs() * 3.0, delta.abs() * 3.0);
                out.push((curr.0 + ux * miter, curr.1 + uy * miter));
            }
        }
    }

    if out.len() < 3 {
        return Vec::new();
    }
    let area = signed_area(&out);
    if area <= 1e-4 {
        return Vec::new();
    }
    if delta < 0.0 {
        // Verify centroid / sample points remain inside original polygon
        let cx = out.iter().map(|p| p.0).sum::<f64>() / out.len() as f64;
        let cy = out.iter().map(|p| p.1).sum::<f64>() / out.len() as f64;
        if !point_in_polygon((cx, cy), &ccw) {
            return Vec::new();
        }
    }
    vec![close_loop(&out)]
}

// ---------------------------------------------------------------------------
// Built-in Vector Font (Stroke & Outline)
// ---------------------------------------------------------------------------

fn glyph_strokes(ch: char) -> Vec<Vec<(f64, f64)>> {
    match ch.to_ascii_uppercase() {
        'A' => vec![vec![(0.0, 0.0), (0.35, 1.0), (0.7, 0.0)], vec![(0.14, 0.35), (0.56, 0.35)]],
        'B' => vec![vec![(0.0, 0.0), (0.0, 1.0), (0.45, 1.0), (0.62, 0.85), (0.62, 0.65), (0.45, 0.52), (0.0, 0.52)], vec![(0.45, 0.52), (0.66, 0.38), (0.66, 0.14), (0.45, 0.0), (0.0, 0.0)]],
        'C' => vec![vec![(0.66, 0.84), (0.48, 1.0), (0.20, 1.0), (0.0, 0.78), (0.0, 0.22), (0.20, 0.0), (0.48, 0.0), (0.66, 0.16)]],
        'D' => vec![vec![(0.0, 0.0), (0.0, 1.0), (0.40, 1.0), (0.66, 0.76), (0.66, 0.24), (0.40, 0.0), (0.0, 0.0)]],
        'E' => vec![vec![(0.62, 1.0), (0.0, 1.0), (0.0, 0.0), (0.62, 0.0)], vec![(0.0, 0.52), (0.48, 0.52)]],
        'F' => vec![vec![(0.62, 1.0), (0.0, 1.0), (0.0, 0.0)], vec![(0.0, 0.52), (0.48, 0.52)]],
        'G' => vec![vec![(0.66, 0.84), (0.48, 1.0), (0.20, 1.0), (0.0, 0.78), (0.0, 0.22), (0.20, 0.0), (0.52, 0.0), (0.66, 0.18), (0.66, 0.48), (0.38, 0.48)]],
        'H' => vec![vec![(0.0, 0.0), (0.0, 1.0)], vec![(0.64, 0.0), (0.64, 1.0)], vec![(0.0, 0.52), (0.64, 0.52)]],
        'I' => vec![vec![(0.12, 1.0), (0.52, 1.0)], vec![(0.32, 1.0), (0.32, 0.0)], vec![(0.12, 0.0), (0.52, 0.0)]],
        'J' => vec![vec![(0.58, 1.0), (0.58, 0.24), (0.40, 0.0), (0.16, 0.0), (0.0, 0.18)]],
        'K' => vec![vec![(0.0, 0.0), (0.0, 1.0)], vec![(0.64, 1.0), (0.0, 0.48), (0.66, 0.0)]],
        'L' => vec![vec![(0.0, 1.0), (0.0, 0.0), (0.60, 0.0)]],
        'M' => vec![vec![(0.0, 0.0), (0.0, 1.0), (0.35, 0.40), (0.70, 1.0), (0.70, 0.0)]],
        'N' => vec![vec![(0.0, 0.0), (0.0, 1.0), (0.64, 0.0), (0.64, 1.0)]],
        'O' | '0' => vec![vec![(0.20, 0.0), (0.48, 0.0), (0.68, 0.22), (0.68, 0.78), (0.48, 1.0), (0.20, 1.0), (0.0, 0.78), (0.0, 0.22), (0.20, 0.0)]],
        'P' => vec![vec![(0.0, 0.0), (0.0, 1.0), (0.46, 1.0), (0.64, 0.84), (0.64, 0.62), (0.46, 0.46), (0.0, 0.46)]],
        'Q' => vec![vec![(0.20, 0.0), (0.48, 0.0), (0.68, 0.22), (0.68, 0.78), (0.48, 1.0), (0.20, 1.0), (0.0, 0.78), (0.0, 0.22), (0.20, 0.0)], vec![(0.42, 0.26), (0.70, -0.05)]],
        'R' => vec![vec![(0.0, 0.0), (0.0, 1.0), (0.46, 1.0), (0.64, 0.84), (0.64, 0.64), (0.46, 0.48), (0.0, 0.48)], vec![(0.38, 0.48), (0.66, 0.0)]],
        'S' => vec![vec![(0.64, 0.84), (0.46, 1.0), (0.18, 1.0), (0.0, 0.84), (0.0, 0.66), (0.18, 0.54), (0.48, 0.46), (0.66, 0.34), (0.66, 0.16), (0.48, 0.0), (0.16, 0.0), (0.0, 0.16)]],
        'T' => vec![vec![(0.0, 1.0), (0.68, 1.0)], vec![(0.34, 1.0), (0.34, 0.0)]],
        'U' => vec![vec![(0.0, 1.0), (0.0, 0.22), (0.20, 0.0), (0.46, 0.0), (0.66, 0.22), (0.66, 1.0)]],
        'V' => vec![vec![(0.0, 1.0), (0.34, 0.0), (0.68, 1.0)]],
        'W' => vec![vec![(0.0, 1.0), (0.18, 0.0), (0.36, 0.62), (0.54, 0.0), (0.72, 1.0)]],
        'X' => vec![vec![(0.0, 1.0), (0.64, 0.0)], vec![(0.64, 1.0), (0.0, 0.0)]],
        'Y' => vec![vec![(0.0, 1.0), (0.34, 0.50), (0.68, 1.0)], vec![(0.34, 0.50), (0.34, 0.0)]],
        'Z' => vec![vec![(0.0, 1.0), (0.64, 1.0), (0.0, 0.0), (0.64, 0.0)]],
        '1' => vec![vec![(0.18, 0.82), (0.36, 1.0), (0.36, 0.0)], vec![(0.16, 0.0), (0.56, 0.0)]],
        '2' => vec![vec![(0.04, 0.82), (0.20, 1.0), (0.48, 1.0), (0.64, 0.82), (0.64, 0.62), (0.0, 0.0), (0.66, 0.0)]],
        '3' => vec![vec![(0.04, 0.86), (0.20, 1.0), (0.48, 1.0), (0.64, 0.84), (0.64, 0.64), (0.44, 0.52), (0.28, 0.52)], vec![(0.44, 0.52), (0.66, 0.36), (0.66, 0.16), (0.48, 0.0), (0.18, 0.0), (0.02, 0.14)]],
        '4' => vec![vec![(0.50, 0.0), (0.50, 1.0), (0.0, 0.32), (0.66, 0.32)]],
        '5' => vec![vec![(0.62, 1.0), (0.06, 1.0), (0.04, 0.56), (0.46, 0.56), (0.64, 0.40), (0.64, 0.16), (0.46, 0.0), (0.16, 0.0), (0.0, 0.14)]],
        '6' => vec![vec![(0.60, 0.88), (0.44, 1.0), (0.20, 1.0), (0.0, 0.76), (0.0, 0.20), (0.20, 0.0), (0.46, 0.0), (0.64, 0.18), (0.64, 0.42), (0.46, 0.56), (0.16, 0.56), (0.0, 0.42)]],
        '7' => vec![vec![(0.0, 1.0), (0.66, 1.0), (0.22, 0.0)]],
        '8' => vec![vec![(0.20, 0.52), (0.04, 0.66), (0.04, 0.86), (0.20, 1.0), (0.46, 1.0), (0.62, 0.86), (0.62, 0.66), (0.46, 0.52), (0.20, 0.52), (0.0, 0.36), (0.0, 0.16), (0.20, 0.0), (0.46, 0.0), (0.66, 0.16), (0.66, 0.36), (0.46, 0.52)]],
        '9' => vec![vec![(0.06, 0.12), (0.22, 0.0), (0.46, 0.0), (0.64, 0.24), (0.64, 0.80), (0.46, 1.0), (0.20, 1.0), (0.02, 0.82), (0.02, 0.58), (0.20, 0.44), (0.50, 0.44), (0.64, 0.58)]],
        '-' => vec![vec![(0.10, 0.50), (0.56, 0.50)]],
        '.' => vec![vec![(0.28, 0.04), (0.36, 0.04), (0.36, 0.12), (0.28, 0.12), (0.28, 0.04)]],
        '!' => vec![vec![(0.32, 1.0), (0.32, 0.28)], vec![(0.32, 0.12), (0.32, 0.0)]],
        '/' => vec![vec![(0.06, 0.0), (0.60, 1.0)]],
        _ => Vec::new(),
    }
}

fn thicken_stroke_to_loop(pts: &[Pt], half_w: f64) -> Vec<Pt> {
    if pts.len() < 2 {
        return Vec::new();
    }
    let mut left = Vec::with_capacity(pts.len());
    let mut right = Vec::with_capacity(pts.len());
    for i in 0..pts.len() {
        let dir = if i == 0 {
            (pts[1].0 - pts[0].0, pts[1].1 - pts[0].1)
        } else if i == pts.len() - 1 {
            (pts[i].0 - pts[i - 1].0, pts[i].1 - pts[i - 1].1)
        } else {
            (pts[i + 1].0 - pts[i - 1].0, pts[i + 1].1 - pts[i - 1].1)
        };
        let len = (dir.0 * dir.0 + dir.1 * dir.1).sqrt().max(1e-6);
        let nx = -dir.1 / len * half_w;
        let ny = dir.0 / len * half_w;
        left.push((pts[i].0 + nx, pts[i].1 + ny));
        right.push((pts[i].0 - nx, pts[i].1 - ny));
    }
    right.reverse();
    left.extend(right);
    close_loop(&left)
}

pub fn text_to_polylines(shape: &Shape) -> Vec<Vec<Pt>> {
    let text = if shape.text.is_empty() { "CARVE" } else { &shape.text };
    let h = shape.font_size_mm.max(4.0);
    let advance = h * 0.78 * shape.letter_spacing.max(0.5);
    let total_w = (text.chars().count() as f64) * advance - (advance - h * 0.68);
    let start_x = shape.x - 0.5 * total_w;
    let base_y = shape.y - 0.5 * h;
    let outline = shape.text_style != "stroke";
    let half_w = (h * 0.085).max(0.4);

    let mut polys = Vec::new();
    for (ci, ch) in text.chars().enumerate() {
        let ox = start_x + ci as f64 * advance;
        for stroke in glyph_strokes(ch) {
            let scaled: Vec<Pt> = stroke
                .into_iter()
                .map(|(gx, gy)| rotate_point((ox + gx * h, base_y + gy * h), (shape.x, shape.y), shape.rotation_deg))
                .collect();
            if outline {
                let lp = thicken_stroke_to_loop(&scaled, half_w);
                if lp.len() >= 4 {
                    polys.push(lp);
                }
            } else if scaled.len() >= 2 {
                polys.push(scaled);
            }
        }
    }
    polys
}

pub fn shape_to_polylines(shape: &Shape) -> Vec<Vec<Pt>> {
    let center = (shape.x, shape.y);
    let rot = shape.rotation_deg;
    let xform = |p: Pt| rotate_point(p, center, rot);

    match shape.kind.as_str() {
        "rect" => {
            let hw = 0.5 * shape.width.max(0.1);
            let hh = 0.5 * shape.height.max(0.1);
            let cr = shape.corner_radius.clamp(0.0, hw.min(hh) * 0.99);
            let mut pts = Vec::new();
            if cr > 1e-3 {
                let corners = [
                    (shape.x + hw - cr, shape.y - hh + cr, -PI / 2.0, 0.0),
                    (shape.x + hw - cr, shape.y + hh - cr, 0.0, PI / 2.0),
                    (shape.x - hw + cr, shape.y + hh - cr, PI / 2.0, PI),
                    (shape.x - hw + cr, shape.y - hh + cr, PI, 1.5 * PI),
                ];
                for (cx, cy, a0, a1) in corners {
                    for s in 0..=6 {
                        let a = a0 + (a1 - a0) * (s as f64 / 6.0);
                        pts.push(xform((cx + cr * a.cos(), cy + cr * a.sin())));
                    }
                }
            } else {
                pts.push(xform((shape.x - hw, shape.y - hh)));
                pts.push(xform((shape.x + hw, shape.y - hh)));
                pts.push(xform((shape.x + hw, shape.y + hh)));
                pts.push(xform((shape.x - hw, shape.y + hh)));
            }
            vec![close_loop(&pts)]
        }
        "circle" | "ellipse" => {
            let rx = 0.5 * shape.width.max(0.1);
            let ry = if shape.kind == "circle" {
                rx
            } else {
                0.5 * shape.height.max(0.1)
            };
            let steps = 48usize;
            let mut pts = Vec::with_capacity(steps + 1);
            for i in 0..steps {
                let a = 2.0 * PI * (i as f64 / steps as f64);
                pts.push(xform((shape.x + rx * a.cos(), shape.y + ry * a.sin())));
            }
            vec![close_loop(&pts)]
        }
        "polygon" => {
            let sides = shape.sides.max(3);
            let rx = 0.5 * shape.width.max(0.1);
            let ry = 0.5 * shape.height.max(0.1);
            let inner = shape.star_inner_ratio.clamp(0.15, 1.0);
            let mut pts = Vec::new();
            if (inner - 1.0).abs() > 1e-3 {
                for i in 0..(sides * 2) {
                    let a = PI / 2.0 + PI * (i as f64 / sides as f64);
                    let sc = if i % 2 == 0 { 1.0 } else { inner };
                    pts.push(xform((shape.x + rx * sc * a.cos(), shape.y + ry * sc * a.sin())));
                }
            } else {
                for i in 0..sides {
                    let a = PI / 2.0 + 2.0 * PI * (i as f64 / sides as f64);
                    pts.push(xform((shape.x + rx * a.cos(), shape.y + ry * a.sin())));
                }
            }
            vec![close_loop(&pts)]
        }
        "polyline" => {
            let (mut lmin_x, mut lmax_x) = (f64::INFINITY, f64::NEG_INFINITY);
            let (mut lmin_y, mut lmax_y) = (f64::INFINITY, f64::NEG_INFINITY);
            for pl in &shape.points {
                for &(px, py) in pl {
                    lmin_x = lmin_x.min(px);
                    lmax_x = lmax_x.max(px);
                    lmin_y = lmin_y.min(py);
                    lmax_y = lmax_y.max(py);
                }
            }
            if !lmin_x.is_finite() {
                return Vec::new();
            }
            let raw_w = lmax_x - lmin_x;
            let raw_h = lmax_y - lmin_y;
            let lcx = 0.5 * (lmin_x + lmax_x);
            let lcy = 0.5 * (lmin_y + lmax_y);
            let sx = if raw_w > 1e-6 { shape.width.max(0.05) / raw_w } else { 1.0 };
            let sy = if raw_h > 1e-6 { shape.height.max(0.05) / raw_h } else { 1.0 };

            shape
                .points
                .iter()
                .filter(|p| p.len() >= 2)
                .map(|p| {
                    let mut v: Vec<Pt> = p
                        .iter()
                        .map(|&(px, py)| {
                            let wx = shape.x + (px - lcx) * sx;
                            let wy = shape.y + (py - lcy) * sy;
                            xform((wx, wy))
                        })
                        .collect();
                    if shape.closed {
                        v = close_loop(&v);
                    }
                    v
                })
                .collect()
        }
        "text" => text_to_polylines(shape),
        _ => Vec::new(),
    }
}

pub fn shape_bounds(shape: &Shape) -> (f64, f64, f64, f64) {
    let polys = shape_to_polylines(shape);
    let (mut x0, mut y0) = (f64::INFINITY, f64::INFINITY);
    let (mut x1, mut y1) = (f64::NEG_INFINITY, f64::NEG_INFINITY);
    for pl in &polys {
        for &(x, y) in pl {
            x0 = x0.min(x);
            y0 = y0.min(y);
            x1 = x1.max(x);
            y1 = y1.max(y);
        }
    }
    if !x0.is_finite() {
        return (shape.x - 10.0, shape.y - 10.0, shape.x + 10.0, shape.y + 10.0);
    }
    (x0, y0, x1, y1)
}

// ---------------------------------------------------------------------------
// Pass Depth Planning & Move Helpers
// ---------------------------------------------------------------------------

fn compute_z_passes(start_depth: f64, cut_depth: f64, pass_depth: f64, maintain_exact: bool) -> Vec<f64> {
    let total = cut_depth.max(0.05);
    let pd = pass_depth.max(0.1);
    let mut n = (total / pd).ceil().max(1.0) as usize;
    if !maintain_exact && n > 1 && total / (n as f64 - 1.0) <= pd * 1.15 {
        n -= 1;
    }
    let step = total / n as f64;
    (1..=n).map(|i| -(start_depth + step * i as f64)).collect()
}

fn push_rapid(moves: &mut Vec<MoveSegment>, p0: (f64, f64, f64), p1: (f64, f64, f64), tp_id: &str, rapid_rate: f64, tool_id: &str) {
    moves.push(MoveSegment {
        x0: p0.0,
        y0: p0.1,
        z0: p0.2,
        x1: p1.0,
        y1: p1.1,
        z1: p1.2,
        rapid: true,
        feed_rate: rapid_rate,
        toolpath_id: tp_id.to_string(),
        dwell_sec: 0.0,
        tool_id: Some(tool_id.to_string()),
    });
}

fn push_feed(moves: &mut Vec<MoveSegment>, p0: (f64, f64, f64), p1: (f64, f64, f64), tp_id: &str, feed_rate: f64, tool_id: &str) {
    moves.push(MoveSegment {
        x0: p0.0,
        y0: p0.1,
        z0: p0.2,
        x1: p1.0,
        y1: p1.1,
        z1: p1.2,
        rapid: false,
        feed_rate,
        toolpath_id: tp_id.to_string(),
        dwell_sec: 0.0,
        tool_id: Some(tool_id.to_string()),
    });
}

fn trace_polyline_at_z(
    moves: &mut Vec<MoveSegment>,
    pl: &[Pt],
    z_cut: f64,
    job: &JobSetup,
    tool: &ToolBit,
    tp: &Toolpath,
    tab_z: Option<f64>,
) {
    if pl.len() < 2 {
        return;
    }
    let safe_z = job.safe_z_mm.max(1.0);
    let plunge_z = job.plunge_z_mm.min(safe_z).max(0.5);
    let start = pl[0];
    push_rapid(moves, (start.0, start.1, safe_z), (start.0, start.1, plunge_z), &tp.id, job.rapid_rate_mm_min, &tool.id);

    let total_len = polyline_length(pl).max(1e-6);
    let mut tab_ranges: Vec<(f64, f64)> = Vec::new();
    if let Some(_tz) = tab_z {
        if tp.add_tabs && tp.tab_count > 0 && total_len > tp.tab_width_mm * 2.0 {
            let spacing = total_len / tp.tab_count as f64;
            for i in 0..tp.tab_count {
                let mid = (i as f64 + 0.5) * spacing;
                tab_ranges.push((mid - 0.5 * tp.tab_width_mm, mid + 0.5 * tp.tab_width_mm));
            }
        }
    }

    let mut cur_z = z_cut;
    if tp.ramp_in && tp.ramp_distance_mm > 0.5 {
        cur_z = plunge_z;
        push_feed(moves, (start.0, start.1, plunge_z), (start.0, start.1, plunge_z), &tp.id, tool.plunge_rate_mm_min, &tool.id);
    } else {
        push_feed(moves, (start.0, start.1, plunge_z), (start.0, start.1, z_cut), &tp.id, tool.plunge_rate_mm_min, &tool.id);
    }

    let mut acc_len = 0.0;
    for w in pl.windows(2) {
        let seg_len = dist(w[0], w[1]);
        if seg_len < 1e-7 {
            continue;
        }
        let next_len = acc_len + seg_len;

        // Collect exact arc-length split points inside this segment for crisp localized holding tabs
        let mut splits: Vec<f64> = vec![acc_len, next_len];
        if let Some(tz) = tab_z {
            if tz > z_cut + 1e-4 {
                for &(a, b) in &tab_ranges {
                    if a > acc_len + 1e-5 && a < next_len - 1e-5 {
                        splits.push(a);
                    }
                    if b > acc_len + 1e-5 && b < next_len - 1e-5 {
                        splits.push(b);
                    }
                }
            }
        }
        splits.sort_by(|x, y| x.total_cmp(y));
        splits.dedup_by(|a, b| (*a - *b).abs() < 1e-5);

        let pt_at = |s: f64| -> Pt {
            let t = ((s - acc_len) / seg_len).clamp(0.0, 1.0);
            (w[0].0 + t * (w[1].0 - w[0].0), w[0].1 + t * (w[1].1 - w[0].1))
        };

        for sw in splits.windows(2) {
            let s0 = sw[0];
            let s1 = sw[1];
            let p0 = pt_at(s0);
            let p1 = pt_at(s1);
            let mid = 0.5 * (s0 + s1);

            let in_tab = tab_z.is_some()
                && tab_ranges.iter().any(|&(a, b)| mid >= a && mid <= b);

            let mut desired_z = z_cut;
            if tp.ramp_in && tp.ramp_distance_mm > 0.5 && s0 < tp.ramp_distance_mm {
                let t = (s1 / tp.ramp_distance_mm).clamp(0.0, 1.0);
                desired_z = plunge_z + (z_cut - plunge_z) * t;
            }

            if in_tab {
                let tz = tab_z.unwrap().max(desired_z);
                if (cur_z - tz).abs() > 1e-4 {
                    // Crisp vertical lift up to tab height right at tab start
                    push_feed(moves, (p0.0, p0.1, cur_z), (p0.0, p0.1, tz), &tp.id, tool.plunge_rate_mm_min, &tool.id);
                    cur_z = tz;
                }
                push_feed(moves, (p0.0, p0.1, cur_z), (p1.0, p1.1, cur_z), &tp.id, tool.feed_rate_mm_min, &tool.id);
            } else {
                if (cur_z - desired_z).abs() > 1e-4 && !(tp.ramp_in && s0 < tp.ramp_distance_mm) {
                    // Crisp vertical plunge back down to cut depth right after tab end
                    push_feed(moves, (p0.0, p0.1, cur_z), (p0.0, p0.1, desired_z), &tp.id, tool.plunge_rate_mm_min, &tool.id);
                    cur_z = desired_z;
                }
                push_feed(moves, (p0.0, p0.1, cur_z), (p1.0, p1.1, desired_z), &tp.id, tool.feed_rate_mm_min, &tool.id);
                cur_z = desired_z;
            }
        }
        acc_len = next_len;
    }
    let end = *pl.last().unwrap();
    push_rapid(moves, (end.0, end.1, cur_z), (end.0, end.1, safe_z), &tp.id, job.rapid_rate_mm_min, &tool.id);
}

// ---------------------------------------------------------------------------
// Toolpath Generators
// ---------------------------------------------------------------------------

pub fn generate_profile_toolpath(tp: &Toolpath, state: &ProjectState, tool: &ToolBit) -> (Vec<MoveSegment>, Vec<Vec<Pt>>, String) {
    let mut moves = Vec::new();
    let mut previews = Vec::new();
    let r = 0.5 * tool.diameter_mm;
    let base_delta = match tp.profile_side.as_str() {
        "outside" => r + tp.allowance_mm,
        "inside" => -(r + tp.allowance_mm),
        _ => 0.0,
    };
    let z_passes = compute_z_passes(tp.start_depth_mm, tp.cut_depth_mm, tool.pass_depth_mm, tp.maintain_exact_stepdown);
    let final_z = -(tp.start_depth_mm + tp.cut_depth_mm);
    let tab_z = if tp.add_tabs {
        Some((final_z + tp.tab_height_mm).min(0.0))
    } else {
        None
    };

    for sid in &tp.shape_ids {
        let Some(shape) = state.shapes.iter().find(|s| &s.id == sid) else {
            continue;
        };
        for pl in shape_to_polylines(shape) {
            let paths = if shape.closed && base_delta.abs() > 1e-6 {
                offset_polygon(&pl, base_delta)
            } else {
                vec![pl]
            };
            for mut path in paths {
                if tp.direction == "conventional" {
                    path.reverse();
                }
                previews.push(path.clone());
                for (pi, &z_cut) in z_passes.iter().enumerate() {
                    let use_tab = if pi + 1 == z_passes.len() || tab_z.map_or(false, |tz| z_cut < tz) {
                        tab_z
                    } else {
                        None
                    };
                    trace_polyline_at_z(&mut moves, &path, z_cut, &state.job, tool, tp, use_tab);
                }
                if tp.use_last_pass && tp.last_pass_allowance_mm > 0.0 {
                    let mut finish_path = path.clone();
                    if tp.last_pass_reverse {
                        finish_path.reverse();
                    }
                    trace_polyline_at_z(&mut moves, &finish_path, final_z, &state.job, tool, tp, tab_z);
                }
            }
        }
    }
    let warn = if moves.is_empty() {
        "No valid vectors for profile toolpath.".into()
    } else {
        String::new()
    };
    (moves, previews, warn)
}

pub fn generate_pocket_toolpath(tp: &Toolpath, state: &ProjectState, tool: &ToolBit) -> (Vec<MoveSegment>, Vec<Vec<Pt>>, String) {
    let mut moves = Vec::new();
    let mut previews = Vec::new();
    let r = 0.5 * tool.diameter_mm;
    let stepover = (tool.diameter_mm * (tool.stepover_pct.clamp(5.0, 95.0) / 100.0)).max(0.25);
    let z_passes = compute_z_passes(tp.start_depth_mm, tp.cut_depth_mm, tool.pass_depth_mm, tp.maintain_exact_stepdown);

    for sid in &tp.shape_ids {
        let Some(shape) = state.shapes.iter().find(|s| &s.id == sid) else {
            continue;
        };
        for pl in shape_to_polylines(shape) {
            let ccw = ensure_ccw(&pl);
            if ccw.len() < 3 {
                continue;
            }
            let outer_boundary = offset_polygon(&ccw, -(r + tp.allowance_mm));
            if outer_boundary.is_empty() {
                continue;
            }
            let mut pocket_rings: Vec<Vec<Pt>> = Vec::new();
            if tp.pocket_pattern == "raster" {
                let bound = &outer_boundary[0];
                let (mut x0, mut y0, mut x1, mut y1) = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
                for &(x, y) in bound {
                    x0 = x0.min(x);
                    y0 = y0.min(y);
                    x1 = x1.max(x);
                    y1 = y1.max(y);
                }
                let mut y = y0 + 0.5 * stepover;
                let mut rev = false;
                while y <= y1 - 1e-3 {
                    let mut xs = Vec::new();
                    let clean = strip_duplicate_end(bound);
                    for i in 0..clean.len() {
                        let a = clean[i];
                        let b = clean[(i + 1) % clean.len()];
                        if (a.1 <= y && b.1 > y) || (b.1 <= y && a.1 > y) {
                            let t = (y - a.1) / (b.1 - a.1);
                            xs.push(a.0 + t * (b.0 - a.0));
                        }
                    }
                    xs.sort_by(|a, b| a.total_cmp(b));
                    for pair in xs.chunks_exact(2) {
                        let mut seg = vec![(pair[0], y), (pair[1], y)];
                        if rev {
                            seg.reverse();
                        }
                        pocket_rings.push(seg);
                    }
                    rev = !rev;
                    y += stepover;
                }
                if tp.profile_pass != "none" {
                    pocket_rings.push(bound.clone());
                }
            } else {
                // Self-intersection-free SDF concentric inward offset rings + complete center core clearing
                let cell = (stepover * 0.22).clamp(0.18, 0.75);
                if let Some(sdf) = PolySDF2D::build(&ccw, cell) {
                    let start_d = r + tp.allowance_mm;
                    let mut d = start_d;
                    let mut last_d = start_d;
                    let mut guard = 0;
                    while d < sdf.max_dist - 0.05 && guard < 200 {
                        let rings = sdf.extract_iso_contours(d);
                        if rings.is_empty() {
                            break;
                        }
                        pocket_rings.extend(rings);
                        last_d = d;
                        d += stepover;
                        guard += 1;
                    }
                    // Eliminate any uncut center swath: add a final near-core contour and center spine pass
                    if sdf.max_dist > start_d {
                        if sdf.max_dist - last_d > 0.20 {
                            let core_d = (sdf.max_dist - 0.12).max(last_d + 0.08);
                            let core_rings = sdf.extract_iso_contours(core_d);
                            pocket_rings.extend(core_rings);
                        }
                        // Trace narrow center spine for any residual core wider than 0.15 mm
                        let spine_thresh = (last_d + 0.15).min(sdf.max_dist - 0.05).max(start_d);
                        for sp in sdf.extract_medial_spines(spine_thresh) {
                            if sp.len() >= 2 {
                                pocket_rings.push(sp);
                            }
                        }
                    }
                }
                if tp.profile_pass == "last" {
                    pocket_rings.reverse();
                }
            }

            for ring in &pocket_rings {
                previews.push(ring.clone());
            }
            for &z_cut in &z_passes {
                for ring in &pocket_rings {
                    trace_polyline_at_z(&mut moves, ring, z_cut, &state.job, tool, tp, None);
                }
            }
        }
    }

    let warn = if moves.is_empty() {
        "Pocket region is too small for selected tool diameter.".into()
    } else {
        String::new()
    };
    (moves, previews, warn)
}

/// Trace a 3D polyline `(x, y, z)` (variable Z along the path) for true 2.5D V-carving.
fn trace_polyline_3d(
    moves: &mut Vec<MoveSegment>,
    pts: &[(f64, f64, f64)],
    job: &JobSetup,
    tool: &ToolBit,
    tp: &Toolpath,
) {
    if pts.len() < 2 {
        return;
    }
    let safe_z = job.safe_z_mm.max(1.0);
    let plunge_z = job.plunge_z_mm.min(safe_z).max(0.5);
    let start = pts[0];
    push_rapid(moves, (start.0, start.1, safe_z), (start.0, start.1, plunge_z), &tp.id, job.rapid_rate_mm_min, &tool.id);
    push_feed(moves, (start.0, start.1, plunge_z), start, &tp.id, tool.plunge_rate_mm_min, &tool.id);
    for w in pts.windows(2) {
        push_feed(moves, w[0], w[1], &tp.id, tool.feed_rate_mm_min, &tool.id);
    }
    let end = *pts.last().unwrap();
    push_rapid(moves, end, (end.0, end.1, safe_z), &tp.id, job.rapid_rate_mm_min, &tool.id);
}

/// Group closed polygons into `(outer, holes)` pairs using the even-odd containment rule.
/// Inner counters of letters like 'e', 'a', 'o', 'g', 'R', 'P', 'B' are automatically identified as holes
/// and excluded from carving so only the solid letter stroke is carved.
fn group_polygons_with_holes(polys: &[Vec<Pt>]) -> Vec<(Vec<Pt>, Vec<Vec<Pt>>)> {
    let cleaned: Vec<(Vec<Pt>, f64, Pt)> = polys
        .iter()
        .filter_map(|p| {
            let ccw = ensure_ccw(p);
            if ccw.len() < 3 {
                return None;
            }
            let area = signed_area(&ccw).abs();
            if area < 1e-4 {
                return None;
            }
            // Use first vertex (nudged slightly inward or just vertex 0) as containment test point
            let sample = ccw[0];
            Some((ccw, area, sample))
        })
        .collect();

    let n = cleaned.len();
    let mut parents: Vec<Option<usize>> = vec![None; n];
    let mut depths: Vec<usize> = vec![0; n];

    for i in 0..n {
        let mut containers: Vec<(usize, f64)> = Vec::new();
        for j in 0..n {
            if i == j || cleaned[j].1 <= cleaned[i].1 {
                continue;
            }
            if point_in_polygon(cleaned[i].2, &cleaned[j].0) {
                containers.push((j, cleaned[j].1));
            }
        }
        depths[i] = containers.len();
        // Immediate parent is the smallest-area containing polygon
        if let Some(&(p_idx, _)) = containers.iter().min_by(|a, b| a.1.total_cmp(&b.1)) {
            parents[i] = Some(p_idx);
        }
    }

    let mut groups: Vec<(Vec<Pt>, Vec<Vec<Pt>>)> = Vec::new();
    for i in 0..n {
        if depths[i] % 2 == 0 {
            let mut holes = Vec::new();
            for j in 0..n {
                if depths[j] % 2 == 1 && parents[j] == Some(i) {
                    holes.push(cleaned[j].0.clone());
                }
            }
            groups.push((cleaned[i].0.clone(), holes));
        }
    }
    groups
}

/// True 2.5D Carve (clean perimeter-driven V-shaped ramped bevel with automatic hole exclusion):
/// Groups nested contours via even-odd containment (so inner holes of letters like 'e', 'o', 'a'
/// are excluded), then carves concentric V-bevel iso-contours stepping smoothly from shallow
/// at the perimeter down to `max_depth` — without erratic jumps across the interior.
pub fn generate_vcarve_toolpath(tp: &Toolpath, state: &ProjectState, tool: &ToolBit) -> (Vec<MoveSegment>, Vec<Vec<Pt>>, String) {
    let mut moves = Vec::new();
    let mut previews = Vec::new();
    let half_ang = (0.5 * tool.v_angle_deg.clamp(15.0, 160.0)).to_radians();
    let tan_half = half_ang.tan().max(0.1);
    let max_depth = if tp.use_flat_depth {
        tp.flat_depth_mm.min(tp.cut_depth_mm).max(0.2)
    } else {
        tp.cut_depth_mm.max(0.2)
    };
    let z_limits = compute_z_passes(tp.start_depth_mm, max_depth, tool.pass_depth_mm, tp.maintain_exact_stepdown);
    let v_step = (tool.pass_depth_mm * tan_half * 0.35).clamp(0.25, 1.2);

    let mut closed_polys: Vec<Vec<Pt>> = Vec::new();
    let mut open_polys: Vec<Vec<Pt>> = Vec::new();

    for sid in &tp.shape_ids {
        let Some(shape) = state.shapes.iter().find(|s| &s.id == sid) else {
            continue;
        };
        for pl in shape_to_polylines(shape) {
            if pl.len() < 2 {
                continue;
            }
            if shape.closed && pl.len() >= 4 {
                closed_polys.push(pl);
            } else {
                open_polys.push(pl);
            }
        }
    }

    // 1. Closed vectors: group outer boundaries with their inner holes (e.g. 'e', 'o', 'a', 'g')
    let groups = group_polygons_with_holes(&closed_polys);
    for (outer, holes) in groups {
        let max_w = max_depth * tan_half;
        let cell = (max_w * 0.10).clamp(0.12, 0.45);
        if let Some(sdf) = PolySDF2D::build_with_holes(&outer, &holes, cell) {
            if sdf.max_dist < 0.05 {
                continue;
            }
            // Progressive V-bevel iso-contours strictly along the perimeter (outer + hole walls),
            // shallow at the edge and ramping smoothly deeper inward up to `max_w`
            let mut ring_levels: Vec<(f64, Vec<Vec<Pt>>)> = Vec::new();
            let limit_d = max_w.min(sdf.max_dist - 0.04);
            let mut d = (v_step * 0.45).min(limit_d).max(0.10);
            while d <= limit_d + 1e-4 && ring_levels.len() < 28 {
                let rings = sdf.extract_iso_contours(d);
                if rings.is_empty() {
                    break;
                }
                let depth_at_d = (d / tan_half).min(max_depth);
                ring_levels.push((-(tp.start_depth_mm + depth_at_d), rings));
                d += v_step;
            }
            // Guarantee thin strokes still get a clean centered V-pass
            if ring_levels.is_empty() {
                let mid_d = (0.5 * sdf.max_dist).max(0.04);
                let rings = sdf.extract_iso_contours(mid_d);
                if !rings.is_empty() {
                    let depth_at_d = (mid_d / tan_half).min(max_depth);
                    ring_levels.push((-(tp.start_depth_mm + depth_at_d), rings));
                }
            }

            for (_, rings) in &ring_levels {
                for r in rings {
                    previews.push(r.clone());
                }
            }

            // Emit clean ramped perimeter passes respecting stepdown Z-limits
            for &z_lim in &z_limits {
                for (z_ring, rings) in &ring_levels {
                    let z_cut = z_ring.max(z_lim);
                    for r in rings {
                        trace_polyline_at_z(&mut moves, r, z_cut, &state.job, tool, tp, None);
                    }
                }
            }
        }
    }

    // 2. Open vectors: ramp down at entry and ramp up at exit for a clean 2.5D groove
    for pl in open_polys {
        previews.push(pl.clone());
        let total_len = polyline_length(&pl).max(1e-6);
        let ramp_len = (max_depth * tan_half * 1.5).min(total_len * 0.25);
        for &z_lim in &z_limits {
            let mut pts_3d = Vec::with_capacity(pl.len());
            let mut acc = 0.0;
            for (i, &p) in pl.iter().enumerate() {
                if i > 0 {
                    acc += dist(pl[i - 1], p);
                }
                let edge_d = acc.min((total_len - acc).max(0.0));
                let t = if ramp_len > 1e-4 { (edge_d / ramp_len).clamp(0.0, 1.0) } else { 1.0 };
                let z = -(tp.start_depth_mm + max_depth * t).min(-z_lim);
                pts_3d.push((p.0, p.1, z));
            }
            trace_polyline_3d(&mut moves, &pts_3d, &state.job, tool, tp);
        }
    }

    let warn = if moves.is_empty() {
        "No valid vectors for 2.5D Carve toolpath.".into()
    } else {
        String::new()
    };
    (moves, previews, warn)
}

pub fn generate_drill_toolpath(tp: &Toolpath, state: &ProjectState, tool: &ToolBit) -> (Vec<MoveSegment>, Vec<Vec<Pt>>, String) {
    let mut moves = Vec::new();
    let mut previews = Vec::new();
    let safe_z = state.job.safe_z_mm.max(1.0);
    let plunge_z = state.job.plunge_z_mm.min(safe_z).max(0.5);
    let target_z = -(tp.start_depth_mm + tp.cut_depth_mm);
    let peck_step = tp.peck_depth_mm.max(0.5);

    for sid in &tp.shape_ids {
        let Some(shape) = state.shapes.iter().find(|s| &s.id == sid) else {
            continue;
        };
        let (x0, y0, x1, y1) = shape_bounds(shape);
        let cx = 0.5 * (x0 + x1);
        let cy = 0.5 * (y0 + y1);
        let r = (0.5 * tool.diameter_mm).max(0.5);
        previews.push(vec![(cx - r, cy), (cx + r, cy)]);
        previews.push(vec![(cx, cy - r), (cx, cy + r)]);

        push_rapid(&mut moves, (cx, cy, safe_z), (cx, cy, plunge_z), &tp.id, state.job.rapid_rate_mm_min, &tool.id);
        if tp.peck_drill && tp.cut_depth_mm > peck_step {
            let mut z = -tp.start_depth_mm;
            let mut prev_z = plunge_z;
            while z > target_z + 1e-4 {
                let next_z = (z - peck_step).max(target_z);
                push_feed(&mut moves, (cx, cy, prev_z), (cx, cy, next_z), &tp.id, tool.plunge_rate_mm_min, &tool.id);
                if tp.dwell_sec > 0.0 && (next_z - target_z).abs() < 1e-4 {
                    if let Some(last) = moves.last_mut() {
                        last.dwell_sec = tp.dwell_sec;
                    }
                }
                let retract_z = if tp.peck_retract_mode == "previous" {
                    (z + tp.retract_gap_mm).min(plunge_z)
                } else {
                    plunge_z
                };
                push_rapid(&mut moves, (cx, cy, next_z), (cx, cy, retract_z), &tp.id, state.job.rapid_rate_mm_min, &tool.id);
                z = next_z;
                prev_z = retract_z;
            }
            push_rapid(&mut moves, (cx, cy, prev_z), (cx, cy, safe_z), &tp.id, state.job.rapid_rate_mm_min, &tool.id);
        } else {
            push_feed(&mut moves, (cx, cy, plunge_z), (cx, cy, target_z), &tp.id, tool.plunge_rate_mm_min, &tool.id);
            if tp.dwell_sec > 0.0 {
                if let Some(last) = moves.last_mut() {
                    last.dwell_sec = tp.dwell_sec;
                }
            }
            push_rapid(&mut moves, (cx, cy, target_z), (cx, cy, safe_z), &tp.id, state.job.rapid_rate_mm_min, &tool.id);
        }
    }

    let warn = if moves.is_empty() {
        "No drill locations selected.".into()
    } else {
        String::new()
    };
    (moves, previews, warn)
}

fn point_to_segment_dist_3d(p: (f64, f64, f64), a: (f64, f64, f64), b: (f64, f64, f64)) -> f64 {
    let vx = b.0 - a.0;
    let vy = b.1 - a.1;
    let vz = b.2 - a.2;
    let l2 = vx * vx + vy * vy + vz * vz;
    if l2 < 1e-12 {
        return ((p.0 - a.0).powi(2) + (p.1 - a.1).powi(2) + (p.2 - a.2).powi(2)).sqrt();
    }
    let t = (((p.0 - a.0) * vx + (p.1 - a.1) * vy + (p.2 - a.2) * vz) / l2).clamp(0.0, 1.0);
    let qx = a.0 + t * vx;
    let qy = a.1 + t * vy;
    let qz = a.2 + t * vz;
    ((p.0 - qx).powi(2) + (p.1 - qy).powi(2) + (p.2 - qz).powi(2)).sqrt()
}

fn simplify_3d_polyline(pts: &[(f64, f64, f64)], tol: f64) -> Vec<(f64, f64, f64)> {
    if pts.len() <= 2 {
        return pts.to_vec();
    }
    let mut keep = vec![false; pts.len()];
    keep[0] = true;
    keep[pts.len() - 1] = true;
    let mut stack = vec![(0usize, pts.len() - 1)];
    while let Some((s, e)) = stack.pop() {
        if e <= s + 1 {
            continue;
        }
        let a = pts[s];
        let b = pts[e];
        let mut max_d = 0.0;
        let mut max_i = s;
        for i in (s + 1)..e {
            let d = point_to_segment_dist_3d(pts[i], a, b);
            if d > max_d {
                max_d = d;
                max_i = i;
            }
        }
        if max_d > tol {
            keep[max_i] = true;
            stack.push((s, max_i));
            stack.push((max_i, e));
        }
    }
    pts.iter()
        .enumerate()
        .filter_map(|(i, &p)| if keep[i] { Some(p) } else { None })
        .collect()
}

/// Recursively bisect steep Z transitions or roughing floor crossings using the exact 3D mesh drop-cutter.
fn refine_3d_span(
    out: &mut Vec<(f64, f64, f64)>,
    p0: (f64, f64, f64),
    p1: (f64, f64, f64),
    z_floor_level: f64,
    dc: &MeshDropCutter,
    tool: &ToolBit,
    allowance: f64,
    dz_thresh: f64,
    depth: u8,
) {
    let dx = (p1.0 - p0.0).abs();
    let dz = (p1.2 - p0.2).abs();
    if depth == 0 || dx < 0.04 || dz <= dz_thresh {
        out.push(p1);
        return;
    }
    let mx = 0.5 * (p0.0 + p1.0);
    let my = 0.5 * (p0.1 + p1.1);
    let mz = dc.drop_cutter_single(mx, my, tool, allowance).max(z_floor_level).min(0.0);
    let pm = (mx, my, mz);
    refine_3d_span(out, p0, pm, z_floor_level, dc, tool, allowance, dz_thresh, depth - 1);
    refine_3d_span(out, pm, p1, z_floor_level, dc, tool, allowance, dz_thresh, depth - 1);
}

/// Chaikin smoothing pass for anti-aliased 3D waterline contours along angled walls.
fn smooth_contour_chaikin(pts: &[Pt], closed: bool) -> Vec<Pt> {
    if pts.len() < 3 {
        return pts.to_vec();
    }
    let clean = if closed { strip_duplicate_end(pts) } else { pts.to_vec() };
    let n = clean.len();
    if n < 3 {
        return pts.to_vec();
    }
    let mut out = Vec::with_capacity(n * 2);
    if closed {
        for i in 0..n {
            let a = clean[i];
            let b = clean[(i + 1) % n];
            out.push((0.75 * a.0 + 0.25 * b.0, 0.75 * a.1 + 0.25 * b.1));
            out.push((0.25 * a.0 + 0.75 * b.0, 0.25 * a.1 + 0.75 * b.1));
        }
        close_loop(&out)
    } else {
        out.push(clean[0]);
        for i in 0..(n - 1) {
            let a = clean[i];
            let b = clean[i + 1];
            out.push((0.75 * a.0 + 0.25 * b.0, 0.75 * a.1 + 0.25 * b.1));
            out.push((0.25 * a.0 + 0.75 * b.0, 0.25 * a.1 + 0.75 * b.1));
        }
        out.push(clean[n - 1]);
        out
    }
}

/// Extract sub-pixel interpolated Marching Squares iso-contours from a 2D drop-cutter heightfield `zs`
/// at elevation `z_level` to shave long angled 3D walls smoothly without raster stair-stepping.
fn extract_heightfield_waterlines(
    x0: f64,
    y0: f64,
    dx: f64,
    dy: f64,
    nx: usize,
    ny: usize,
    zs: &[f64],
    z_level: f64,
) -> Vec<Vec<Pt>> {
    let mut segs: Vec<(Pt, Pt)> = Vec::new();
    let stride = nx + 1;
    let val = |ix: usize, iy: usize| zs[iy * stride + ix] - z_level;

    for iy in 0..ny {
        let py0 = y0 + iy as f64 * dy;
        let py1 = py0 + dy;
        for ix in 0..nx {
            let px0 = x0 + ix as f64 * dx;
            let px1 = px0 + dx;

            let v0 = val(ix, iy);
            let v1 = val(ix + 1, iy);
            let v2 = val(ix + 1, iy + 1);
            let v3 = val(ix, iy + 1);

            let mut mask = 0u8;
            if v0 >= 0.0 { mask |= 1; }
            if v1 >= 0.0 { mask |= 2; }
            if v2 >= 0.0 { mask |= 4; }
            if v3 >= 0.0 { mask |= 8; }
            if mask == 0 || mask == 15 {
                continue;
            }

            let interp = |a: Pt, b: Pt, va: f64, vb: f64| -> Pt {
                let denom = va - vb;
                let t = if denom.abs() > 1e-12 { (va / denom).clamp(0.0, 1.0) } else { 0.5 };
                (a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1))
            };
            let e_bot = interp((px0, py0), (px1, py0), v0, v1);
            let e_right = interp((px1, py0), (px1, py1), v1, v2);
            let e_top = interp((px1, py1), (px0, py1), v2, v3);
            let e_left = interp((px0, py1), (px0, py0), v3, v0);

            match mask {
                1 | 14 => segs.push((e_left, e_bot)),
                2 | 13 => segs.push((e_bot, e_right)),
                3 | 12 => segs.push((e_left, e_right)),
                4 | 11 => segs.push((e_right, e_top)),
                5 => {
                    if 0.25 * (v0 + v1 + v2 + v3) >= 0.0 {
                        segs.push((e_left, e_top));
                        segs.push((e_bot, e_right));
                    } else {
                        segs.push((e_left, e_bot));
                        segs.push((e_right, e_top));
                    }
                }
                6 | 9 => segs.push((e_bot, e_top)),
                7 | 8 => segs.push((e_left, e_top)),
                10 => {
                    if 0.25 * (v0 + v1 + v2 + v3) >= 0.0 {
                        segs.push((e_left, e_bot));
                        segs.push((e_right, e_top));
                    } else {
                        segs.push((e_left, e_top));
                        segs.push((e_bot, e_right));
                    }
                }
                _ => {}
            }
        }
    }

    let chains = chain_segments(&segs, (dx.min(dy) * 0.45).max(0.03));
    let mut out = Vec::new();
    for ch in chains {
        if ch.len() < 4 || polyline_length(&ch) < 1.5 {
            continue;
        }
        let closed = dist(ch[0], *ch.last().unwrap()) < dx.max(dy) * 1.5;
        let sm1 = smooth_contour_chaikin(&ch, closed);
        let simp = simplify_2d_polyline(&sm1, (dx.min(dy) * 0.12).clamp(0.02, 0.08));
        if simp.len() >= 3 {
            out.push(simp);
        }
    }
    out
}

pub fn generate_3d_toolpath(tp: &Toolpath, state: &ProjectState, tool: &ToolBit) -> (Vec<MoveSegment>, Vec<Vec<Pt>>, String) {
    let mut moves = Vec::new();
    let mut previews = Vec::new();
    let is_rough = tp.kind == "rough3d";
    let allowance = if is_rough { tp.allowance_3d_mm.max(0.0) } else { 0.0 };
    let safe_z = state.job.safe_z_mm.max(1.0);
    let plunge_z = state.job.plunge_z_mm.min(safe_z).max(0.5);

    let stepover = if is_rough {
        (tool.diameter_mm * (tool.stepover_pct.clamp(5.0, 80.0) / 100.0)).max(0.30)
    } else {
        (tool.diameter_mm * (tool.stepover_pct.clamp(4.0, 80.0) / 100.0)).max(0.18)
    };
    let step_x = if is_rough {
        (tool.diameter_mm * 0.12).clamp(0.20, 0.60)
    } else {
        (tool.diameter_mm * 0.06).clamp(0.10, 0.30)
    };

    let target_models: Vec<&Model3D> = if tp.model_ids.is_empty() {
        state.models3d.iter().filter(|m| m.visible).collect()
    } else {
        state
            .models3d
            .iter()
            .filter(|m| tp.model_ids.contains(&m.id))
            .collect()
    };

    for m3 in target_models {
        let dc = MeshDropCutter::from_model(m3);
        let x0 = m3.x - 0.5 * m3.width;
        let x1 = m3.x + 0.5 * m3.width;
        let y0 = m3.y - 0.5 * m3.height;
        let y1 = m3.y + 0.5 * m3.height;

        let (max_nx, max_ny) = if is_rough { (550, 320) } else { (900, 500) };
        let nx = (((x1 - x0) / step_x).ceil() as usize).clamp(16, max_nx);
        let ny = (((y1 - y0) / stepover).ceil() as usize).clamp(10, max_ny);

        let mut sample_pts = Vec::with_capacity((nx + 1) * (ny + 1));
        for iy in 0..=ny {
            let y = y0 + (y1 - y0) * (iy as f64 / ny as f64);
            for ix in 0..=nx {
                let x = x0 + (x1 - x0) * (ix as f64 / nx as f64);
                sample_pts.push((x, y));
            }
        }

        let has_mesh = !dc.is_empty();
        let zs = if has_mesh {
            dc.drop_cutter_batch(&sample_pts, tool, allowance)
        } else {
            sample_pts
                .iter()
                .map(|&(x, y)| crate::importers::sample_model3d_z_mm(m3, x, y) + allowance)
                .collect()
        };

        let z_levels: Vec<f64> = if is_rough {
            let max_d = m3.relief_height_mm + m3.base_z_mm;
            compute_z_passes(m3.base_z_mm, max_d, tool.pass_depth_mm, tp.maintain_exact_stepdown)
        } else {
            vec![-(m3.base_z_mm + m3.relief_height_mm) - 1.0]
        };

        let dz_thresh = if is_rough { 0.25 } else { 0.12 };
        let simp_tol = if is_rough { 0.04 } else { 0.015 };

        for (li, &z_floor_level) in z_levels.iter().enumerate() {
            let mut prev_pos: Option<(f64, f64, f64)> = None;
            for iy in 0..=ny {
                let raw_row: Vec<(f64, f64, f64)> = if iy % 2 == 0 {
                    (0..=nx)
                        .map(|ix| {
                            let idx = iy * (nx + 1) + ix;
                            let (x, y) = sample_pts[idx];
                            let z = zs[idx].max(z_floor_level).min(0.0);
                            (x, y, z)
                        })
                        .collect()
                } else {
                    (0..=nx)
                        .rev()
                        .map(|ix| {
                            let idx = iy * (nx + 1) + ix;
                            let (x, y) = sample_pts[idx];
                            let z = zs[idx].max(z_floor_level).min(0.0);
                            (x, y, z)
                        })
                        .collect()
                };

                // Adaptively refine steep slopes / Z-level crossings against the exact 3D mesh
                let refined_row = if has_mesh {
                    let mut r = Vec::with_capacity(raw_row.len() + 32);
                    r.push(raw_row[0]);
                    for w in raw_row.windows(2) {
                        refine_3d_span(&mut r, w[0], w[1], z_floor_level, &dc, tool, allowance, dz_thresh, 4);
                    }
                    simplify_3d_polyline(&r, simp_tol)
                } else {
                    simplify_3d_polyline(&raw_row, simp_tol)
                };

                if li == z_levels.len() - 1 {
                    previews.push(refined_row.iter().map(|&(x, y, _)| (x, y)).collect());
                }

                let first = refined_row[0];
                if let Some(p_prev) = prev_pos {
                    push_feed(&mut moves, p_prev, first, &tp.id, tool.feed_rate_mm_min, &tool.id);
                } else {
                    push_rapid(&mut moves, (first.0, first.1, safe_z), (first.0, first.1, plunge_z), &tp.id, state.job.rapid_rate_mm_min, &tool.id);
                    push_feed(&mut moves, (first.0, first.1, plunge_z), first, &tp.id, tool.plunge_rate_mm_min, &tool.id);
                }

                for w in refined_row.windows(2) {
                    push_feed(&mut moves, w[0], w[1], &tp.id, tool.feed_rate_mm_min, &tool.id);
                }
                prev_pos = refined_row.last().copied();
            }
            if let Some(p_end) = prev_pos {
                push_rapid(&mut moves, p_end, (p_end.0, p_end.1, safe_z), &tp.id, state.job.rapid_rate_mm_min, &tool.id);
            }

            // Anti-aliased waterline contour pass for roughing Z-level boundary
            if is_rough {
                let dx_g = (x1 - x0) / nx as f64;
                let dy_g = (y1 - y0) / ny as f64;
                for contour in extract_heightfield_waterlines(x0, y0, dx_g, dy_g, nx, ny, &zs, z_floor_level + 0.05) {
                    if li == z_levels.len() - 1 {
                        previews.push(contour.clone());
                    }
                    trace_polyline_at_z(&mut moves, &contour, z_floor_level, &state.job, tool, tp, None);
                }
            }
        }

        // Anti-aliased 3D Waterline / Edge-Following Finishing Passes:
        // Extracts sub-pixel Marching Squares iso-contours across the 3D heightfield, smooths them,
        // and projects each point back onto the exact 3D mesh drop-cutter so long angled edges have zero stair-stepping.
        if !is_rough {
            let dx_g = (x1 - x0) / nx as f64;
            let dy_g = (y1 - y0) / ny as f64;
            let z_top = -m3.base_z_mm;
            let z_bot = -(m3.base_z_mm + m3.relief_height_mm);
            let n_wl = ((m3.relief_height_mm / (tool.diameter_mm * 0.28).clamp(0.4, 1.4)).ceil() as usize).clamp(3, 14);
            for wi in 1..n_wl {
                let z_lvl = z_top + (z_bot - z_top) * (wi as f64 / n_wl as f64);
                for contour in extract_heightfield_waterlines(x0, y0, dx_g, dy_g, nx, ny, &zs, z_lvl) {
                    previews.push(contour.clone());
                    let pts_3d: Vec<(f64, f64, f64)> = contour
                        .iter()
                        .map(|&(px, py)| {
                            let z = if has_mesh {
                                dc.drop_cutter_single(px, py, tool, allowance).min(0.0)
                            } else {
                                z_lvl.min(0.0)
                            };
                            (px, py, z)
                        })
                        .collect();
                    let simp_3d = simplify_3d_polyline(&pts_3d, 0.015);
                    trace_polyline_3d(&mut moves, &simp_3d, &state.job, tool, tp);
                }
            }
        }
    }

    let warn = if moves.is_empty() {
        "No 3D model selected for 3D toolpath.".into()
    } else {
        String::new()
    };
    (moves, previews, warn)
}

pub fn calculate_toolpath(tp: &mut Toolpath, state: &ProjectState) {
    let tool = state
        .tools
        .iter()
        .find(|t| t.id == tp.tool_id)
        .or_else(|| state.tools.first())
        .cloned()
        .unwrap_or_default();

    let (moves, previews, warn) = match tp.kind.as_str() {
        "profile" => generate_profile_toolpath(tp, state, &tool),
        "pocket" => generate_pocket_toolpath(tp, state, &tool),
        "vcarve" | "carve25d" => generate_vcarve_toolpath(tp, state, &tool),
        "drill" => generate_drill_toolpath(tp, state, &tool),
        "rough3d" | "finish3d" => generate_3d_toolpath(tp, state, &tool),
        _ => (Vec::new(), Vec::new(), format!("Unknown toolpath kind: {}", tp.kind)),
    };

    let mut cut_len = 0.0;
    let mut est_sec = 0.0;
    for m in &moves {
        let d = ((m.x1 - m.x0).powi(2) + (m.y1 - m.y0).powi(2) + (m.z1 - m.z0).powi(2)).sqrt();
        if !m.rapid {
            cut_len += d;
        }
        let rate = m.feed_rate.max(10.0);
        est_sec += (d / rate) * 60.0 + m.dwell_sec;
    }

    tp.moves = moves;
    tp.preview_polylines = previews;
    tp.cut_length_mm = cut_len;
    tp.est_seconds = est_sec * state.job.time_scale_factor.max(1.0);
    tp.warning = warn;
    tp.status = if tp.moves.is_empty() {
        "Warning".into()
    } else {
        "Calculated".into()
    };
}

pub fn recalculate_all_toolpaths(state: &mut ProjectState) {
    let snap = state.clone();
    for tp in &mut state.toolpaths {
        calculate_toolpath(tp, &snap);
    }
}
