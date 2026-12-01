//! Multi-dialect G-code / OpenSBP post-processor.

use crate::models::{MoveSegment, ProjectState, ToolBit, MM_PER_INCH};

#[derive(Debug, Clone, Copy)]
pub struct DialectInfo {
    pub id: &'static str,
    pub name: &'static str,
    pub extension: &'static str,
    pub unit: &'static str,
    pub notes: &'static str,
    pub supports_m6: bool,
    pub is_shopbot: bool,
}

pub const DIALECTS: &[DialectInfo] = &[
    DialectInfo {
        id: "grbl_mm",
        name: "GRBL 1.1 (mm)",
        extension: "gcode",
        unit: "mm",
        notes: "Standard GRBL 1.1 / grblHAL / FluidNC metric G-code (G21 G90 G17).",
        supports_m6: false,
        is_shopbot: false,
    },
    DialectInfo {
        id: "grbl_inch",
        name: "GRBL 1.1 (inch)",
        extension: "gcode",
        unit: "in",
        notes: "Standard GRBL 1.1 inch G-code (G20 G90 G17).",
        supports_m6: false,
        is_shopbot: false,
    },
    DialectInfo {
        id: "fluidnc",
        name: "FluidNC / ESP32 (mm)",
        extension: "gcode",
        unit: "mm",
        notes: "FluidNC metric G-code with optional M6 tool-change comment.",
        supports_m6: true,
        is_shopbot: false,
    },
    DialectInfo {
        id: "linuxcnc",
        name: "LinuxCNC / EMC2 (mm)",
        extension: "ngc",
        unit: "mm",
        notes: "LinuxCNC metric RS274NGC post (G21 G90 G64 P0.05).",
        supports_m6: true,
        is_shopbot: false,
    },
    DialectInfo {
        id: "mach3",
        name: "Mach3 / Mach4 (mm)",
        extension: "tap",
        unit: "mm",
        notes: "Mach3 / Mach4 metric post with T# M6 tool changes.",
        supports_m6: true,
        is_shopbot: false,
    },
    DialectInfo {
        id: "marlin",
        name: "Marlin CNC (mm)",
        extension: "gcode",
        unit: "mm",
        notes: "Marlin firmware CNC post (M3/M5, G0/G1, G4 S).",
        supports_m6: false,
        is_shopbot: false,
    },
    DialectInfo {
        id: "shopbot",
        name: "ShopBot OpenSBP (mm)",
        extension: "sbp",
        unit: "mm",
        notes: "ShopBot OpenSBP command format (M3 / J3 / MS).",
        supports_m6: true,
        is_shopbot: true,
    },
];

pub fn get_dialect(id: &str) -> &'static DialectInfo {
    DIALECTS.iter().find(|d| d.id == id).unwrap_or(&DIALECTS[0])
}

#[derive(Debug, Clone, Default)]
pub struct GCodeResult {
    pub files: Vec<(String, String)>,
    pub line_count: usize,
    pub est_seconds: f64,
    pub bounds_min: (f64, f64, f64),
    pub bounds_max: (f64, f64, f64),
    pub unit: String,
    pub warnings: Vec<String>,
}

impl GCodeResult {
    pub fn primary_text(&self) -> &str {
        self.files.first().map(|(_, s)| s.as_str()).unwrap_or("")
    }
}

fn datum_origin_mm(state: &ProjectState) -> (f64, f64) {
    let w = state.job.width_mm;
    let h = state.job.height_mm;
    match state.job.xy_datum.as_str() {
        "top_left" => (0.0, h),
        "top_right" => (w, h),
        "bottom_right" => (w, 0.0),
        "center" => (0.5 * w, 0.5 * h),
        _ => (0.0, 0.0),
    }
}

fn convert_xyz(
    x_mm: f64,
    y_mm: f64,
    z_mm: f64,
    ox: f64,
    oy: f64,
    z_zero: &str,
    thickness: f64,
    scale: f64,
) -> (f64, f64, f64) {
    let x = (x_mm - ox) * scale;
    let y = (y_mm - oy) * scale;
    let z_adj = if z_zero == "bed" { z_mm + thickness } else { z_mm };
    (x, y, z_adj * scale)
}

fn slug(name: &str) -> String {
    let clean: String = name
        .trim()
        .chars()
        .map(|c| if c.is_ascii_alphanumeric() || c == '-' || c == '_' { c } else { '_' })
        .collect();
    let trimmed = clean.trim_matches('_');
    if trimmed.is_empty() {
        "carveforge".into()
    } else {
        trimmed.into()
    }
}

fn apply_line_numbers(lines: Vec<String>, enabled: bool) -> Vec<String> {
    if !enabled {
        return lines;
    }
    let mut n = 10usize;
    lines
        .into_iter()
        .map(|ln| {
            let s = ln.trim();
            if s.is_empty() || s.starts_with('(') || s.starts_with(';') || s.starts_with('%') || s.starts_with('\'') {
                ln
            } else {
                let out = format!("N{n} {ln}");
                n += 10;
                out
            }
        })
        .collect()
}

fn build_program_lines(
    state: &ProjectState,
    dialect: &DialectInfo,
    tp_items: &[(&str, &str, Option<&ToolBit>, &[MoveSegment])],
) -> (Vec<String>, (f64, f64, f64), (f64, f64, f64)) {
    let post = &state.post;
    let job = &state.job;
    let scale = if dialect.unit == "in" { 1.0 / MM_PER_INCH } else { 1.0 };
    let (ox, oy) = datum_origin_mm(state);
    let z_off = if job.z_zero == "bed" { job.thickness_mm } else { 0.0 };
    let safe_z = (job.safe_z_mm + z_off) * scale;
    let home_z = (job.home_z_mm + z_off) * scale;
    let prec = if dialect.unit == "in" { 4 } else { 3 };

    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut min_z = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    let mut max_z = f64::NEG_INFINITY;

    let mut track = |x: f64, y: f64, z: f64| {
        min_x = min_x.min(x);
        min_y = min_y.min(y);
        min_z = min_z.min(z);
        max_x = max_x.max(x);
        max_y = max_y.max(y);
        max_z = max_z.max(z);
    };

    let mut lines: Vec<String> = Vec::new();
    let cmt = |msg: &str| -> String {
        if dialect.is_shopbot {
            format!("' {msg}")
        } else if dialect.id == "marlin" {
            format!("; {msg}")
        } else {
            format!("({msg})")
        }
    };

    if post.include_comments {
        lines.push(cmt(&format!("CarveForge G-Code — Project: {}", state.name)));
        lines.push(cmt(&format!(
            "Post: {} | Stock: {:.1}x{:.1}x{:.1} mm | Datum: {} | Z-Zero: {}",
            dialect.name, job.width_mm, job.height_mm, job.thickness_mm, job.xy_datum, job.z_zero
        )));
    }

    if !post.custom_header.trim().is_empty() {
        for ln in post.custom_header.lines() {
            lines.push(ln.to_string());
        }
    }

    if dialect.is_shopbot {
        lines.push("SA".into());
        lines.push("IF %(25)=1 THEN GOTO UNIT_ERROR".into());
        lines.push(format!("JZ,{:.*}", prec, safe_z));
    } else {
        let unit_code = if dialect.unit == "in" { "G20" } else { "G21" };
        if dialect.id == "linuxcnc" {
            lines.push(format!("{unit_code} G90 G17 G40 G49 G64 P0.05"));
        } else {
            lines.push(format!("{unit_code} G90 G17"));
        }
        lines.push("G94".into());
        lines.push(format!("G0 Z{:.*}", prec, safe_z));
    }

    let mut last_tool_num: Option<i32> = None;

    for &(tp_name, tp_kind, tool_opt, moves) in tp_items {
        if post.include_comments {
            lines.push(cmt(&format!("Toolpath: {tp_name} [{tp_kind}]")));
        }
        if let Some(tool) = tool_opt {
            if last_tool_num != Some(tool.tool_number) {
                if dialect.is_shopbot {
                    lines.push(format!("' Tool T{}: {}", tool.tool_number, tool.name));
                    lines.push(format!("MS,{:.1},{:.1}", tool.feed_rate_mm_min * scale / 60.0, tool.plunge_rate_mm_min * scale / 60.0));
                } else {
                    if dialect.supports_m6 {
                        lines.push(format!("T{} M6", tool.tool_number));
                    } else if post.include_comments {
                        lines.push(cmt(&format!("Tool T{}: {}", tool.tool_number, tool.name)));
                    }
                    if post.spindle_control {
                        lines.push(format!("M3 S{}", tool.spindle_rpm.max(1000)));
                    }
                }
                last_tool_num = Some(tool.tool_number);
            }
        }

        if !dialect.is_shopbot {
            match post.coolant.as_str() {
                "mist" => lines.push("M7".into()),
                "flood" => lines.push("M8".into()),
                _ => {}
            }
        }

        let mut last_feed: Option<f64> = None;
        for mv in moves {
            let (x1, y1, z1) = convert_xyz(mv.x1, mv.y1, mv.z1, ox, oy, &job.z_zero, job.thickness_mm, scale);
            track(x1, y1, z1);
            if dialect.is_shopbot {
                if mv.rapid {
                    lines.push(format!("J3,{:.*},{:.*},{:.*}", prec, x1, prec, y1, prec, z1));
                } else {
                    lines.push(format!("M3,{:.*},{:.*},{:.*}", prec, x1, prec, y1, prec, z1));
                }
            } else if mv.rapid {
                lines.push(format!("G0 X{:.* } Y{:.* } Z{:.*}", prec, x1, prec, y1, prec, z1).replace("  ", " "));
            } else {
                let feed = (mv.feed_rate * scale).max(1.0);
                let feed_changed = last_feed.map_or(true, |lf| (lf - feed).abs() > 0.5);
                if feed_changed {
                    lines.push(format!("G1 X{:.*} Y{:.*} Z{:.*} F{:.1}", prec, x1, prec, y1, prec, z1, feed));
                    last_feed = Some(feed);
                } else {
                    lines.push(format!("G1 X{:.*} Y{:.*} Z{:.*}", prec, x1, prec, y1, prec, z1));
                }
            }
            if mv.dwell_sec > 0.0 {
                if dialect.is_shopbot {
                    lines.push(format!("PAUSE {:.2}", mv.dwell_sec));
                } else if dialect.id == "marlin" {
                    lines.push(format!("G4 S{:.2}", mv.dwell_sec));
                } else {
                    lines.push(format!("G4 P{:.2}", mv.dwell_sec));
                }
            }
        }
    }

    if dialect.is_shopbot {
        lines.push(format!("JZ,{:.*}", prec, home_z));
        lines.push("J2,0.0,0.0".into());
        lines.push("END".into());
    } else {
        lines.push(format!("G0 Z{:.*}", prec, home_z));
        if post.coolant != "none" {
            lines.push("M9".into());
        }
        if post.spindle_control {
            lines.push("M5".into());
        }
        lines.push("G0 X0 Y0".into());
        lines.push("M2".into());
    }

    if !post.custom_footer.trim().is_empty() {
        for ln in post.custom_footer.lines() {
            lines.push(ln.to_string());
        }
    }

    let lines = apply_line_numbers(lines, post.include_line_numbers);
    let bmin = if min_x.is_finite() { (min_x, min_y, min_z) } else { (0.0, 0.0, 0.0) };
    let bmax = if max_x.is_finite() { (max_x, max_y, max_z) } else { (0.0, 0.0, 0.0) };
    (lines, bmin, bmax)
}

pub fn generate_gcode(state: &ProjectState) -> GCodeResult {
    let dialect = get_dialect(&state.post.dialect);
    let base = slug(&state.name);
    let mut res = GCodeResult {
        unit: dialect.unit.to_string(),
        ..GCodeResult::default()
    };

    let active_tps: Vec<(&str, &str, Option<&ToolBit>, &[MoveSegment], f64)> = state
        .toolpaths
        .iter()
        .filter(|tp| tp.enabled && !tp.moves.is_empty())
        .map(|tp| {
            let tool = state.tools.iter().find(|t| t.id == tp.tool_id);
            (tp.name.as_str(), tp.kind.as_str(), tool, tp.moves.as_slice(), tp.est_seconds)
        })
        .collect();

    if active_tps.is_empty() {
        res.warnings.push("No enabled toolpaths with computed moves.".into());
        return res;
    }

    res.est_seconds = active_tps.iter().map(|t| t.4).sum();

    if state.post.split_by_tool {
        for (i, &(name, kind, tool, moves, _)) in active_tps.iter().enumerate() {
            let items = vec![(name, kind, tool, moves)];
            let (lines, bmin, bmax) = build_program_lines(state, dialect, &items);
            res.line_count += lines.len();
            if i == 0 {
                res.bounds_min = bmin;
                res.bounds_max = bmax;
            }
            let fname = format!("{}_{:02}_{}.{}", base, i + 1, slug(name), dialect.extension);
            res.files.push((fname, lines.join("\n") + "\n"));
        }
    } else {
        let items: Vec<_> = active_tps
            .iter()
            .map(|&(n, k, t, m, _)| (n, k, t, m))
            .collect();
        let (lines, bmin, bmax) = build_program_lines(state, dialect, &items);
        res.bounds_min = bmin;
        res.bounds_max = bmax;
        res.line_count = lines.len();

        let split_n = state.post.tape_split_lines;
        if split_n > 20 && lines.len() > split_n {
            for (part, chunk) in lines.chunks(split_n).enumerate() {
                let fname = format!("{}_part{:02}.{}", base, part + 1, dialect.extension);
                res.files.push((fname, chunk.join("\n") + "\n"));
            }
        } else {
            let fname = format!("{}.{}", base, dialect.extension);
            res.files.push((fname, lines.join("\n") + "\n"));
        }
    }

    res
}
