//! Core data models, unit conversions, default tool library, demo project, and JSON serialization.

use serde::{Deserialize, Serialize};
use uuid::Uuid;

pub const MM_PER_INCH: f64 = 25.4;

pub fn new_id(prefix: &str) -> String {
    let hex = Uuid::new_v4().simple().to_string();
    format!("{}_{}", prefix, &hex[..8])
}

pub fn to_display_units(mm: f64, unit: &str) -> f64 {
    if unit == "in" {
        mm / MM_PER_INCH
    } else {
        mm
    }
}

pub fn from_display_units(val: f64, unit: &str) -> f64 {
    if unit == "in" {
        val * MM_PER_INCH
    } else {
        val
    }
}

pub fn format_length(mm: f64, unit: &str) -> String {
    if unit == "in" {
        format!("{:.3} in", mm / MM_PER_INCH)
    } else {
        format!("{:.2} mm", mm)
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct JobSetup {
    pub width_mm: f64,
    pub height_mm: f64,
    pub thickness_mm: f64,
    pub unit: String,      // "mm" or "in"
    pub z_zero: String,    // "surface" or "bed"
    pub xy_datum: String,  // "bottom_left", "top_left", "top_right", "bottom_right", "center"
    pub material: String,  // "walnut", "maple", "mdf", "acrylic", "aluminum"
    pub safe_z_mm: f64,    // Clearance Z1 (SAFEZ)
    pub plunge_z_mm: f64,  // Rapid plunge gap Z2 (<= safe_z_mm)
    pub home_z_mm: f64,
    pub rapid_rate_mm_min: f64,
    pub time_scale_factor: f64,
}

impl Default for JobSetup {
    fn default() -> Self {
        Self {
            width_mm: 300.0,
            height_mm: 200.0,
            thickness_mm: 18.0,
            unit: "mm".into(),
            z_zero: "surface".into(),
            xy_datum: "bottom_left".into(),
            material: "walnut".into(),
            safe_z_mm: 6.0,
            plunge_z_mm: 2.0,
            home_z_mm: 20.0,
            rapid_rate_mm_min: 3500.0,
            time_scale_factor: 1.35,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct ToolBit {
    pub id: String,
    pub name: String,
    pub kind: String, // "end_mill", "ball_nose", "v_bit", "engraving", "drill"
    pub diameter_mm: f64,
    pub v_angle_deg: f64,
    pub flutes: i32,
    pub pass_depth_mm: f64,
    pub stepover_pct: f64,
    pub feed_rate_mm_min: f64,
    pub plunge_rate_mm_min: f64,
    pub spindle_rpm: i32,
    pub tool_number: i32,
}

impl Default for ToolBit {
    fn default() -> Self {
        Self {
            id: new_id("tool"),
            name: "End Mill".into(),
            kind: "end_mill".into(),
            diameter_mm: 6.0,
            v_angle_deg: 90.0,
            flutes: 2,
            pass_depth_mm: 2.5,
            stepover_pct: 40.0,
            feed_rate_mm_min: 1200.0,
            plunge_rate_mm_min: 400.0,
            spindle_rpm: 16000,
            tool_number: 1,
        }
    }
}

impl ToolBit {
    pub fn chip_load_mm(&self) -> f64 {
        self.feed_rate_mm_min / ((self.spindle_rpm.max(1) as f64) * (self.flutes.max(1) as f64))
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct Shape {
    pub id: String,
    pub name: String,
    pub kind: String, // "rect", "circle", "ellipse", "polygon", "polyline", "text"
    pub x: f64,
    pub y: f64,
    pub width: f64,
    pub height: f64,
    pub rotation_deg: f64,
    pub corner_radius: f64,
    pub sides: usize,
    pub star_inner_ratio: f64,
    pub points: Vec<Vec<(f64, f64)>>,
    pub closed: bool,
    pub text: String,
    pub text_style: String, // "outline" or "stroke"
    pub font_size_mm: f64,
    pub letter_spacing: f64,
    pub layer: String,
    pub visible: bool,
    pub locked: bool,
}

impl Default for Shape {
    fn default() -> Self {
        Self {
            id: new_id("shp"),
            name: "Shape".into(),
            kind: "rect".into(),
            x: 0.0,
            y: 0.0,
            width: 60.0,
            height: 40.0,
            rotation_deg: 0.0,
            corner_radius: 0.0,
            sides: 6,
            star_inner_ratio: 1.0,
            points: Vec::new(),
            closed: true,
            text: "CARVE".into(),
            text_style: "outline".into(),
            font_size_mm: 24.0,
            letter_spacing: 1.1,
            layer: "Default".into(),
            visible: true,
            locked: false,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct Model3D {
    pub id: String,
    pub name: String,
    pub source_path: String,
    pub x: f64,
    pub y: f64,
    pub width: f64,
    pub height: f64,
    pub relief_height_mm: f64,
    pub base_z_mm: f64,
    pub rotation_deg: f64,
    pub rot_x_deg: i32,
    pub rot_y_deg: i32,
    pub rot_z_deg: i32,
    pub orient_matrix: [i32; 9],
    pub raw_scale: f64,
    pub mesh_vertices: Vec<[f64; 3]>,
    pub mesh_faces: Vec<[usize; 3]>,
    pub grid_nx: usize,
    pub grid_ny: usize,
    pub grid_z: Vec<f64>,
    pub triangle_count: usize,
    pub visible: bool,
}

impl Default for Model3D {
    fn default() -> Self {
        Self {
            id: new_id("m3d"),
            name: "3D Model".into(),
            source_path: String::new(),
            x: 150.0,
            y: 100.0,
            width: 100.0,
            height: 100.0,
            relief_height_mm: 10.0,
            base_z_mm: 0.0,
            rotation_deg: 0.0,
            rot_x_deg: 0,
            rot_y_deg: 0,
            rot_z_deg: 0,
            orient_matrix: [1, 0, 0, 0, 1, 0, 0, 0, 1],
            raw_scale: 1.0,
            mesh_vertices: Vec::new(),
            mesh_faces: Vec::new(),
            grid_nx: 0,
            grid_ny: 0,
            grid_z: Vec::new(),
            triangle_count: 0,
            visible: true,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct MoveSegment {
    pub x0: f64,
    pub y0: f64,
    pub z0: f64,
    pub x1: f64,
    pub y1: f64,
    pub z1: f64,
    pub rapid: bool,
    pub feed_rate: f64,
    pub toolpath_id: String,
    pub dwell_sec: f64,
    pub tool_id: Option<String>,
}

impl Default for MoveSegment {
    fn default() -> Self {
        Self {
            x0: 0.0,
            y0: 0.0,
            z0: 0.0,
            x1: 0.0,
            y1: 0.0,
            z1: 0.0,
            rapid: false,
            feed_rate: 1200.0,
            toolpath_id: String::new(),
            dwell_sec: 0.0,
            tool_id: None,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct Toolpath {
    pub id: String,
    pub name: String,
    pub kind: String, // "profile", "pocket", "carve25d", "vcarve", "drill", "rough3d", "finish3d"
    pub tool_id: String,
    pub shape_ids: Vec<String>,
    pub model_ids: Vec<String>,
    pub enabled: bool,
    pub start_depth_mm: f64,
    pub cut_depth_mm: f64,
    pub maintain_exact_stepdown: bool,
    // Profile options
    pub profile_side: String, // "outside", "inside", "on"
    pub direction: String,    // "climb", "conventional"
    pub allowance_mm: f64,
    pub use_last_pass: bool,
    pub last_pass_allowance_mm: f64,
    pub last_pass_reverse: bool,
    pub add_tabs: bool,
    pub tab_count: usize,
    pub tab_width_mm: f64,
    pub tab_height_mm: f64,
    pub tab_3d: bool,
    pub ramp_in: bool,
    pub ramp_distance_mm: f64,
    // Pocket options
    pub pocket_pattern: String, // "offset", "raster"
    pub raster_angle_deg: f64,
    pub profile_pass: String, // "first", "last", "none"
    pub area_clear_tool_id: Option<String>,
    // 2.5D / V-Carve options
    pub use_flat_depth: bool,
    pub flat_depth_mm: f64,
    // 3D Relief options
    pub allowance_3d_mm: f64,
    // Drill options
    pub peck_drill: bool,
    pub peck_depth_mm: f64,
    pub peck_retract_mode: String, // "start", "previous"
    pub retract_gap_mm: f64,
    pub dwell_sec: f64,
    // Computed output (not serialized)
    #[serde(skip)]
    pub moves: Vec<MoveSegment>,
    #[serde(skip)]
    pub preview_polylines: Vec<Vec<(f64, f64)>>,
    pub est_seconds: f64,
    pub cut_length_mm: f64,
    pub status: String,
    pub warning: String,
}

impl Default for Toolpath {
    fn default() -> Self {
        Self {
            id: new_id("tp"),
            name: "Toolpath".into(),
            kind: "profile".into(),
            tool_id: "tool_em_6mm".into(),
            shape_ids: Vec::new(),
            model_ids: Vec::new(),
            enabled: true,
            start_depth_mm: 0.0,
            cut_depth_mm: 4.0,
            maintain_exact_stepdown: false,
            profile_side: "outside".into(),
            direction: "climb".into(),
            allowance_mm: 0.0,
            use_last_pass: false,
            last_pass_allowance_mm: 0.5,
            last_pass_reverse: false,
            add_tabs: false,
            tab_count: 4,
            tab_width_mm: 6.0,
            tab_height_mm: 2.0,
            tab_3d: true,
            ramp_in: false,
            ramp_distance_mm: 12.0,
            pocket_pattern: "offset".into(),
            raster_angle_deg: 0.0,
            profile_pass: "last".into(),
            area_clear_tool_id: None,
            use_flat_depth: false,
            flat_depth_mm: 3.0,
            allowance_3d_mm: 0.8,
            peck_drill: false,
            peck_depth_mm: 3.0,
            peck_retract_mode: "start".into(),
            retract_gap_mm: 1.5,
            dwell_sec: 0.0,
            moves: Vec::new(),
            preview_polylines: Vec::new(),
            est_seconds: 0.0,
            cut_length_mm: 0.0,
            status: "Calculated".into(),
            warning: String::new(),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct PostProcessorConfig {
    pub dialect: String,
    pub include_comments: bool,
    pub include_line_numbers: bool,
    pub coolant: String, // "none", "mist", "flood"
    pub spindle_control: bool,
    pub split_by_tool: bool,
    pub tape_split_lines: usize,
    pub custom_header: String,
    pub custom_footer: String,
}

impl Default for PostProcessorConfig {
    fn default() -> Self {
        Self {
            dialect: "grbl_mm".into(),
            include_comments: true,
            include_line_numbers: false,
            coolant: "none".into(),
            spindle_control: true,
            split_by_tool: false,
            tape_split_lines: 0,
            custom_header: String::new(),
            custom_footer: String::new(),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct ProjectState {
    pub name: String,
    pub job: JobSetup,
    pub tools: Vec<ToolBit>,
    pub shapes: Vec<Shape>,
    pub models3d: Vec<Model3D>,
    pub toolpaths: Vec<Toolpath>,
    pub post: PostProcessorConfig,
    #[serde(skip)]
    pub selected_shape_ids: Vec<String>,
    #[serde(skip)]
    pub selected_model3d_id: Option<String>,
    #[serde(skip)]
    pub selected_toolpath_id: Option<String>,
    pub hidden_layers: Vec<String>,
}

impl Default for ProjectState {
    fn default() -> Self {
        Self {
            name: "Studio Sign Demo".into(),
            job: JobSetup::default(),
            tools: default_tools(),
            shapes: Vec::new(),
            models3d: Vec::new(),
            toolpaths: Vec::new(),
            post: PostProcessorConfig::default(),
            selected_shape_ids: Vec::new(),
            selected_model3d_id: None,
            selected_toolpath_id: None,
            hidden_layers: Vec::new(),
        }
    }
}

pub fn default_tools() -> Vec<ToolBit> {
    vec![
        ToolBit {
            id: "tool_em_6mm".into(),
            name: "6 mm End Mill (2F)".into(),
            kind: "end_mill".into(),
            diameter_mm: 6.0,
            v_angle_deg: 90.0,
            flutes: 2,
            pass_depth_mm: 3.0,
            stepover_pct: 45.0,
            feed_rate_mm_min: 1500.0,
            plunge_rate_mm_min: 450.0,
            spindle_rpm: 16000,
            tool_number: 1,
        },
        ToolBit {
            id: "tool_em_3mm".into(),
            name: "1/8\" (3.175 mm) End Mill".into(),
            kind: "end_mill".into(),
            diameter_mm: 3.175,
            v_angle_deg: 90.0,
            flutes: 2,
            pass_depth_mm: 2.0,
            stepover_pct: 40.0,
            feed_rate_mm_min: 1100.0,
            plunge_rate_mm_min: 350.0,
            spindle_rpm: 18000,
            tool_number: 2,
        },
        ToolBit {
            id: "tool_v90".into(),
            name: "90° V-Bit (12.7 mm)".into(),
            kind: "v_bit".into(),
            diameter_mm: 12.7,
            v_angle_deg: 90.0,
            flutes: 2,
            pass_depth_mm: 2.5,
            stepover_pct: 15.0,
            feed_rate_mm_min: 1300.0,
            plunge_rate_mm_min: 400.0,
            spindle_rpm: 18000,
            tool_number: 3,
        },
        ToolBit {
            id: "tool_v60".into(),
            name: "60° V-Bit (12.7 mm)".into(),
            kind: "v_bit".into(),
            diameter_mm: 12.7,
            v_angle_deg: 60.0,
            flutes: 2,
            pass_depth_mm: 2.0,
            stepover_pct: 12.0,
            feed_rate_mm_min: 1100.0,
            plunge_rate_mm_min: 360.0,
            spindle_rpm: 18000,
            tool_number: 4,
        },
        ToolBit {
            id: "tool_bn_3mm".into(),
            name: "3.175 mm Ball Nose".into(),
            kind: "ball_nose".into(),
            diameter_mm: 3.175,
            v_angle_deg: 90.0,
            flutes: 2,
            pass_depth_mm: 1.5,
            stepover_pct: 12.0,
            feed_rate_mm_min: 1200.0,
            plunge_rate_mm_min: 380.0,
            spindle_rpm: 18000,
            tool_number: 5,
        },
        ToolBit {
            id: "tool_drill_5mm".into(),
            name: "5 mm Brad Point Drill".into(),
            kind: "drill".into(),
            diameter_mm: 5.0,
            v_angle_deg: 90.0,
            flutes: 2,
            pass_depth_mm: 4.0,
            stepover_pct: 50.0,
            feed_rate_mm_min: 600.0,
            plunge_rate_mm_min: 320.0,
            spindle_rpm: 10000,
            tool_number: 6,
        },
    ]
}

const EMBEDDED_DEFAULT_SVG: &str = include_str!("../examples/Default_Cut.svg");

fn load_default_demo_svg_text() -> String {
    if let Ok(exe) = std::env::current_exe() {
        if let Some(dir) = exe.parent() {
            let p = dir.join("examples").join("Default_Cut.svg");
            if let Ok(s) = std::fs::read_to_string(&p) {
                return s;
            }
        }
    }
    if let Ok(s) = std::fs::read_to_string("examples/Default_Cut.svg") {
        return s;
    }
    EMBEDDED_DEFAULT_SVG.to_string()
}

pub fn create_demo_project() -> ProjectState {
    let job = JobSetup {
        width_mm: 400.0,
        height_mm: 250.0,
        thickness_mm: 18.0,
        unit: "mm".into(),
        z_zero: "surface".into(),
        xy_datum: "bottom_left".into(),
        material: "walnut".into(),
        safe_z_mm: 6.0,
        plunge_z_mm: 2.0,
        home_z_mm: 20.0,
        ..JobSetup::default()
    };

    let svg_text = load_default_demo_svg_text();
    let shapes = crate::importers::import_svg_str(&svg_text, job.width_mm, job.height_mm)
        .unwrap_or_default();

    // Classify imported Default_Cut.svg vectors into demo toolpaths
    let mut outer_ids = Vec::new();
    let mut pocket_ids = Vec::new();
    let mut hole_ids = Vec::new();
    let mut carve_ids = Vec::new();

    for s in &shapes {
        if s.name == "rect1" {
            outer_ids.push(s.id.clone());
        } else if s.name == "rect1-8" {
            pocket_ids.push(s.id.clone());
        } else if s.name.starts_with("path2") {
            hole_ids.push(s.id.clone());
        } else {
            carve_ids.push(s.id.clone());
        }
    }

    let mut toolpaths = Vec::new();
    if !pocket_ids.is_empty() {
        toolpaths.push(Toolpath {
            id: "tp_pocket".into(),
            name: "Pocket Recess".into(),
            kind: "pocket".into(),
            tool_id: "tool_em_6mm".into(),
            shape_ids: pocket_ids,
            cut_depth_mm: 2.5,
            pocket_pattern: "offset".into(),
            ..Toolpath::default()
        });
    }
    if !carve_ids.is_empty() {
        toolpaths.push(Toolpath {
            id: "tp_vcarve".into(),
            name: "2.5D Carve Artwork".into(),
            kind: "carve25d".into(),
            tool_id: "tool_v60".into(),
            shape_ids: carve_ids,
            start_depth_mm: 2.5,
            cut_depth_mm: 3.5,
            use_flat_depth: true,
            flat_depth_mm: 3.0,
            ..Toolpath::default()
        });
    }
    if !hole_ids.is_empty() {
        toolpaths.push(Toolpath {
            id: "tp_drill".into(),
            name: "Mounting Holes".into(),
            kind: "drill".into(),
            tool_id: "tool_drill_5mm".into(),
            shape_ids: hole_ids,
            cut_depth_mm: 12.0,
            peck_drill: true,
            peck_depth_mm: 4.0,
            ..Toolpath::default()
        });
    }
    if !outer_ids.is_empty() {
        toolpaths.push(Toolpath {
            id: "tp_profile".into(),
            name: "Outer Cutout Profile".into(),
            kind: "profile".into(),
            tool_id: "tool_em_6mm".into(),
            shape_ids: outer_ids,
            cut_depth_mm: 18.0,
            profile_side: "outside".into(),
            add_tabs: true,
            tab_count: 4,
            tab_width_mm: 6.0,
            tab_height_mm: 2.5,
            ..Toolpath::default()
        });
    }

    let sel_shape = shapes.first().map(|s| vec![s.id.clone()]).unwrap_or_default();
    let sel_tp = toolpaths.first().map(|t| t.id.clone());

    ProjectState {
        name: "Default Cut Demo".into(),
        job,
        tools: default_tools(),
        shapes,
        models3d: Vec::new(),
        toolpaths,
        post: PostProcessorConfig {
            dialect: "grbl_mm".into(),
            ..PostProcessorConfig::default()
        },
        selected_shape_ids: sel_shape,
        selected_model3d_id: None,
        selected_toolpath_id: sel_tp,
        hidden_layers: Vec::new(),
    }
}

pub fn create_blank_project() -> ProjectState {
    ProjectState {
        name: "Untitled Project".into(),
        job: JobSetup::default(),
        tools: default_tools(),
        shapes: Vec::new(),
        models3d: Vec::new(),
        toolpaths: Vec::new(),
        post: PostProcessorConfig::default(),
        selected_shape_ids: Vec::new(),
        selected_model3d_id: None,
        selected_toolpath_id: None,
        hidden_layers: Vec::new(),
    }
}

pub fn project_to_json(state: &ProjectState) -> Result<String, serde_json::Error> {
    serde_json::to_string_pretty(state)
}

pub fn project_from_json(raw: &str) -> Result<ProjectState, serde_json::Error> {
    let mut state: ProjectState = serde_json::from_str(raw)?;
    if state.tools.is_empty() {
        state.tools = default_tools();
    }
    state.selected_shape_ids = state.shapes.first().map(|s| vec![s.id.clone()]).unwrap_or_default();
    state.selected_model3d_id = state.models3d.first().map(|m| m.id.clone());
    state.selected_toolpath_id = state.toolpaths.first().map(|tp| tp.id.clone());
    Ok(state)
}

pub fn clone_state_for_undo(state: &ProjectState) -> ProjectState {
    let mut snap = state.clone();
    for tp in &mut snap.toolpaths {
        tp.moves.clear();
        tp.preview_polylines.clear();
    }
    snap
}
