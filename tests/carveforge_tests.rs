//! Comprehensive integration test suite for CarveForge (Rust).

use std::fs;
use std::path::PathBuf;
use std::thread;
use std::time::{Duration, Instant};

use carveforge::gcode::{generate_gcode, DIALECTS};
use carveforge::geometry::{calculate_toolpath, recalculate_all_toolpaths};
use carveforge::importers::{
    import_3d_model_file, import_dxf_file, import_svg_file, reset_3d_model_orientation,
    rotate_3d_model, sample_model3d_z_mm,
};
use carveforge::mesh3d::MeshDropCutter;
use carveforge::models::{
    clone_state_for_undo, create_demo_project, from_display_units, new_id, project_from_json,
    project_to_json, to_display_units, ToolBit, Toolpath,
};
use carveforge::sender::{
    list_serial_ports, parse_status_report, prepare_gcode_lines, strip_gcode_line, CNCController,
    MachineStatus, VIRTUAL_PORT,
};
use carveforge::sim_volume::{
    build_zmap_rgba32f, generate_material_texture, generate_ssao_kernel_and_noise,
    pack_tool_segments, DualContouringSDF, UndercutSweepSegment,
};

fn temp_file(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("carveforge_test_{}", new_id("tmp")));
    fs::create_dir_all(&dir).unwrap();
    dir.join(name)
}

fn write_binary_stl_pyramid(path: &PathBuf) {
    let tris: [[[f32; 3]; 3]; 4] = [
        [[0.0, 0.0, 0.0], [20.0, 0.0, 0.0], [10.0, 10.0, 10.0]],
        [[20.0, 0.0, 0.0], [20.0, 20.0, 0.0], [10.0, 10.0, 10.0]],
        [[20.0, 20.0, 0.0], [0.0, 20.0, 0.0], [10.0, 10.0, 10.0]],
        [[0.0, 20.0, 0.0], [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]],
    ];
    let mut bytes = Vec::with_capacity(84 + 4 * 50);
    let mut hdr = b"CarveForgeTestSTL".to_vec();
    hdr.resize(80, 0);
    bytes.extend_from_slice(&hdr);
    bytes.extend_from_slice(&(tris.len() as u32).to_le_bytes());
    for tri in tris {
        for f in [0.0f32, 0.0, 1.0] {
            bytes.extend_from_slice(&f.to_le_bytes());
        }
        for v in tri {
            for f in v {
                bytes.extend_from_slice(&f.to_le_bytes());
            }
        }
        bytes.extend_from_slice(&0u16.to_le_bytes());
    }
    fs::write(path, bytes).unwrap();
}

#[test]
fn test_demo_project_and_json_roundtrip() {
    let mut st = create_demo_project();
    recalculate_all_toolpaths(&mut st);
    assert!(!st.shapes.is_empty());
    assert!(!st.toolpaths.is_empty());
    assert!(st.toolpaths.iter().all(|tp| !tp.moves.is_empty()));

    let raw = project_to_json(&st).unwrap();
    let st2 = project_from_json(&raw).unwrap();
    assert_eq!(st2.name, st.name);
    assert_eq!(st2.shapes.len(), st.shapes.len());
    assert_eq!(st2.toolpaths.len(), st.toolpaths.len());

    let mut cloned = clone_state_for_undo(&st);
    cloned.job.width_mm = 999.0;
    assert_ne!(st.job.width_mm, 999.0);

    assert!((from_display_units(to_display_units(25.4, "in"), "in") - 25.4).abs() < 1e-4);
}

#[test]
fn test_svg_and_dxf_importers() {
    let svg_path = temp_file("sample.svg");
    fs::write(
        &svg_path,
        r#"<svg xmlns="http://www.w3.org/2000/svg" width="100mm" height="80mm">
            <rect id="box" x="10" y="10" width="50" height="30"/>
            <circle id="hole" cx="70" cy="40" r="10"/>
            <path id="tri" d="M 10 50 L 40 50 L 25 70 Z"/>
            <text id="lbl" x="20" y="30" font-size="14mm"><tspan>HELLO</tspan></text>
           </svg>"#,
    )
    .unwrap();
    let shapes = import_svg_file(&svg_path, 300.0, 200.0).unwrap();
    assert_eq!(shapes.len(), 4);
    assert!(shapes.iter().any(|s| s.kind == "text" && s.text == "HELLO"));

    // DXF R12/R14: two separate stitched LINE boxes on same layer + LWPOLYLINE with bulge + SPLINE + CIRCLE
    let dxf_path = temp_file("sample_r14.dxf");
    fs::write(
        &dxf_path,
        "0\nSECTION\n2\nENTITIES\n\
         0\nLINE\n8\nOUTLINE\n10\n0\n20\n0\n11\n30\n21\n0\n\
         0\nLINE\n8\nOUTLINE\n10\n30\n20\n0\n11\n30\n21\n20\n\
         0\nLINE\n8\nOUTLINE\n10\n30\n20\n20\n11\n0\n21\n20\n\
         0\nLINE\n8\nOUTLINE\n10\n0\n20\n20\n11\n0\n21\n0\n\
         0\nLINE\n8\nOUTLINE\n10\n60\n20\n0\n11\n90\n21\n0\n\
         0\nLINE\n8\nOUTLINE\n10\n90\n20\n0\n11\n90\n21\n20\n\
         0\nLINE\n8\nOUTLINE\n10\n90\n20\n20\n11\n60\n21\n20\n\
         0\nLINE\n8\nOUTLINE\n10\n60\n20\n20\n11\n60\n21\n0\n\
         0\nLWPOLYLINE\n8\nBULGE\n70\n1\n10\n0\n20\n40\n42\n0.5\n10\n30\n20\n40\n42\n0.0\n10\n30\n20\n60\n10\n0\n20\n60\n\
         0\nSPLINE\n8\nCURVE\n71\n3\n10\n10\n20\n80\n10\n25\n20\n95\n10\n40\n20\n75\n10\n55\n20\n90\n\
         0\nCIRCLE\n8\nHOLES\n10\n25\n20\n25\n40\n8\n\
         0\nENDSEC\n0\nEOF\n",
    )
    .unwrap();
    let mut dxf_shapes = import_dxf_file(&dxf_path, 300.0, 200.0).unwrap();
    // 2 separate stitched boxes + 1 LWPOLYLINE + 1 SPLINE + 1 CIRCLE = 5 independently selectable shapes
    assert_eq!(dxf_shapes.len(), 5, "Expected 5 independent sub-path shapes, got {}", dxf_shapes.len());
    let outline_boxes: Vec<_> = dxf_shapes.iter().filter(|s| s.layer == "OUTLINE").collect();
    assert_eq!(outline_boxes.len(), 2);
    assert!(outline_boxes.iter().all(|s| s.closed));
    assert!(dxf_shapes.iter().any(|s| s.layer == "BULGE"));
    assert!(dxf_shapes.iter().any(|s| s.layer == "CURVE"));
    assert!(dxf_shapes.iter().any(|s| s.layer == "HOLES"));

    // Verify DXF polyline can be repositioned and scaled via x, y, width, height
    let line_shp = dxf_shapes.iter_mut().find(|s| s.layer == "OUTLINE").unwrap();
    line_shp.x = 120.0;
    line_shp.y = 80.0;
    line_shp.width = 100.0;
    let (bx0, by0, bx1, by1) = carveforge::geometry::shape_bounds(line_shp);
    assert!(((bx0 + bx1) * 0.5 - 120.0).abs() < 1e-3);
    assert!(((by0 + by1) * 0.5 - 80.0).abs() < 1e-3);
    assert!(((bx1 - bx0) - 100.0).abs() < 1e-3);
}

#[test]
fn test_filleted_pocket_full_coverage_and_25d_carve_ramping() {
    let mut st = create_demo_project();
    recalculate_all_toolpaths(&mut st);

    // 1. Filleted pocket (Default_Cut.svg rect1-8 is centered at 200, 125): verify toolpath segments pass through the center!
    let pocket_tp = st.toolpaths.iter().find(|t| t.id == "tp_pocket").unwrap();
    assert!(!pocket_tp.moves.is_empty());
    let min_dist_to_center = pocket_tp
        .moves
        .iter()
        .filter(|m| !m.rapid)
        .map(|m| carveforge::geometry::point_to_segment_dist((200.0, 125.0), (m.x0, m.y0), (m.x1, m.y1)))
        .fold(f64::INFINITY, f64::min);
    assert!(
        min_dist_to_center < 2.5,
        "Pocket left an uncut center! Closest cut segment to (200,125) was {min_dist_to_center:.2} mm"
    );

    // 2. Holding tabs on outer profile: verify tabs are localized (tab horizontal moves <= tab_width + 1 mm)
    let prof_tp = st.toolpaths.iter().find(|t| t.id == "tp_profile").unwrap();
    let tab_z_expected = -(prof_tp.start_depth_mm + prof_tp.cut_depth_mm) + prof_tp.tab_height_mm;
    let tab_moves: Vec<_> = prof_tp
        .moves
        .iter()
        .filter(|m| !m.rapid && (m.z0 - tab_z_expected).abs() < 0.05 && (m.z1 - tab_z_expected).abs() < 0.05)
        .collect();
    assert!(!tab_moves.is_empty(), "Expected horizontal holding tab moves at z={tab_z_expected:.2}");
    let max_tab_seg_len = tab_moves
        .iter()
        .map(|m| ((m.x1 - m.x0).powi(2) + (m.y1 - m.y0).powi(2)).sqrt())
        .fold(0.0f64, f64::max);
    assert!(
        max_tab_seg_len <= prof_tp.tab_width_mm + 1.0,
        "Holding tab segment too long ({max_tab_seg_len:.2} mm > {:.2} mm)",
        prof_tp.tab_width_mm
    );

    // 2. 2.5D Carve: verify variable-depth V-shaped Z profile (multiple distinct cutting Z depths)
    let carve_tp = st.toolpaths.iter().find(|t| t.id == "tp_vcarve").unwrap();
    assert!(!carve_tp.moves.is_empty());
    let cut_zs: Vec<f64> = carve_tp
        .moves
        .iter()
        .filter(|m| !m.rapid && m.z1 < -0.1)
        .map(|m| m.z1)
        .collect();
    let z_min = cut_zs.iter().copied().fold(f64::INFINITY, f64::min);
    let z_max = cut_zs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    assert!(
        (z_max - z_min) > 0.5,
        "Expected 2.5D Carve to vary Z across a V-shaped profile, got Z range [{z_min:.2}, {z_max:.2}]"
    );

    // 4. 2.5D Carve hole exclusion (like the inner counter of 'e' or 'o'):
    // Outer 40x40 square at (100,100) with a 20x20 inner hole at (100,100) -> no cut move may enter the inner hole!
    let mut st_hole = create_demo_project();
    st_hole.shapes.clear();
    st_hole.toolpaths.clear();
    st_hole.shapes.push(carveforge::models::Shape {
        id: "outer_o".into(),
        name: "Outer O".into(),
        kind: "rect".into(),
        x: 100.0,
        y: 100.0,
        width: 40.0,
        height: 40.0,
        closed: true,
        ..Default::default()
    });
    st_hole.shapes.push(carveforge::models::Shape {
        id: "inner_o".into(),
        name: "Inner O Hole".into(),
        kind: "rect".into(),
        x: 100.0,
        y: 100.0,
        width: 20.0,
        height: 20.0,
        closed: true,
        ..Default::default()
    });
    let mut tp_o = Toolpath {
        id: "tp_o".into(),
        name: "2.5D Carve O".into(),
        kind: "carve25d".into(),
        tool_id: "tool_v60".into(),
        shape_ids: vec!["outer_o".into(), "inner_o".into()],
        cut_depth_mm: 4.0,
        ..Toolpath::default()
    };
    calculate_toolpath(&mut tp_o, &st_hole);
    assert!(!tp_o.moves.is_empty());
    let intruded = tp_o.moves.iter().any(|m| {
        !m.rapid && m.z1 < -0.05 && (m.x1 - 100.0).abs() < 9.2 && (m.y1 - 100.0).abs() < 9.2
    });
    assert!(!intruded, "2.5D Carve erroneously cut inside the inner hole of the letter!");
}

#[test]
fn test_stl_importer_3d_rotations_and_exact_drop_cutter() {
    let stl_path = temp_file("pyramid.stl");
    write_binary_stl_pyramid(&stl_path);

    let mut m = import_3d_model_file(&stl_path, 300.0, 200.0, 18.0, None).unwrap();
    assert_eq!(m.triangle_count, 4);
    assert!(!m.mesh_vertices.is_empty());
    assert_eq!(m.mesh_faces.len(), 4);

    // Sample exact apex near center of model
    let z_apex = sample_model3d_z_mm(&m, m.x, m.y);
    assert!(z_apex > -0.5, "Expected apex near z=0, got {z_apex}");

    // Verify 90-degree rotations on all axes & reset
    rotate_3d_model(&mut m, 'x', 1, 300.0, 200.0, 18.0);
    assert_eq!(m.rot_x_deg, 90);
    rotate_3d_model(&mut m, 'y', 1, 300.0, 200.0, 18.0);
    rotate_3d_model(&mut m, 'z', 1, 300.0, 200.0, 18.0);
    reset_3d_model_orientation(&mut m, 300.0, 200.0, 18.0);
    assert_eq!((m.rot_x_deg, m.rot_y_deg, m.rot_z_deg), (0, 0, 0));

    // Exact drop-cutter with ball-nose and flat endmill
    let dc = MeshDropCutter::from_model(&m);
    let ball = ToolBit {
        kind: "ball_nose".into(),
        diameter_mm: 3.175,
        ..ToolBit::default()
    };
    let z_ball = dc.drop_cutter_single(m.x, m.y, &ball, 0.0);
    assert!(z_ball > dc.z_floor + 5.0);

    // 3D roughing and finishing toolpaths + JSON mesh persistence
    let mut st = create_demo_project();
    let mid = m.id.clone();
    st.models3d.push(m);
    let mut tp_rough = Toolpath {
        id: new_id("tp"),
        name: "3D Rough".into(),
        kind: "rough3d".into(),
        tool_id: "tool_em_6mm".into(),
        model_ids: vec![mid.clone()],
        allowance_3d_mm: 0.5,
        ..Toolpath::default()
    };
    let mut tp_finish = Toolpath {
        id: new_id("tp"),
        name: "3D Finish".into(),
        kind: "finish3d".into(),
        tool_id: "tool_bn_3mm".into(),
        model_ids: vec![mid],
        ..Toolpath::default()
    };
    calculate_toolpath(&mut tp_rough, &st);
    calculate_toolpath(&mut tp_finish, &st);
    assert!(!tp_rough.moves.is_empty());
    assert!(!tp_finish.moves.is_empty());

    let json = project_to_json(&st).unwrap();
    let st_loaded = project_from_json(&json).unwrap();
    assert_eq!(st_loaded.models3d.len(), 1);
    assert_eq!(st_loaded.models3d[0].mesh_faces.len(), 4);
}

#[test]
fn test_gcode_dialects_and_datums() {
    let mut st = create_demo_project();
    recalculate_all_toolpaths(&mut st);

    for d in DIALECTS {
        st.post.dialect = d.id.to_string();
        let res = generate_gcode(&st);
        assert!(!res.files.is_empty(), "Dialect {} produced no files", d.id);
        assert!(res.line_count > 20, "Dialect {} too short", d.id);
        if d.is_shopbot {
            assert!(res.primary_text().contains("SA"));
        } else if d.unit == "in" {
            assert!(res.primary_text().contains("G20"));
        } else {
            assert!(res.primary_text().contains("G21"));
        }
    }

    st.post.dialect = "grbl_mm".into();
    st.job.xy_datum = "center".into();
    st.job.z_zero = "bed".into();
    let res = generate_gcode(&st);
    assert!(res.bounds_min.0 < 0.0 && res.bounds_max.0 > 0.0);
    assert!(res.bounds_max.2 >= st.job.thickness_mm);
}

#[test]
fn test_gcode_line_prep_and_status_parser() {
    assert_eq!(strip_gcode_line("G1 X10 Y20 (comment) ; trailing"), "G1 X10 Y20");
    assert_eq!(strip_gcode_line("(pure comment)"), "");
    assert_eq!(strip_gcode_line("%"), "");
    let lines = prepare_gcode_lines("(hdr)\nG21\n; cmt\nG0 X1 Y2\n");
    assert_eq!(lines, vec!["G21", "G0 X1 Y2"]);

    let cur = MachineStatus::default();
    let st = parse_status_report(
        "<Run|MPos:12.500,-4.250,-1.500|WCO:2.500,0.750,0.000|FS:1200,16000>",
        &cur,
    )
    .unwrap();
    assert_eq!(st.state, "Run");
    assert!((st.wpos.0 - 10.0).abs() < 1e-3);
    assert!((st.wpos.1 - (-5.0)).abs() < 1e-3);
    assert!((st.feed_mm_min - 1200.0).abs() < 1e-3);
    assert!((st.spindle_rpm - 16000.0).abs() < 1e-3);
}

#[test]
fn test_virtual_hardware_end_to_end_job_stream() {
    let ports = list_serial_ports();
    assert!(ports.iter().any(|p| p.device == VIRTUAL_PORT && p.is_virtual));

    let ctrl = CNCController::new();
    ctrl.connect(VIRTUAL_PORT, 115200, 0).unwrap();
    ctrl.home();
    ctrl.jog(10.0, 5.0, 0.0, 1000.0);
    ctrl.zero_work(true, true, true);

    let gcode = "G21 G90\nG0 Z5\nG1 X10 Y10 Z-1 F1200\nG1 X20 Y10\nG0 Z5\nM5\n";
    let total = ctrl.start_stream(gcode).unwrap();
    assert_eq!(total, 6);

    let deadline = Instant::now() + Duration::from_secs(5);
    while Instant::now() < deadline {
        let st = ctrl.get_status();
        if !st.streaming && st.lines_acked == total {
            break;
        }
        thread::sleep(Duration::from_millis(15));
    }
    let final_st = ctrl.get_status();
    assert!(!final_st.streaming);
    assert_eq!(final_st.lines_acked, total);
    ctrl.disconnect();
    assert!(!ctrl.get_status().connected);
}

#[test]
fn test_simulation_volume_zmap_and_dual_contouring_sdf() {
    let mut st = create_demo_project();
    recalculate_all_toolpaths(&mut st);

    let (flat, segs, tip, total) = pack_tool_segments(&st, 1.0);
    assert!(total > 0);
    assert!(!segs.is_empty());
    assert_eq!(flat.len(), segs.len() * 12);
    assert!(tip.is_some());

    let zmap = build_zmap_rgba32f(
        st.job.width_mm as f32,
        st.job.height_mm as f32,
        st.job.thickness_mm as f32,
        &segs,
        64,
        48,
    );
    assert_eq!(zmap.len(), 64 * 48 * 4);
    assert!(zmap.chunks_exact(4).any(|px| px[0] < -0.5 && px[1] > 0.5));

    let tex = generate_material_texture("walnut", 64);
    assert_eq!(tex.len(), 64 * 64 * 4);
    let (kern, noise) = generate_ssao_kernel_and_noise();
    assert_eq!(kern.len(), 16);
    assert_eq!(noise.len(), 16);

    let sdf = DualContouringSDF::new(
        60.0,
        40.0,
        15.0,
        vec![UndercutSweepSegment {
            p0: [15.0, 20.0, -5.0],
            p1: [45.0, 20.0, -5.0],
            radius_mm: 4.0,
            kind_code: 2,
            half_angle_rad: 0.785,
            is_undercut: true,
        }],
    );
    let mesh = sdf.extract_mesh(16, 12, 8);
    assert!(mesh.len() >= 7 * 12, "Expected Dual Contouring triangles, got {} floats", mesh.len());
}
