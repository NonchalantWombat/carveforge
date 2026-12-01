# CarveForge

**CarveForge** is a standalone, offline desktop CNC CAD/CAM, 3D carve simulation, G-code post-processing, and live hardware control studio written in **Rust** using **eframe / egui**, **OpenGL 3.3 Core Profile (`glow`)**, **Rayon**, and **serialport**.

It compiles into a single native executable (`carveforge.exe` on Windows) with zero external runtime dependencies.

---

## Core Capabilities

### 1. 2D Vector CAD & Job Setup
- **Stock & Datum Setup**: Configure stock width, height, thickness, display units (`mm` / `in`), material presets (`walnut`, `maple`, `mdf`, `acrylic`, `aluminum`), XY datum (`bottom_left`, `top_left`, `top_right`, `bottom_right`, `center`), Z-zero (`surface` or `bed`), clearance/plunge/home Z heights, and rapid rate.
- **Interactive 2D Canvas**: Pan/zoom viewport with rulers, configurable grid snapping, layer visibility, selection, drag-to-move, and live toolpath/bit-width overlays.
- **Vector Creation**: Rectangles (with optional corner radius), circles, ellipses, regular polygons/stars, multi-segment polylines, and outline or single-line stroke text.
- **Project Persistence**: Save and load full project state (including embedded 3D meshes) as JSON, with undo/redo history.

### 2. 2D & 3D File Importers
- **SVG (`import_svg_file`)**: Parses SVG primitives, paths (including cubic/quadratic Bézier curves), units, and polygons into editable 2D shapes.
- **DXF (`import_dxf_file`)**: Imports lines, circles, arcs, and `LWPOLYLINE` entities while preserving DXF layer names.
- **STL & OBJ (`import_3d_model_file`)**: Loads binary/ASCII STL and OBJ triangle meshes with an interactive 90° X/Y/Z orientation preview dialog. Preserves the full indexed 3D triangle mesh (`mesh_vertices`, `mesh_faces`) in the project for exact toolpath calculation alongside a lightweight heightmap preview thumbnail.

### 3. Multi-Core CAM Toolpath Engine
- **Tool Library**: Preconfigured and customizable bits (`end_mill`, `ball_nose`, `v_bit`, `engraving`, `drill`) with feed rate, plunge rate, pass depth, stepover, spindle RPM, tool number, and chip-load calculation.
- **Profile**: Outside, inside, or on-line cuts; climb/conventional direction; allowance; optional last finishing pass; 2D/3D holding tabs; and ramp-in entry.
- **Pocket**: Concentric offset and raster clearing patterns with optional profile pass.
- **V-Carve / 2.5D Carve**: Variable-depth V-bit carving with optional flat-depth limiting.
- **Drill**: Standard and peck drilling with configurable peck depth, retract mode (`start` or `previous`), retract gap, and dwell.
- **3D Roughing & 3D Finishing (`rough3d`, `finish3d`)**: Exact 3D mesh drop-cutter (`MeshDropCutter`) accelerated with a spatial XY grid and **Rayon** multi-core parallelism across triangle facets, edges, and vertices for flat end mills, ball-nose cutters, and V-bits.

### 4. Hardware-Accelerated 3D Carve Simulation
- **3-Axis Mode (Default)**: Sweeps tool profiles in parallel onto a 32-bit float Z-map (`RGBA32F`) and raymarches the carved stock in an OpenGL 3.3 fragment shader with triplanar procedural material textures, cut-vs-uncut differentiation, crisp normals, and horizon AO.
- **4/5-Axis Undercut Mode**: Evaluates a 3D Signed Distance Field (SDF) in parallel and extracts meshes via Dual Contouring.
- **Interactive Camera & Playback**: Orbit/pan/zoom camera, toolpath line overlay, and animated simulation progress scrubber.

### 5. G-Code Post-Processor
Supports 7 machine dialects with automatic unit scaling, datum/Z-zero conversion, optional line numbers, comments, spindle/coolant control, custom headers/footers, split-by-tool output, and tape line splitting:

| Dialect ID | Target Controller | Units | Extension |
| :--- | :--- | :---: | :---: |
| `grbl_mm` | GRBL 1.1 / grblHAL / FluidNC | mm | `.gcode` |
| `grbl_inch` | GRBL 1.1 | in | `.gcode` |
| `fluidnc` | FluidNC / ESP32 | mm | `.gcode` |
| `linuxcnc` | LinuxCNC / EMC2 (RS274NGC) | mm | `.ngc` |
| `mach3` | Mach3 / Mach4 | mm | `.tap` |
| `marlin` | Marlin CNC | mm | `.gcode` |
| `shopbot` | ShopBot OpenSBP | mm | `.sbp` |

### 6. Live Hardware Controller & G-Code Sender
- **Serial Streaming**: Connects over USB/serial (`serialport`) using GRBL's 128-byte RX buffer character-counting protocol on a dedicated background I/O thread.
- **Machine Control Window**: Real-time DRO (Machine & Work coordinates), state badge, jog pad, homing (`$H`), unlock (`$X`), work-coordinate zeroing, Z-probe, feed hold/resume, soft reset, manual MDI console, and job progress bar.
- **Virtual GRBL 1.1f Simulator (`virtual://grbl-sim`)**: Built-in dry-run hardware simulator for safe offline testing without physical hardware.

### 7. Themes & Desktop Integration
- Switchable **2D**, **Split (2D + 3D)**, and **3D** viewports.
- Four built-in themes: **Workshop Charcoal**, **Midnight Blueprint**, **Industrial Slate**, and **Studio Daylight**.
- Desktop launcher installer (`--install-shortcut`) creating a Windows Desktop `.bat` or Linux `.desktop` entry pointing to the standalone executable.

---

## Project Structure

```text
CarveForge/
├── Cargo.toml                   # Rust package manifest, dependencies, and release profile
├── Cargo.lock                   # Locked dependency versions
├── README.md                    # Project documentation
├── .gitignore                   # Git ignore rules
├── src/
│   ├── main.rs                  # Standalone binary entry point & CLI (clap + eframe)
│   ├── lib.rs                   # Library crate root
│   ├── models.rs                # Core data models, JSON serialization, default tools & demo project
│   ├── themes.rs                # Theme palettes and egui Visuals builder
│   ├── mesh3d.rs                # Spatial-grid exact 3D triangle mesh drop-cutter (Rayon parallel)
│   ├── importers.rs             # SVG, DXF, STL (binary/ASCII), and OBJ importers + 90° orientation transforms
│   ├── geometry.rs              # 2D polygon ops, vector text font, and 2D/2.5D/3D CAM toolpath engine
│   ├── gcode.rs                 # Multi-dialect G-code / OpenSBP post-processor
│   ├── sender.rs                # Threaded GRBL/FluidNC serial sender & Virtual GRBL 1.1f simulator
│   ├── sim_volume.rs            # Tool segment packing, parallel Z-map, procedural textures & Dual Contouring SDF
│   ├── preview3d.rs             # OpenGL 3.3 Core Profile 3D carve preview widget (eframe::glow)
│   ├── canvas2d.rs              # Interactive 2D vector CAD viewport (egui::Painter)
│   ├── machine_ui.rs            # CNC Machine Control & Sender window
│   ├── ui.rs                    # Main CarveForge Studio window & 3D import orientation dialog
│   └── shortcut.rs              # Windows (.bat) and Linux (.desktop) launcher installer
└── tests/
    └── carveforge_tests.rs      # Integration tests (models, importers, CAM, G-code, sender, simulation)
```

---

## Building & Running

### Build Standalone Release Executable

```bash
cargo build --release
```

The standalone executable is output to:
- **Windows**: `target/release/carveforge.exe`
- **Linux / macOS**: `target/release/carveforge`

### Command-Line Options

```bash
# Launch the studio (defaults to split 2D/3D view)
./target/release/carveforge

# Choose initial viewport mode
./target/release/carveforge --view 2d
./target/release/carveforge --view split
./target/release/carveforge --view 3d

# Render a screenshot to PNG and exit
./target/release/carveforge --screenshot preview.png

# Install a desktop shortcut pointing to the standalone executable
./target/release/carveforge --install-shortcut
```

### Run the Test Suite

```bash
cargo test
```
"# carveforge" 
