//! CarveForge — Offline CNC CAD/CAM, 3D Carve Simulation, G-Code Post-Processor, and GRBL/FluidNC Studio.

pub mod canvas2d;
pub mod gcode;
pub mod geometry;
pub mod importers;
pub mod machine_ui;
pub mod mesh3d;
pub mod models;
pub mod preview3d;
pub mod sender;
pub mod shortcut;
pub mod sim_volume;
pub mod themes;
pub mod ui;

pub const VERSION: &str = env!("CARGO_PKG_VERSION");
