//! CarveForge standalone executable entry point.

#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

use std::path::PathBuf;

use clap::{Parser, ValueEnum};

use carveforge::shortcut::install_desktop_shortcut;
use carveforge::ui::{CarveForgeStudio, ViewMode};

#[derive(Debug, Clone, Copy, ValueEnum)]
enum CliView {
    #[value(name = "2d")]
    TwoD,
    #[value(name = "split")]
    Split,
    #[value(name = "3d")]
    ThreeD,
}

#[derive(Debug, Parser)]
#[command(name = "carveforge", version, about = "CarveForge — Offline CNC CAD/CAM & G-Code Studio")]
struct Cli {
    /// Render a screenshot to PNG and exit
    #[arg(long)]
    screenshot: Option<PathBuf>,

    /// Initial viewport mode
    #[arg(long, value_enum, default_value_t = CliView::Split)]
    view: CliView,

    /// Install desktop app launcher shortcut
    #[arg(long)]
    install_shortcut: bool,
}

fn main() -> eframe::Result<()> {
    let cli = Cli::parse();

    if cli.install_shortcut {
        match install_desktop_shortcut() {
            Ok(path) => {
                println!("Installed shortcut: {}", path.display());
                return Ok(());
            }
            Err(e) => {
                eprintln!("Failed to install shortcut: {e}");
                std::process::exit(1);
            }
        }
    }

    let view_mode = match cli.view {
        CliView::TwoD => ViewMode::TwoD,
        CliView::Split => ViewMode::Split,
        CliView::ThreeD => ViewMode::ThreeD,
    };

    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("CarveForge — CNC CAD/CAM & Hardware Control Studio")
            .with_inner_size([1380.0, 860.0])
            .with_min_inner_size([920.0, 620.0]),
        depth_buffer: 24,
        ..Default::default()
    };

    let screenshot = cli.screenshot;
    eframe::run_native(
        "CarveForge",
        options,
        Box::new(move |_cc| Ok(Box::new(CarveForgeStudio::new(view_mode, screenshot)))),
    )
}
