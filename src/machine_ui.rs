//! CNC Machine Control & G-Code Sender UI window (DRO, jog pad, zeroing, Z-probe, streaming, MDI console).

use egui::{Color32, Context, ProgressBar, RichText, ScrollArea, Window};

use crate::gcode::{generate_gcode, GCodeResult};
use crate::models::ProjectState;
use crate::sender::{list_serial_ports, CNCController, SerialPortInfo, VIRTUAL_PORT};

pub struct MachineControlUI {
    pub open: bool,
    ports: Vec<SerialPortInfo>,
    selected_port: String,
    selected_baud: u32,
    jog_step_mm: f64,
    jog_feed_mm_min: f64,
    probe_travel_mm: f64,
    probe_feed_mm_min: f64,
    probe_plate_mm: f64,
    mdi_input: String,
    console_lines: Vec<String>,
    gcode_cache: Option<GCodeResult>,
    status_msg: String,
}

impl Default for MachineControlUI {
    fn default() -> Self {
        let ports = list_serial_ports();
        let selected_port = ports
            .first()
            .map(|p| p.device.clone())
            .unwrap_or_else(|| VIRTUAL_PORT.into());
        Self {
            open: false,
            ports,
            selected_port,
            selected_baud: 115200,
            jog_step_mm: 10.0,
            jog_feed_mm_min: 1200.0,
            probe_travel_mm: 20.0,
            probe_feed_mm_min: 120.0,
            probe_plate_mm: 15.0,
            mdi_input: String::new(),
            console_lines: Vec::new(),
            gcode_cache: None,
            status_msg: String::new(),
        }
    }
}

impl MachineControlUI {
    pub fn refresh_ports(&mut self) {
        self.ports = list_serial_ports();
        if !self.ports.iter().any(|p| p.device == self.selected_port) {
            if let Some(first) = self.ports.first() {
                self.selected_port = first.device.clone();
            }
        }
    }

    pub fn refresh_gcode(&mut self, state: &ProjectState) {
        self.gcode_cache = Some(generate_gcode(state));
    }

    pub fn show(&mut self, ctx: &Context, controller: &CNCController, state: &ProjectState) {
        if !self.open {
            return;
        }

        // Drain new logs from controller
        for ln in controller.drain_logs(200) {
            self.console_lines.push(ln);
        }
        if self.console_lines.len() > 600 {
            let drop_n = self.console_lines.len() - 600;
            self.console_lines.drain(0..drop_n);
        }
        if self.gcode_cache.is_none() {
            self.refresh_gcode(state);
        }

        let st = controller.get_status();
        if st.connected {
            ctx.request_repaint_after(std::time::Duration::from_millis(80));
        }

        let mut open = self.open;
        Window::new("CNC Machine Control & Sender")
            .open(&mut open)
            .default_size([780.0, 560.0])
            .resizable(true)
            .show(ctx, |ui| {
                // Connection bar
                ui.horizontal(|ui| {
                    ui.label("Port:");
                    egui::ComboBox::from_id_salt("mc_port")
                        .selected_text(&self.selected_port)
                        .width(240.0)
                        .show_ui(ui, |ui| {
                            for p in &self.ports {
                                ui.selectable_value(
                                    &mut self.selected_port,
                                    p.device.clone(),
                                    format!("{} — {}", p.device, p.description),
                                );
                            }
                        });
                    if ui.button("Refresh").clicked() {
                        self.refresh_ports();
                    }
                    ui.label("Baud:");
                    egui::ComboBox::from_id_salt("mc_baud")
                        .selected_text(self.selected_baud.to_string())
                        .width(85.0)
                        .show_ui(ui, |ui| {
                            for b in [115200u32, 250000, 57600, 38400, 19200, 9600] {
                                ui.selectable_value(&mut self.selected_baud, b, b.to_string());
                            }
                        });
                    if st.connected {
                        if ui.button("Disconnect").clicked() {
                            controller.disconnect();
                        }
                    } else if ui.button("Connect").clicked() {
                        match controller.connect(&self.selected_port, self.selected_baud, 3) {
                            Ok(()) => self.status_msg = format!("Connected to {}", self.selected_port),
                            Err(e) => self.status_msg = e,
                        }
                    }

                    let badge_col = match st.state.as_str() {
                        "Idle" => Color32::from_rgb(34, 197, 94),
                        "Run" | "Jog" | "Home" => Color32::from_rgb(56, 189, 248),
                        "Hold" => Color32::from_rgb(245, 158, 11),
                        "Alarm" => Color32::from_rgb(239, 68, 68),
                        _ => Color32::GRAY,
                    };
                    ui.label(RichText::new(format!(" [{}] ", st.state)).strong().color(badge_col));
                });

                if !self.status_msg.is_empty() {
                    ui.label(RichText::new(&self.status_msg).small());
                }
                ui.separator();

                ui.columns(2, |cols| {
                    // Left Column: DRO + Jog Pad + Zero/Probe
                    cols[0].group(|ui| {
                        ui.heading("Digital Readout (DRO)");
                        ui.monospace(format!(
                            "WPos  X:{:8.3}  Y:{:8.3}  Z:{:8.3}",
                            st.wpos.0, st.wpos.1, st.wpos.2
                        ));
                        ui.monospace(format!(
                            "MPos  X:{:8.3}  Y:{:8.3}  Z:{:8.3}",
                            st.mpos.0, st.mpos.1, st.mpos.2
                        ));
                        ui.monospace(format!(
                            "Feed: {:6.0} mm/min   Spindle: {:5.0} RPM",
                            st.feed_mm_min, st.spindle_rpm
                        ));
                    });

                    cols[0].add_space(6.0);
                    cols[0].group(|ui| {
                        ui.heading("Jog Control");
                        ui.horizontal(|ui| {
                            ui.label("Step (mm):");
                            for step in [0.1, 1.0, 10.0, 50.0] {
                                if ui.selectable_label((self.jog_step_mm - step).abs() < 1e-4, format!("{step}")).clicked() {
                                    self.jog_step_mm = step;
                                }
                            }
                        });
                        ui.horizontal(|ui| {
                            ui.label("Feed:");
                            ui.add(egui::DragValue::new(&mut self.jog_feed_mm_min).range(50.0..=5000.0).suffix(" mm/min"));
                        });
                        let s = self.jog_step_mm;
                        let f = self.jog_feed_mm_min;
                        egui::Grid::new("jog_grid").spacing([6.0, 6.0]).show(ui, |ui| {
                            ui.label("");
                            if ui.button(" Y+ ").clicked() { controller.jog(0.0, s, 0.0, f); }
                            ui.label("");
                            if ui.button(" Z+ ").clicked() { controller.jog(0.0, 0.0, s, f * 0.5); }
                            ui.end_row();

                            if ui.button(" X- ").clicked() { controller.jog(-s, 0.0, 0.0, f); }
                            if ui.button("Home").clicked() { controller.home(); }
                            if ui.button(" X+ ").clicked() { controller.jog(s, 0.0, 0.0, f); }
                            if ui.button("Unlock").clicked() { controller.unlock(); }
                            ui.end_row();

                            ui.label("");
                            if ui.button(" Y- ").clicked() { controller.jog(0.0, -s, 0.0, f); }
                            ui.label("");
                            if ui.button(" Z- ").clicked() { controller.jog(0.0, 0.0, -s, f * 0.5); }
                            ui.end_row();
                        });

                        ui.add_space(4.0);
                        ui.horizontal(|ui| {
                            if ui.button("Zero X").clicked() { controller.zero_work(true, false, false); }
                            if ui.button("Zero Y").clicked() { controller.zero_work(false, true, false); }
                            if ui.button("Zero Z").clicked() { controller.zero_work(false, false, true); }
                            if ui.button("Zero All").clicked() { controller.zero_work(true, true, true); }
                        });
                        ui.horizontal(|ui| {
                            ui.label("Z-Probe Plate:");
                            ui.add(egui::DragValue::new(&mut self.probe_plate_mm).range(0.0..=50.0).suffix(" mm"));
                            if ui.button("Probe Z").clicked() {
                                controller.probe_z(self.probe_travel_mm, self.probe_feed_mm_min, self.probe_plate_mm);
                            }
                        });
                    });

                    // Right Column: G-Code Streamer & Console
                    cols[1].group(|ui| {
                        ui.heading("Job G-Code Streamer");
                        ui.horizontal(|ui| {
                            if ui.button("Reload Project G-Code").clicked() {
                                self.refresh_gcode(state);
                            }
                            if let Some(ref gc) = self.gcode_cache {
                                ui.label(format!("{} lines | est {:.1} min", gc.line_count, gc.est_seconds / 60.0));
                            }
                        });
                        let prog = if st.lines_total > 0 {
                            st.lines_acked as f32 / st.lines_total as f32
                        } else {
                            0.0
                        };
                        ui.add(
                            ProgressBar::new(prog)
                                .text(format!("{}/{} lines", st.lines_acked, st.lines_total)),
                        );
                        ui.horizontal(|ui| {
                            if ui.add_enabled(st.connected && !st.streaming, egui::Button::new("Send Job")).clicked() {
                                if let Some(ref gc) = self.gcode_cache {
                                    match controller.start_stream(gc.primary_text()) {
                                        Ok(n) => self.status_msg = format!("Streaming {n} lines..."),
                                        Err(e) => self.status_msg = e,
                                    }
                                }
                            }
                            if ui.add_enabled(st.connected && st.streaming && !st.paused, egui::Button::new("Hold (!)")).clicked() {
                                controller.pause_stream();
                            }
                            if ui.add_enabled(st.connected && st.paused, egui::Button::new("Resume (~)")).clicked() {
                                controller.resume_stream();
                            }
                            if ui.add_enabled(st.connected, egui::Button::new("Stop / Reset")).clicked() {
                                controller.stop_stream();
                            }
                        });
                    });

                    cols[1].add_space(6.0);
                    cols[1].group(|ui| {
                        ui.heading("Console & MDI");
                        ScrollArea::vertical()
                            .max_height(210.0)
                            .stick_to_bottom(true)
                            .show(ui, |ui| {
                                for ln in &self.console_lines {
                                    ui.monospace(ln);
                                }
                            });
                        ui.horizontal(|ui| {
                            let enter = ui
                                .text_edit_singleline(&mut self.mdi_input)
                                .lost_focus()
                                && ui.input(|i| i.key_pressed(egui::Key::Enter));
                            if (ui.button("Send").clicked() || enter) && !self.mdi_input.trim().is_empty() {
                                let cmd = std::mem::take(&mut self.mdi_input);
                                controller.send_command(&cmd);
                            }
                        });
                    });
                });
            });
        self.open = open;
    }
}
