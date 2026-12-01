//! GRBL / FluidNC serial controller, status parser, character-counting G-code streamer, and Virtual GRBL 1.1f simulator.

use std::collections::VecDeque;
use std::io::{Read, Write};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

pub const VIRTUAL_PORT: &str = "virtual://grbl-sim";
pub const GRBL_RX_BUFFER_BYTES: usize = 128;

#[derive(Debug, Clone)]
pub struct SerialPortInfo {
    pub device: String,
    pub description: String,
    pub hwid: String,
    pub is_virtual: bool,
}

#[derive(Debug, Clone)]
pub struct MachineStatus {
    pub connected: bool,
    pub port: String,
    pub baud: u32,
    pub firmware: String,
    pub state: String, // Offline, Idle, Run, Hold, Jog, Home, Alarm, Check
    pub mpos: (f64, f64, f64),
    pub wpos: (f64, f64, f64),
    pub wco: (f64, f64, f64),
    pub feed_mm_min: f64,
    pub spindle_rpm: f64,
    pub streaming: bool,
    pub paused: bool,
    pub lines_sent: usize,
    pub lines_acked: usize,
    pub lines_total: usize,
    pub last_error: String,
}

impl Default for MachineStatus {
    fn default() -> Self {
        Self {
            connected: false,
            port: String::new(),
            baud: 115200,
            firmware: String::new(),
            state: "Offline".into(),
            mpos: (0.0, 0.0, 0.0),
            wpos: (0.0, 0.0, 0.0),
            wco: (0.0, 0.0, 0.0),
            feed_mm_min: 0.0,
            spindle_rpm: 0.0,
            streaming: false,
            paused: false,
            lines_sent: 0,
            lines_acked: 0,
            lines_total: 0,
            last_error: String::new(),
        }
    }
}

pub fn list_serial_ports() -> Vec<SerialPortInfo> {
    let mut out = Vec::new();
    if let Ok(ports) = serialport::available_ports() {
        for p in ports {
            let desc = match &p.port_type {
                serialport::SerialPortType::UsbPort(u) => {
                    u.product.clone().unwrap_or_else(|| p.port_name.clone())
                }
                _ => p.port_name.clone(),
            };
            out.push(SerialPortInfo {
                device: p.port_name,
                description: desc,
                hwid: String::new(),
                is_virtual: false,
            });
        }
    }
    out.push(SerialPortInfo {
        device: VIRTUAL_PORT.into(),
        description: "Virtual GRBL 1.1f Simulator (Safe Dry-Run Hardware)".into(),
        hwid: "VIRTUAL-GRBL-1.1F".into(),
        is_virtual: true,
    });
    out
}

pub fn strip_gcode_line(raw: &str) -> String {
    let mut out = String::with_capacity(raw.len());
    let mut in_paren = false;
    for ch in raw.chars() {
        if ch == '(' {
            in_paren = true;
            continue;
        }
        if ch == ')' {
            in_paren = false;
            continue;
        }
        if in_paren {
            continue;
        }
        if ch == ';' {
            break;
        }
        out.push(ch);
    }
    let trimmed = out.trim();
    if trimmed.is_empty() || trimmed == "%" || trimmed.starts_with('\'') {
        String::new()
    } else {
        trimmed.to_string()
    }
}

pub fn prepare_gcode_lines(gcode_text: &str) -> Vec<String> {
    gcode_text
        .lines()
        .map(strip_gcode_line)
        .filter(|s| !s.is_empty())
        .collect()
}

fn parse_xyz_triple(s: &str) -> Option<(f64, f64, f64)> {
    let parts: Vec<f64> = s.split(',').filter_map(|p| p.trim().parse().ok()).collect();
    if parts.len() >= 3 {
        Some((parts[0], parts[1], parts[2]))
    } else {
        None
    }
}

pub fn parse_status_report(line: &str, cur: &MachineStatus) -> Option<MachineStatus> {
    let s = line.trim();
    if !(s.starts_with('<') && s.ends_with('>')) {
        return None;
    }
    let inner = &s[1..s.len() - 1];
    let mut parts = inner.split('|');
    let first = parts.next()?;
    let state_raw = first.split(':').next()?.trim().to_string();

    let mut next = cur.clone();
    next.state = state_raw;
    let mut got_mpos = false;
    let mut got_wpos = false;

    for part in parts {
        if let Some(rest) = part.strip_prefix("MPos:") {
            if let Some(xyz) = parse_xyz_triple(rest) {
                next.mpos = xyz;
                got_mpos = true;
            }
        } else if let Some(rest) = part.strip_prefix("WPos:") {
            if let Some(xyz) = parse_xyz_triple(rest) {
                next.wpos = xyz;
                got_wpos = true;
            }
        } else if let Some(rest) = part.strip_prefix("WCO:") {
            if let Some(xyz) = parse_xyz_triple(rest) {
                next.wco = xyz;
            }
        } else if let Some(rest) = part.strip_prefix("FS:") {
            let nums: Vec<f64> = rest.split(',').filter_map(|v| v.parse().ok()).collect();
            if let Some(&f) = nums.first() {
                next.feed_mm_min = f;
            }
            if let Some(&sp) = nums.get(1) {
                next.spindle_rpm = sp;
            }
        } else if let Some(rest) = part.strip_prefix("F:") {
            if let Ok(f) = rest.parse() {
                next.feed_mm_min = f;
            }
        }
    }

    if got_mpos && !got_wpos {
        next.wpos = (
            next.mpos.0 - next.wco.0,
            next.mpos.1 - next.wco.1,
            next.mpos.2 - next.wco.2,
        );
    } else if got_wpos && !got_mpos {
        next.mpos = (
            next.wpos.0 + next.wco.0,
            next.wpos.1 + next.wco.1,
            next.wpos.2 + next.wco.2,
        );
    }
    Some(next)
}

// ---------------------------------------------------------------------------
// Transport Abstraction (Real Serial + Virtual GRBL 1.1f Simulator)
// ---------------------------------------------------------------------------

trait GrblTransport: Send {
    fn write_bytes(&mut self, data: &[u8]) -> Result<(), String>;
    fn read_line(&mut self) -> Option<String>;
}

struct RealSerialTransport {
    port: Box<dyn serialport::SerialPort>,
    rx_buf: String,
}

impl GrblTransport for RealSerialTransport {
    fn write_bytes(&mut self, data: &[u8]) -> Result<(), String> {
        self.port.write_all(data).map_err(|e| e.to_string())?;
        let _ = self.port.flush();
        Ok(())
    }

    fn read_line(&mut self) -> Option<String> {
        let mut tmp = [0u8; 256];
        if let Ok(n) = self.port.read(&mut tmp) {
            if n > 0 {
                self.rx_buf.push_str(&String::from_utf8_lossy(&tmp[..n]));
            }
        }
        if let Some(pos) = self.rx_buf.find('\n') {
            let line = self.rx_buf[..pos].trim().to_string();
            self.rx_buf.drain(..=pos);
            return Some(line);
        }
        None
    }
}

pub struct VirtualGrblTransport {
    state: String,
    mpos: (f64, f64, f64),
    wco: (f64, f64, f64),
    feed: f64,
    spindle: f64,
    relative: bool,
    step_delay: Duration,
    rx_queue: VecDeque<String>,
    line_buf: String,
}

impl VirtualGrblTransport {
    pub fn new(step_delay: Duration) -> Self {
        let mut rx_queue = VecDeque::new();
        rx_queue.push_back("Grbl 1.1f ['$' for help]".into());
        Self {
            state: "Idle".into(),
            mpos: (0.0, 0.0, 0.0),
            wco: (0.0, 0.0, 0.0),
            feed: 0.0,
            spindle: 0.0,
            relative: false,
            step_delay,
            rx_queue,
            line_buf: String::new(),
        }
    }

    fn parse_word(cmd: &str, letter: char) -> Option<f64> {
        let upper = cmd.to_ascii_uppercase();
        let idx = upper.find(letter)?;
        let rest = &upper[idx + 1..];
        let end = rest
            .find(|c: char| !(c.is_ascii_digit() || c == '.' || c == '-' || c == '+'))
            .unwrap_or(rest.len());
        rest[..end].parse().ok()
    }

    fn process_line(&mut self, raw: &str) {
        let cmd = raw.trim();
        if cmd.is_empty() {
            self.rx_queue.push_back("ok".into());
            return;
        }
        let upper = cmd.to_ascii_uppercase();
        if upper == "$H" {
            self.mpos = (0.0, 0.0, 0.0);
            self.state = "Idle".into();
            self.rx_queue.push_back("ok".into());
            return;
        }
        if upper == "$X" {
            self.state = "Idle".into();
            self.rx_queue.push_back("[MSG:Caution: Unlocked]".into());
            self.rx_queue.push_back("ok".into());
            return;
        }
        if upper.starts_with("$J=") {
            let body = &upper[3..];
            let rel = body.contains("G91");
            if let Some(x) = Self::parse_word(body, 'X') {
                self.mpos.0 = if rel { self.mpos.0 + x } else { x + self.wco.0 };
            }
            if let Some(y) = Self::parse_word(body, 'Y') {
                self.mpos.1 = if rel { self.mpos.1 + y } else { y + self.wco.1 };
            }
            if let Some(z) = Self::parse_word(body, 'Z') {
                self.mpos.2 = if rel { self.mpos.2 + z } else { z + self.wco.2 };
            }
            if let Some(f) = Self::parse_word(body, 'F') {
                self.feed = f;
            }
            self.rx_queue.push_back("ok".into());
            return;
        }
        if upper.contains("G10") && upper.contains("L20") {
            if let Some(x) = Self::parse_word(&upper, 'X') {
                self.wco.0 = self.mpos.0 - x;
            }
            if let Some(y) = Self::parse_word(&upper, 'Y') {
                self.wco.1 = self.mpos.1 - y;
            }
            if let Some(z) = Self::parse_word(&upper, 'Z') {
                self.wco.2 = self.mpos.2 - z;
            }
            self.rx_queue.push_back("ok".into());
            return;
        }
        if upper.contains("G38.2") {
            self.mpos.2 -= 5.0;
            self.rx_queue.push_back(format!(
                "[PRB:{:.3},{:.3},{:.3}:1]",
                self.mpos.0, self.mpos.1, self.mpos.2
            ));
            self.rx_queue.push_back("ok".into());
            return;
        }
        if upper.contains("G90") {
            self.relative = false;
        }
        if upper.contains("G91") {
            self.relative = true;
        }
        if upper.contains("M3") || upper.contains("M4") {
            if let Some(s) = Self::parse_word(&upper, 'S') {
                self.spindle = s;
            }
        }
        if upper.contains("M5") || upper.contains("M2") {
            self.spindle = 0.0;
        }
        if let Some(f) = Self::parse_word(&upper, 'F') {
            self.feed = f;
        }
        if let Some(x) = Self::parse_word(&upper, 'X') {
            self.mpos.0 = if self.relative { self.mpos.0 + x } else { x + self.wco.0 };
        }
        if let Some(y) = Self::parse_word(&upper, 'Y') {
            self.mpos.1 = if self.relative { self.mpos.1 + y } else { y + self.wco.1 };
        }
        if let Some(z) = Self::parse_word(&upper, 'Z') {
            self.mpos.2 = if self.relative { self.mpos.2 + z } else { z + self.wco.2 };
        }
        if !self.step_delay.is_zero() {
            thread::sleep(self.step_delay);
        }
        self.rx_queue.push_back("ok".into());
    }
}

impl GrblTransport for VirtualGrblTransport {
    fn write_bytes(&mut self, data: &[u8]) -> Result<(), String> {
        for &b in data {
            match b {
                b'?' => {
                    let report = format!(
                        "<{}|MPos:{:.3},{:.3},{:.3}|WCO:{:.3},{:.3},{:.3}|FS:{:.0},{:.0}>",
                        self.state,
                        self.mpos.0,
                        self.mpos.1,
                        self.mpos.2,
                        self.wco.0,
                        self.wco.1,
                        self.wco.2,
                        self.feed,
                        self.spindle
                    );
                    self.rx_queue.push_back(report);
                }
                b'!' => self.state = "Hold".into(),
                b'~' => self.state = "Idle".into(),
                0x18 => {
                    self.state = "Idle".into();
                    self.spindle = 0.0;
                    self.rx_queue.push_back("Grbl 1.1f ['$' for help]".into());
                }
                b'\n' => {
                    let line = std::mem::take(&mut self.line_buf);
                    self.process_line(&line);
                }
                b'\r' => {}
                other => self.line_buf.push(other as char),
            }
        }
        Ok(())
    }

    fn read_line(&mut self) -> Option<String> {
        self.rx_queue.pop_front()
    }
}

// ---------------------------------------------------------------------------
// CNCController (Threaded Character-Counting Streamer)
// ---------------------------------------------------------------------------

struct SharedState {
    status: MachineStatus,
    logs: VecDeque<String>,
    immediate_q: VecDeque<Vec<u8>>,
    stream_lines: Vec<String>,
    stream_idx: usize,
    in_flight_lens: VecDeque<usize>,
    in_flight_bytes: usize,
}

pub struct CNCController {
    shared: Arc<Mutex<SharedState>>,
    stop_flag: Arc<AtomicBool>,
    io_thread: Mutex<Option<JoinHandle<()>>>,
}

impl Default for CNCController {
    fn default() -> Self {
        Self::new()
    }
}

impl CNCController {
    pub fn new() -> Self {
        Self {
            shared: Arc::new(Mutex::new(SharedState {
                status: MachineStatus::default(),
                logs: VecDeque::new(),
                immediate_q: VecDeque::new(),
                stream_lines: Vec::new(),
                stream_idx: 0,
                in_flight_lens: VecDeque::new(),
                in_flight_bytes: 0,
            })),
            stop_flag: Arc::new(AtomicBool::new(false)),
            io_thread: Mutex::new(None),
        }
    }

    pub fn get_status(&self) -> MachineStatus {
        self.shared.lock().unwrap().status.clone()
    }

    pub fn drain_logs(&self, limit: usize) -> Vec<String> {
        let mut guard = self.shared.lock().unwrap();
        let mut out = Vec::new();
        for _ in 0..limit {
            if let Some(msg) = guard.logs.pop_front() {
                out.push(msg);
            } else {
                break;
            }
        }
        out
    }

    fn push_log(shared: &Arc<Mutex<SharedState>>, msg: String) {
        let mut guard = shared.lock().unwrap();
        if guard.logs.len() > 2000 {
            guard.logs.pop_front();
        }
        guard.logs.push_back(msg);
    }

    pub fn connect(&self, port: &str, baud: u32, virtual_delay_ms: u64) -> Result<(), String> {
        self.disconnect();
        let mut transport: Box<dyn GrblTransport> = if port == VIRTUAL_PORT {
            Box::new(VirtualGrblTransport::new(Duration::from_millis(virtual_delay_ms)))
        } else {
            let sp = serialport::new(port, baud)
                .timeout(Duration::from_millis(10))
                .open()
                .map_err(|e| format!("Failed to open {port}: {e}"))?;
            Box::new(RealSerialTransport {
                port: sp,
                rx_buf: String::new(),
            })
        };

        {
            let mut g = self.shared.lock().unwrap();
            g.status = MachineStatus {
                connected: true,
                port: port.to_string(),
                baud,
                firmware: if port == VIRTUAL_PORT { "GRBL 1.1f (Virtual)".into() } else { "GRBL".into() },
                state: "Idle".into(),
                ..MachineStatus::default()
            };
            g.immediate_q.clear();
            g.stream_lines.clear();
            g.stream_idx = 0;
            g.in_flight_lens.clear();
            g.in_flight_bytes = 0;
            g.logs.push_back(format!("[INFO] Connected to {port} @ {baud}"));
        }

        self.stop_flag.store(false, Ordering::SeqCst);
        let shared = Arc::clone(&self.shared);
        let stop = Arc::clone(&self.stop_flag);

        let handle = thread::spawn(move || {
            let mut last_poll = Instant::now();
            while !stop.load(Ordering::Relaxed) {
                // 1. Send immediate commands
                loop {
                    let next_cmd = { shared.lock().unwrap().immediate_q.pop_front() };
                    match next_cmd {
                        Some(bytes) => {
                            if let Err(e) = transport.write_bytes(&bytes) {
                                Self::push_log(&shared, format!("[ERR] Write failed: {e}"));
                            }
                        }
                        None => break,
                    }
                }

                // 2. Stream queued G-code lines respecting 128-byte GRBL RX buffer
                loop {
                    let to_send: Option<String> = {
                        let mut g = shared.lock().unwrap();
                        if g.status.streaming && !g.status.paused && g.stream_idx < g.stream_lines.len() {
                            let line = &g.stream_lines[g.stream_idx];
                            let needed = line.len() + 1;
                            if g.in_flight_bytes + needed <= GRBL_RX_BUFFER_BYTES {
                                let s = format!("{line}\n");
                                g.in_flight_bytes += needed;
                                g.in_flight_lens.push_back(needed);
                                g.stream_idx += 1;
                                g.status.lines_sent = g.stream_idx;
                                Some(s)
                            } else {
                                None
                            }
                        } else {
                            None
                        }
                    };
                    match to_send {
                        Some(s) => {
                            if let Err(e) = transport.write_bytes(s.as_bytes()) {
                                Self::push_log(&shared, format!("[ERR] Stream write failed: {e}"));
                                break;
                            }
                        }
                        None => break,
                    }
                }

                // 3. Periodic status poll
                if last_poll.elapsed() >= Duration::from_millis(120) {
                    let _ = transport.write_bytes(b"?");
                    last_poll = Instant::now();
                }

                // 4. Read responses
                while let Some(line) = transport.read_line() {
                    if line.is_empty() {
                        continue;
                    }
                    if line.starts_with('<') && line.ends_with('>') {
                        let mut g = shared.lock().unwrap();
                        if let Some(updated) = parse_status_report(&line, &g.status) {
                            g.status = updated;
                        }
                    } else if line == "ok" || line.starts_with("error:") {
                        let mut g = shared.lock().unwrap();
                        if let Some(nbytes) = g.in_flight_lens.pop_front() {
                            g.in_flight_bytes = g.in_flight_bytes.saturating_sub(nbytes);
                            if g.status.streaming {
                                g.status.lines_acked += 1;
                                if g.status.lines_acked >= g.status.lines_total {
                                    g.status.streaming = false;
                                    g.logs.push_back("[INFO] Job stream complete.".into());
                                }
                            }
                        }
                        if line.starts_with("error:") {
                            g.status.last_error = line.clone();
                            g.logs.push_back(format!("< {line}"));
                        }
                    } else {
                        let mut g = shared.lock().unwrap();
                        if line.starts_with("Grbl") {
                            g.status.firmware = line.clone();
                        }
                        g.logs.push_back(format!("< {line}"));
                    }
                }

                thread::sleep(Duration::from_millis(4));
            }
        });

        *self.io_thread.lock().unwrap() = Some(handle);
        Ok(())
    }

    pub fn disconnect(&self) {
        self.stop_flag.store(true, Ordering::SeqCst);
        if let Some(h) = self.io_thread.lock().unwrap().take() {
            let _ = h.join();
        }
        let mut g = self.shared.lock().unwrap();
        if g.status.connected {
            g.logs.push_back("[INFO] Disconnected.".into());
        }
        g.status = MachineStatus::default();
        g.stream_lines.clear();
        g.stream_idx = 0;
        g.in_flight_lens.clear();
        g.in_flight_bytes = 0;
    }

    pub fn send_command(&self, cmd: &str) {
        let trimmed = cmd.trim();
        if trimmed.is_empty() {
            return;
        }
        let mut g = self.shared.lock().unwrap();
        if !g.status.connected {
            return;
        }
        g.logs.push_back(format!("> {trimmed}"));
        g.immediate_q.push_back(format!("{trimmed}\n").into_bytes());
    }

    pub fn jog(&self, dx: f64, dy: f64, dz: f64, feed_mm_min: f64) {
        self.send_command(&format!(
            "$J=G91 G21 X{:.3} Y{:.3} Z{:.3} F{:.0}",
            dx,
            dy,
            dz,
            feed_mm_min.max(50.0)
        ));
    }

    pub fn home(&self) {
        self.send_command("$H");
    }

    pub fn unlock(&self) {
        self.send_command("$X");
    }

    pub fn zero_work(&self, x: bool, y: bool, z: bool) {
        let mut parts = vec!["G10 L20 P1".to_string()];
        if x {
            parts.push("X0".into());
        }
        if y {
            parts.push("Y0".into());
        }
        if z {
            parts.push("Z0".into());
        }
        if parts.len() > 1 {
            self.send_command(&parts.join(" "));
        }
    }

    pub fn probe_z(&self, max_travel_mm: f64, feed_mm_min: f64, plate_thickness_mm: f64) {
        self.send_command(&format!(
            "G38.2 Z-{:.3} F{:.0}",
            max_travel_mm.abs().max(1.0),
            feed_mm_min.max(20.0)
        ));
        self.send_command(&format!("G10 L20 P1 Z{:.3}", plate_thickness_mm));
    }

    pub fn start_stream(&self, gcode_text: &str) -> Result<usize, String> {
        let lines = prepare_gcode_lines(gcode_text);
        if lines.is_empty() {
            return Err("No G-code lines to stream.".into());
        }
        let count = lines.len();
        let mut g = self.shared.lock().unwrap();
        if !g.status.connected {
            return Err("Not connected to CNC controller.".into());
        }
        g.stream_lines = lines;
        g.stream_idx = 0;
        g.in_flight_lens.clear();
        g.in_flight_bytes = 0;
        g.status.streaming = true;
        g.status.paused = false;
        g.status.lines_sent = 0;
        g.status.lines_acked = 0;
        g.status.lines_total = count;
        g.logs.push_back(format!("[INFO] Starting G-code stream ({count} lines)..."));
        Ok(count)
    }

    pub fn pause_stream(&self) {
        let mut g = self.shared.lock().unwrap();
        g.status.paused = true;
        g.immediate_q.push_back(b"!".to_vec());
        g.logs.push_back("[INFO] Feed Hold (!)".into());
    }

    pub fn resume_stream(&self) {
        let mut g = self.shared.lock().unwrap();
        g.status.paused = false;
        g.immediate_q.push_back(b"~".to_vec());
        g.logs.push_back("[INFO] Cycle Start / Resume (~)".into());
    }

    pub fn stop_stream(&self) {
        let mut g = self.shared.lock().unwrap();
        g.status.streaming = false;
        g.status.paused = false;
        g.stream_lines.clear();
        g.stream_idx = 0;
        g.in_flight_lens.clear();
        g.in_flight_bytes = 0;
        g.immediate_q.push_back(vec![0x18]);
        g.logs.push_back("[INFO] Stream stopped & Soft Reset (0x18)".into());
    }

    pub fn soft_reset(&self) {
        self.stop_stream();
    }
}

impl Drop for CNCController {
    fn drop(&mut self) {
        self.disconnect();
    }
}
