//! Theme palettes and egui Visuals builders for CarveForge.

use egui::{Color32, Stroke, Visuals};

#[derive(Debug, Clone, Copy)]
pub struct ThemePalette {
    pub id: &'static str,
    pub label: &'static str,
    pub is_dark: bool,
    pub bg: [u8; 3],
    pub surface: [u8; 3],
    pub panel: [u8; 3],
    pub border: [u8; 3],
    pub text: [u8; 3],
    pub muted: [u8; 3],
    pub accent: [u8; 3],
    pub accent_fg: [u8; 3],
    pub canvas_bg: [f32; 3],
    pub grid_minor: [f32; 3],
    pub grid_major: [f32; 3],
    pub ruler_bg: [f32; 3],
    pub ruler_fg: [f32; 3],
    pub datum_color: [f32; 3],
    pub vector_idle: [f32; 3],
    pub vector_selected: [f32; 3],
}

impl ThemePalette {
    pub fn rgb_to_color32(rgb: [f32; 3], alpha: f32) -> Color32 {
        Color32::from_rgba_unmultiplied(
            (rgb[0].clamp(0.0, 1.0) * 255.0) as u8,
            (rgb[1].clamp(0.0, 1.0) * 255.0) as u8,
            (rgb[2].clamp(0.0, 1.0) * 255.0) as u8,
            (alpha.clamp(0.0, 1.0) * 255.0) as u8,
        )
    }

    pub fn bg_color(&self) -> Color32 {
        Color32::from_rgb(self.bg[0], self.bg[1], self.bg[2])
    }

    pub fn surface_color(&self) -> Color32 {
        Color32::from_rgb(self.surface[0], self.surface[1], self.surface[2])
    }

    pub fn panel_color(&self) -> Color32 {
        Color32::from_rgb(self.panel[0], self.panel[1], self.panel[2])
    }

    pub fn border_color(&self) -> Color32 {
        Color32::from_rgb(self.border[0], self.border[1], self.border[2])
    }

    pub fn text_color(&self) -> Color32 {
        Color32::from_rgb(self.text[0], self.text[1], self.text[2])
    }

    pub fn muted_color(&self) -> Color32 {
        Color32::from_rgb(self.muted[0], self.muted[1], self.muted[2])
    }

    pub fn accent_color(&self) -> Color32 {
        Color32::from_rgb(self.accent[0], self.accent[1], self.accent[2])
    }

    pub fn to_egui_visuals(&self) -> Visuals {
        let mut v = if self.is_dark {
            Visuals::dark()
        } else {
            Visuals::light()
        };
        v.panel_fill = self.surface_color();
        v.window_fill = self.panel_color();
        v.extreme_bg_color = self.bg_color();
        v.faint_bg_color = self.panel_color();
        v.window_stroke = Stroke::new(1.0, self.border_color());
        v.widgets.noninteractive.bg_fill = self.panel_color();
        v.widgets.noninteractive.fg_stroke = Stroke::new(1.0, self.text_color());
        v.widgets.noninteractive.bg_stroke = Stroke::new(1.0, self.border_color());
        v.widgets.inactive.bg_fill = self.panel_color();
        v.widgets.inactive.fg_stroke = Stroke::new(1.0, self.text_color());
        v.widgets.inactive.bg_stroke = Stroke::new(1.0, self.border_color());
        v.widgets.hovered.bg_fill = self.border_color();
        v.widgets.hovered.fg_stroke = Stroke::new(1.0, self.text_color());
        v.widgets.hovered.bg_stroke = Stroke::new(1.0, self.accent_color());
        v.widgets.active.bg_fill = self.accent_color();
        v.widgets.active.fg_stroke = Stroke::new(
            1.0,
            Color32::from_rgb(self.accent_fg[0], self.accent_fg[1], self.accent_fg[2]),
        );
        v.selection.bg_fill = self.accent_color().linear_multiply(0.35);
        v.selection.stroke = Stroke::new(1.0, self.accent_color());
        v
    }
}

pub const THEMES: &[ThemePalette] = &[
    ThemePalette {
        id: "charcoal",
        label: "Workshop Charcoal",
        is_dark: true,
        bg: [0x18, 0x1a, 0x1f],
        surface: [0x20, 0x23, 0x2a],
        panel: [0x26, 0x2a, 0x33],
        border: [0x34, 0x3a, 0x46],
        text: [0xec, 0xef, 0xf4],
        muted: [0x9a, 0xa3, 0xb2],
        accent: [0x38, 0xbd, 0xf8],
        accent_fg: [0x08, 0x13, 0x1a],
        canvas_bg: [0.10, 0.11, 0.13],
        grid_minor: [0.15, 0.17, 0.20],
        grid_major: [0.23, 0.26, 0.31],
        ruler_bg: [0.13, 0.15, 0.18],
        ruler_fg: [0.68, 0.73, 0.80],
        datum_color: [0.98, 0.45, 0.35],
        vector_idle: [0.82, 0.86, 0.92],
        vector_selected: [0.22, 0.78, 0.98],
    },
    ThemePalette {
        id: "midnight",
        label: "Midnight Blueprint",
        is_dark: true,
        bg: [0x0f, 0x17, 0x2a],
        surface: [0x15, 0x20, 0x38],
        panel: [0x1b, 0x29, 0x45],
        border: [0x2a, 0x3d, 0x66],
        text: [0xe2, 0xe8, 0xf0],
        muted: [0x94, 0xa3, 0xb8],
        accent: [0x60, 0xa5, 0xfa],
        accent_fg: [0x08, 0x12, 0x26],
        canvas_bg: [0.06, 0.10, 0.18],
        grid_minor: [0.10, 0.16, 0.28],
        grid_major: [0.17, 0.25, 0.42],
        ruler_bg: [0.08, 0.13, 0.23],
        ruler_fg: [0.65, 0.76, 0.90],
        datum_color: [0.98, 0.55, 0.30],
        vector_idle: [0.80, 0.89, 0.99],
        vector_selected: [0.98, 0.78, 0.25],
    },
    ThemePalette {
        id: "slate",
        label: "Industrial Slate",
        is_dark: true,
        bg: [0x1a, 0x1c, 0x20],
        surface: [0x23, 0x26, 0x2b],
        panel: [0x2b, 0x2f, 0x36],
        border: [0x3c, 0x42, 0x4d],
        text: [0xf1, 0xf5, 0xf9],
        muted: [0x94, 0xa3, 0xb8],
        accent: [0xf5, 0x9e, 0x0b],
        accent_fg: [0x1c, 0x13, 0x04],
        canvas_bg: [0.11, 0.12, 0.14],
        grid_minor: [0.16, 0.18, 0.21],
        grid_major: [0.25, 0.28, 0.33],
        ruler_bg: [0.14, 0.15, 0.18],
        ruler_fg: [0.74, 0.78, 0.84],
        datum_color: [0.98, 0.45, 0.28],
        vector_idle: [0.86, 0.88, 0.92],
        vector_selected: [0.98, 0.68, 0.15],
    },
    ThemePalette {
        id: "light",
        label: "Studio Daylight",
        is_dark: false,
        bg: [0xf1, 0xf4, 0xf8],
        surface: [0xff, 0xff, 0xff],
        panel: [0xe6, 0xeb, 0xf2],
        border: [0xcb, 0xd5, 0xe1],
        text: [0x0f, 0x17, 0x2a],
        muted: [0x47, 0x55, 0x69],
        accent: [0x02, 0x84, 0xc7],
        accent_fg: [0xff, 0xff, 0xff],
        canvas_bg: [0.93, 0.95, 0.97],
        grid_minor: [0.86, 0.89, 0.93],
        grid_major: [0.74, 0.79, 0.86],
        ruler_bg: [0.89, 0.91, 0.95],
        ruler_fg: [0.28, 0.33, 0.42],
        datum_color: [0.86, 0.20, 0.18],
        vector_idle: [0.12, 0.18, 0.28],
        vector_selected: [0.01, 0.50, 0.80],
    },
];

pub fn get_theme(id: &str) -> &'static ThemePalette {
    THEMES.iter().find(|t| t.id == id).unwrap_or(&THEMES[0])
}
