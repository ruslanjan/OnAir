// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The preferences that are not part of the receiver: time, power use and
//! the other items of the View menu and the Settings window. They are a
//! part of [`crate::settings::Settings`] and are saved with it.

use serde::{Deserialize, Serialize};
use std::time::{Duration, SystemTime};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct Prefs {
    /// Clocks and time stamps of the status bar in local time (false: UTC).
    pub local_time: bool,
    /// Local time minus UTC, in minutes (RustyAirSDR does not read the time zone
    /// of the system; the user sets it once).
    pub utc_offset_min: i32,
    /// Low power: the screen is drawn less often (10 frames per second).
    pub low_power: bool,
    /// Draw the screen 2 times per second while the window is minimized or
    /// not in front.
    pub save_power_hidden: bool,
    /// The mouse wheel on the spectrum zooms (false: it tunes).
    pub wheel_zooms: bool,
    /// Ask before the app closes.
    pub confirm_quit: bool,
    /// Streamer mode: the call sign, the position and file paths are not
    /// shown on the screen.
    pub streamer: bool,
    /// No grid lines on the spectrum.
    pub hide_grid: bool,
    /// A line at the noise floor of the spectrum.
    pub floor_line: bool,
    /// Only a double click tunes (a single click on the spectrum does nothing).
    pub double_click_tunes: bool,
    /// No animations.
    pub reduce_motion: bool,
    /// Start on `startup_hz` and not on the last frequency.
    pub startup_fixed: bool,
    pub startup_hz: f64,
    /// The engine selects the FFT size (from the sample rate).
    pub fft_auto: bool,
    /// DC spike: only remove it (false: tune the radio beside the channel
    /// where that helps, the default of the engine).
    pub dc_remove_only: bool,
    /// No search for a station in a recording of the FM broadcast band.
    pub no_station_search: bool,
    /// More contrast between the text and the background.
    pub high_contrast: bool,
    /// The colour of selected controls.
    pub accent: Accent,
    /// Touch interface: larger controls.
    pub touch: bool,
    /// The phone layout (`app::mobile`).
    pub phone: PhoneLayout,
    /// The lesson and the step that the Lessons window shows.
    pub lesson: usize,
    pub lesson_step: usize,
    /// The Lessons window opened once (it opens by itself at the first start).
    pub first_run_done: bool,
    /// Rows the Decodes table keeps (0: [`crate::widgets::decodes::MAX_ROWS`]).
    pub decode_rows: usize,
}

/// When the window uses the phone layout: one column, tabs at the bottom.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum PhoneLayout {
    /// On a phone (Android) and in a narrow window.
    #[default]
    Auto,
    On,
    Off,
}

impl PhoneLayout {
    pub const ALL: [PhoneLayout; 3] = [PhoneLayout::Auto, PhoneLayout::On, PhoneLayout::Off];

    pub fn name(self) -> &'static str {
        match self {
            PhoneLayout::Auto => "Automatic",
            PhoneLayout::On => "On",
            PhoneLayout::Off => "Off",
        }
    }

    /// True when a window of `size` (points) uses the phone layout.
    /// `phone`: the program runs on a phone.
    pub fn active(self, size: egui::Vec2, phone: bool) -> bool {
        match self {
            PhoneLayout::On => true,
            PhoneLayout::Off => false,
            PhoneLayout::Auto => phone || size.x < PHONE_WIDTH || size.y < PHONE_HEIGHT,
        }
    }
}

/// A window narrower than this (points) uses the phone layout by itself.
pub const PHONE_WIDTH: f32 = 600.0;
/// A window lower than this (points) also does: a phone on its side.
pub const PHONE_HEIGHT: f32 = 480.0;

impl Prefs {
    pub fn sanitized(mut self) -> Prefs {
        self.utc_offset_min = self.utc_offset_min.clamp(-14 * 60, 14 * 60);
        if !crate::widgets::decodes::ROW_CHOICES.contains(&self.decode_rows) {
            self.decode_rows = 0;
        }
        self
    }

    /// Rows the Decodes table keeps.
    pub fn decode_rows(&self) -> usize {
        if self.decode_rows == 0 { crate::widgets::decodes::MAX_ROWS } else { self.decode_rows }
    }

    /// "UTC" or "UTC+5", the name of the clock.
    pub fn zone_text(&self) -> String {
        if !self.local_time {
            return "UTC".to_owned();
        }
        let (h, m) = (self.utc_offset_min / 60, (self.utc_offset_min % 60).abs());
        if m == 0 { format!("UTC{h:+}") } else { format!("UTC{h:+}:{m:02}") }
    }

    /// `t` moved to the time of the clock.
    pub fn clock_time(&self, t: SystemTime) -> SystemTime {
        if !self.local_time {
            return t;
        }
        let d = Duration::from_secs(u64::from(self.utc_offset_min.unsigned_abs()) * 60);
        if self.utc_offset_min >= 0 { t + d } else { t.checked_sub(d).unwrap_or(t) }
    }

    /// The time between two frames while the receiver runs. `normal`: the
    /// time without the power options. `hidden`: the window is minimized
    /// or not in front.
    pub fn frame_period(&self, normal: Duration, hidden: bool) -> Duration {
        if hidden && self.save_power_hidden {
            normal.max(Duration::from_millis(500))
        } else if self.low_power {
            normal.max(Duration::from_millis(100))
        } else {
            normal
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn phone_layout_follows_the_width() {
        let (phone, side, desk) = (egui::vec2(360.0, 760.0), egui::vec2(800.0, 390.0), egui::vec2(1400.0, 840.0));
        assert!(PhoneLayout::Auto.active(phone, false));
        assert!(PhoneLayout::Auto.active(side, false));
        assert!(!PhoneLayout::Auto.active(desk, false));
        assert!(PhoneLayout::Auto.active(desk, true));
        assert!(PhoneLayout::On.active(desk, false));
        assert!(!PhoneLayout::Off.active(phone, true));
    }

    #[test]
    fn clock_and_power() {
        let mut p = Prefs::default();
        let t = SystemTime::UNIX_EPOCH + Duration::from_secs(3600);
        assert_eq!((p.zone_text().as_str(), p.clock_time(t)), ("UTC", t));
        p.local_time = true;
        p.utc_offset_min = 5 * 60;
        assert_eq!(p.zone_text(), "UTC+5");
        assert_eq!(p.clock_time(t), t + Duration::from_secs(5 * 3600));
        p.utc_offset_min = -210;
        assert_eq!(p.zone_text(), "UTC-3:30");
        let f = Duration::from_millis(33);
        assert_eq!(p.frame_period(f, true), f);
        p.low_power = true;
        assert_eq!(p.frame_period(f, false), Duration::from_millis(100));
        p.save_power_hidden = true;
        assert_eq!(p.frame_period(f, true), Duration::from_millis(500));
        assert_eq!(Prefs { utc_offset_min: 9999, ..Prefs::default() }.sanitized().utc_offset_min, 840);
    }
}

/// The colour of selected controls and links.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash, Serialize, Deserialize)]
pub enum Accent {
    #[default]
    Standard,
    Blue,
    Green,
    Amber,
    Red,
    Violet,
}

impl Accent {
    pub const ALL: [Accent; 6] = [Accent::Standard, Accent::Blue, Accent::Green, Accent::Amber, Accent::Red, Accent::Violet];

    pub fn name(self) -> &'static str {
        match self {
            Accent::Standard => "Standard",
            Accent::Blue => "Blue",
            Accent::Green => "Green",
            Accent::Amber => "Amber",
            Accent::Red => "Red",
            Accent::Violet => "Violet",
        }
    }

    /// The colour; `None` keeps the colour of the theme.
    pub fn color(self) -> Option<egui::Color32> {
        let c = egui::Color32::from_rgb;
        match self {
            Accent::Standard => None,
            Accent::Blue => Some(c(40, 120, 220)),
            Accent::Green => Some(c(40, 150, 90)),
            Accent::Amber => Some(c(200, 130, 20)),
            Accent::Red => Some(c(200, 60, 60)),
            Accent::Violet => Some(c(130, 90, 210)),
        }
    }
}

/// Sets the theme with the accent colour and the contrast.
pub fn apply_look(ctx: &egui::Context, dark: bool, p: &Prefs) {
    ctx.set_theme(if dark { egui::ThemePreference::Dark } else { egui::ThemePreference::Light });
    let mut v = if dark { egui::Visuals::dark() } else { egui::Visuals::light() };
    if let Some(a) = p.accent.color() {
        v.selection.bg_fill = a;
        v.selection.stroke.color = if dark { egui::Color32::WHITE } else { egui::Color32::BLACK };
        v.hyperlink_color = if dark { a.gamma_multiply(1.4) } else { a };
        v.widgets.active.bg_stroke.color = a;
    }
    if p.high_contrast {
        let (text, back, line) = if dark { (egui::Color32::WHITE, egui::Color32::BLACK, egui::Color32::from_gray(200)) } else { (egui::Color32::BLACK, egui::Color32::WHITE, egui::Color32::from_gray(40)) };
        v.override_text_color = Some(text);
        (v.panel_fill, v.window_fill, v.extreme_bg_color) = (back, back, back);
        v.window_stroke.color = line;
        for w in [&mut v.widgets.noninteractive, &mut v.widgets.inactive, &mut v.widgets.hovered, &mut v.widgets.active, &mut v.widgets.open] {
            w.bg_stroke = egui::Stroke::new(1.0, line);
            w.fg_stroke.color = text;
        }
    }
    ctx.set_visuals_of(if dark { egui::Theme::Dark } else { egui::Theme::Light }, v);
}

impl Prefs {
    /// What the engine does about the DC spike (`on`: the "DC spike" setting).
    pub fn dc_mode(&self, on: bool) -> rusty_air_sdr_engine::DcMode {
        match (on, self.dc_remove_only) {
            (false, _) => rusty_air_sdr_engine::DcMode::Off,
            (true, true) => rusty_air_sdr_engine::DcMode::Remove,
            (true, false) => rusty_air_sdr_engine::DcMode::TuneBeside,
        }
    }

    /// The FFT size for the engine: 0 is automatic.
    pub fn fft_for_engine(&self, size: usize) -> usize {
        if self.fft_auto { 0 } else { size }
    }
}

/// The names of the DC spike choices, in the order of the list.
pub const DC_CHOICES: [(bool, bool, &str, &str); 3] = [
    (true, false, "Tune beside", "Tunes the radio beside a narrow channel, so the spike is outside the channel. Wide modes: as Remove."),
    (true, true, "Remove", "Removes the spike from the samples. A signal exactly on the centre loses its carrier."),
    (false, false, "Keep", "The samples stay as the radio gives them."),
];

/// The list of the DC spike choices. `on` is the "DC spike" setting.
pub fn dc_choice(ui: &mut egui::Ui, salt: &str, on: &mut bool, p: &mut Prefs) {
    let now = DC_CHOICES.iter().find(|c| c.0 == *on && (!*on || c.1 == p.dc_remove_only)).map_or("Keep", |c| c.2);
    egui::ComboBox::from_id_salt(salt).selected_text(now).width(140.0).show_ui(ui, |ui| {
        for (o, only, name, help) in DC_CHOICES {
            if ui.selectable_label(now == name, name).on_hover_text(help).clicked() {
                *on = o;
                if o {
                    p.dc_remove_only = only;
                }
            }
        }
    });
}

/// The list of the FFT sizes, with "Automatic".
pub fn fft_choice(ui: &mut egui::Ui, salt: &str, size: &mut usize, p: &mut Prefs) {
    let now = if p.fft_auto { "Automatic".to_owned() } else { size.to_string() };
    egui::ComboBox::from_id_salt(salt).selected_text(now).show_ui(ui, |ui| {
        if ui.selectable_label(p.fft_auto, "Automatic").on_hover_text("The engine selects the size from the sample rate").clicked() {
            p.fft_auto = true;
        }
        for n in crate::settings::FFT_SIZES {
            if ui.selectable_label(!p.fft_auto && *size == n, n.to_string()).clicked() {
                (*size, p.fft_auto) = (n, false);
            }
        }
    });
}

#[cfg(test)]
mod engine_tests {
    use super::*;
    use rusty_air_sdr_engine::DcMode;

    #[test]
    fn dc_mode_and_fft_size_for_the_engine() {
        let mut p = Prefs::default();
        assert_eq!(p.dc_mode(true), DcMode::TuneBeside);
        assert_eq!(p.dc_mode(false), DcMode::Off);
        p.dc_remove_only = true;
        assert_eq!(p.dc_mode(true), DcMode::Remove);
        assert_eq!(p.dc_mode(false), DcMode::Off);
        assert_eq!(p.fft_for_engine(4096), 4096);
        p.fft_auto = true;
        assert_eq!(p.fft_for_engine(4096), 0);
    }
}
