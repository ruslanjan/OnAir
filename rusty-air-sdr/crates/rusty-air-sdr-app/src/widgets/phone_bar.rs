// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The top bar and the tab bar of the phone layout (`app::mobile`).
//!
//! The top bar has the same parts as the top bar of the desktop layout
//! (`toolbar`), in two short rows that fit a phone in portrait: Start/Stop,
//! the frequency and the star; then the mode, the state and the volume.
//! The tab bar is at the bottom of the screen, where a thumb reaches it.

use crate::settings::Settings;
use crate::widgets::cleanup_popup::cleanup_button;
use crate::widgets::icons::{Icon, icon_button};
use crate::widgets::toolbar::{ToolbarOut, ToolbarState, freq_display, star_button};
use egui::{Color32, RichText, Ui, vec2};
use rusty_air_sdr_modes::registry;

/// Height of a button of the phone bars (points): a finger needs 44 or more.
pub const TOUCH_H: f32 = 46.0;

/// The tabs at the bottom of the phone layout.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PhoneTab {
    /// The spectrum and the waterfall.
    #[default]
    Spectrum,
    /// The radio: source, gain, tuner, display.
    Radio,
    /// The mode list.
    Modes,
    /// What the mode decodes.
    Decodes,
    /// The other pages, the menus and the settings.
    More,
}

impl PhoneTab {
    pub const ALL: [PhoneTab; 5] = [PhoneTab::Spectrum, PhoneTab::Radio, PhoneTab::Modes, PhoneTab::Decodes, PhoneTab::More];

    pub fn name(self) -> &'static str {
        match self {
            PhoneTab::Spectrum => "Spectrum",
            PhoneTab::Radio => "Radio",
            PhoneTab::Modes => "Modes",
            PhoneTab::Decodes => "Decodes",
            PhoneTab::More => "More",
        }
    }

    fn tip(self) -> &'static str {
        match self {
            PhoneTab::Spectrum => "The spectrum and the waterfall",
            PhoneTab::Radio => "The radio: source, gain, tuner and display",
            PhoneTab::Modes => "Choose the mode",
            PhoneTab::Decodes => "What the mode decodes",
            PhoneTab::More => "Transmit, Ham, Scan, the menus and the settings",
        }
    }
}

/// What the phone top bar asks for, more than the desktop top bar.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct PhoneBarOut {
    pub bar: ToolbarOut,
    /// The mode name was pressed: show the mode list.
    pub open_modes: bool,
}

/// A window this wide (points) has the two rows of the top bar side by
/// side: a phone on its side.
const ONE_ROW_WIDTH: f32 = 640.0;

/// The top bar of the phone layout.
pub fn phone_bar(ui: &mut Ui, s: &mut Settings, st: &ToolbarState<'_>) -> PhoneBarOut {
    let mut out = PhoneBarOut::default();
    ui.add_space(4.0);
    if ui.available_width() >= ONE_ROW_WIDTH {
        ui.horizontal(|ui| {
            tune_row(ui, st, &mut out);
            ui.separator();
            mode_row(ui, s, st, &mut out);
        });
    } else {
        ui.horizontal(|ui| tune_row(ui, st, &mut out));
        ui.horizontal(|ui| mode_row(ui, s, st, &mut out));
    }
    ui.add_space(2.0);
    out
}

/// Start/Stop, the frequency and the star.
fn tune_row(ui: &mut Ui, st: &ToolbarState<'_>, out: &mut PhoneBarOut) {
    let (label, icon, fill) =
        if st.running { ("Stop", Icon::Stop, Color32::from_rgb(200, 55, 50)) } else { ("Start", Icon::Play, Color32::from_rgb(40, 140, 70)) };
    if icon_button(ui, icon, label, false, false, vec2(52.0, TOUCH_H), Some((fill, Color32::WHITE))).clicked() {
        if st.running {
            out.bar.stop = true;
        } else {
            out.bar.start = true;
        }
    }
    // the digits are 250 points wide: a narrow phone scrolls them sideways
    egui::ScrollArea::horizontal().id_salt("phone-freq").max_width((ui.available_width() - 34.0).max(80.0)).show(ui, |ui| {
        let mut listen = st.listen;
        if freq_display(ui, &mut listen, ui.make_persistent_id("phone-digits")) {
            out.bar.tune = Some(listen);
        }
    });
    if star_button(ui, st.starred).clicked() {
        out.bar.star = true;
    }
}

/// The mode, the state and the volume.
fn mode_row(ui: &mut Ui, s: &mut Settings, st: &ToolbarState<'_>, out: &mut PhoneBarOut) {
    let name = RichText::new(registry::name(s.mode)).strong();
    if ui.add(egui::Button::new(name).min_size(vec2(0.0, 34.0))).on_hover_text("Choose the mode").clicked() {
        out.open_modes = true;
    }
    let ok = Color32::from_rgb(110, 200, 120);
    match (st.running, st.status.locked) {
        (true, true) => ui.colored_label(ok, "locked"),
        (true, false) => ui.weak("searching"),
        (false, _) => ui.weak("stopped"),
    };
    if st.recording {
        ui.colored_label(Color32::from_rgb(220, 60, 50), RichText::new("REC").strong());
    }
    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
        cleanup_button(ui, &mut s.cleanup, &mut s.cleanup_advanced, s.mode, st.cleanup);
        let icon = if s.muted { Icon::SpeakerOff } else { Icon::Speaker };
        // right to left: the slider first, then the mute button on its left
        ui.spacing_mut().slider_width = (ui.available_width() - 48.0).clamp(40.0, 160.0);
        ui.add_enabled(!s.muted, egui::Slider::new(&mut s.volume, 0.0..=1.0).show_value(false)).on_hover_text(format!("Volume {:.0} %", s.volume * 100.0));
        if icon_button(ui, icon, "Mute", false, s.muted, vec2(40.0, 34.0), None).clicked() {
            s.muted = !s.muted;
        }
    });
}

/// The tab bar at the bottom of the phone layout: equal buttons over the
/// whole width. Returns the tab that was pressed. `selected`: None when a
/// page of the More tab (Transmit, Ham, Scan) is on the screen.
pub fn phone_tabs(ui: &mut Ui, selected: PhoneTab) -> Option<PhoneTab> {
    let mut picked = None;
    ui.add_space(2.0);
    ui.horizontal(|ui| {
        let n = PhoneTab::ALL.len() as f32;
        let gap = 2.0;
        ui.spacing_mut().item_spacing.x = gap;
        let w = ((ui.available_width() - gap * (n - 1.0)) / n).floor().max(40.0);
        for t in PhoneTab::ALL {
            let text = RichText::new(t.name()).size(13.0);
            let b = egui::Button::selectable(t == selected, text).min_size(vec2(w, TOUCH_H));
            if ui.add_sized(vec2(w, TOUCH_H), b).on_hover_text(t.tip()).clicked() {
                picked = Some(t);
            }
        }
    });
    ui.add_space(2.0);
    picked
}
