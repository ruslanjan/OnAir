// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Tuner section of the left panel (port of the C++ `sampleRateControl`
//! and `secondModeControl`): the RATE box and the "Second mode" button with
//! its pop-up. They edit the saved settings; the app sends them to the
//! engine.

use crate::format::parse_rate;
use crate::radio_saved::{RadioSaved, msps_text, second_fit};
use crate::settings::SourceType;
use egui::{Color32, RichText, Ui};
use onair_core::{Hz, ModeId};
use onair_engine::Snapshot;
use onair_modes::registry;

const AMBER: Color32 = Color32::from_rgb(240, 185, 75);

/// Text of the fields of the Tuner section (kept between frames).
#[derive(Default)]
pub struct TunerText {
    /// "Manual…": the rate being typed (None: the field is not shown).
    manual: Option<String>,
    /// The frequency of the second mode while it is typed.
    second_mhz: Option<String>,
}

/// The rate that Auto gives for the mode (the engine's value, or the
/// registry's before the engine said it).
fn auto_rate(snap: &Snapshot, mode: ModeId) -> f64 {
    if snap.auto_rate > 0.0 { snap.auto_rate } else { registry::info(mode).map_or(0.0, |i| i.source_rate) }
}

/// The text of the RATE box: "Auto (2 Msps)" or the chosen rate.
pub fn rate_text(chosen: Option<f64>, auto: f64) -> String {
    match chosen {
        Some(r) => msps_text(r),
        None => format!("Auto ({})", msps_text(auto)),
    }
}

/// The detail behind the "(?)" beside the RATE box.
pub fn rate_help(snap: &Snapshot, mode: ModeId) -> String {
    let mut t = String::new();
    if let Some(i) = registry::info(mode) {
        t.push_str(&format!("This mode asks for {}.\n", msps_text(i.source_rate)));
    }
    if let (Some(lo), Some(hi)) = (snap.rates.iter().copied().reduce(f64::min), snap.rates.iter().copied().reduce(f64::max)) {
        t.push_str(&format!("This radio: {} to {}.\n", msps_text(lo), msps_text(hi)));
    }
    t.push_str("A higher rate shows more spectrum but needs more USB bandwidth and processor time: when samples are lost, choose a lower rate.");
    if snap.running && snap.asked_rate > 0.0 {
        t.push_str(&format!("\nThe radio was asked for {}.", msps_text(snap.asked_rate)));
    }
    t
}

/// The RATE row. `source`: the kind of source of the Source section.
pub fn rate_row(ui: &mut Ui, saved: &mut RadioSaved, text: &mut TunerText, mode: ModeId, snap: &Snapshot, source: SourceType) {
    ui.horizontal(|ui| {
        let name = ui.weak("RATE").on_hover_text("Sample rate of the radio for this mode").id;
        if source == SourceType::File {
            let rate = if snap.sample_rate > 0.0 { snap.sample_rate } else { auto_rate(snap, mode) };
            ui.label(format!("{} (file)", msps_text(rate))).on_hover_text("A recording plays at the rate it was made at: set it with the file.");
            return;
        }
        let chosen = saved.rate_for(mode);
        let auto = auto_rate(snap, mode);
        let mut pick: Option<Option<f64>> = None;
        egui::ComboBox::from_id_salt("side-rate")
            .selected_text(rate_text(chosen, auto))
            .width(130.0)
            .show_ui(ui, |ui| {
                if ui.selectable_label(chosen.is_none(), rate_text(None, auto)).clicked() {
                    pick = Some(None);
                }
                for &r in &snap.rates {
                    if ui.selectable_label(chosen.is_some_and(|c| (c - r).abs() <= 1.0), msps_text(r)).clicked() {
                        pick = Some(Some(r));
                    }
                }
                ui.separator();
                if ui.selectable_label(false, "Manual…").clicked() {
                    text.manual = Some(chosen.map_or_else(String::new, |c| format!("{}", c / 1e6)));
                }
            })
            .response
            .labelled_by(name)
            .on_hover_text("Sample rate of the radio for this mode, remembered for the mode. Auto is the mode's own rate.");
        if let Some(p) = pick {
            saved.set_rate(mode, p);
            text.manual = None;
        }
        ui.weak("(?)").on_hover_text(format!("About the sample rate\n\n{}", rate_help(snap, mode)));
    });
    if let Some(buf) = text.manual.as_mut() {
        let mut done = false;
        ui.horizontal(|ui| {
            let name = ui.weak("Rate").id;
            let r = ui.add(egui::TextEdit::singleline(buf).desired_width(70.0).hint_text("2.4")).labelled_by(name);
            ui.weak("Msps");
            let enter = r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
            if ui.small_button("Set").clicked() || enter {
                // a bare number is in Msps; "250k" and "2.4M" are taken too
                let typed = buf.trim();
                let rate = typed.parse::<f64>().ok().map(|v| v * 1e6).or_else(|| parse_rate(typed));
                if let Some(rate) = rate.filter(|r| (1e3..=1e9).contains(r)) {
                    saved.set_rate(mode, Some(rate));
                    done = true;
                }
            }
            if ui.small_button("Cancel").clicked() {
                done = true;
            }
        });
        if done {
            text.manual = None;
        }
    }
    if let Some(note) = &snap.rate_note {
        ui.label(RichText::new(note).color(AMBER).small());
    }
}

/// The text of the "Second mode" button.
pub fn second_button_text(saved: &RadioSaved) -> String {
    match saved.second.spec() {
        Some(s) => format!("Second: {} {:.3} MHz", registry::name(s.mode), s.freq / 1e6),
        None => "Second mode".to_owned(),
    }
}

/// The "Second mode" button and its pop-up. `tuned`: the tuned antenna
/// frequency (the start value of the frequency).
pub fn second_mode(ui: &mut Ui, saved: &mut RadioSaved, text: &mut TunerText, mode: ModeId, snap: &Snapshot, tuned: Hz) {
    let button = ui
        .button(second_button_text(saved))
        .on_hover_text("Decode a second mode from the same radio samples. Its frequency must lie inside the band the radio captures.");
    egui::Popup::from_toggle_button_response(&button).close_behavior(egui::PopupCloseBehavior::CloseOnClickOutside).width(380.0).show(|ui| {
        ui.set_min_width(340.0);
        second_popup(ui, saved, text, mode, snap, tuned);
    });
}

/// The contents of the pop-up (also used by the tests).
pub fn second_popup(ui: &mut Ui, saved: &mut RadioSaved, text: &mut TunerText, mode: ModeId, snap: &Snapshot, tuned: Hz) {
    let s = &mut saved.second;
    ui.weak("A second receiver decodes from the same samples as the first mode; its sound stays off unless chosen.");
    let picked = s.mode_id();
    ui.horizontal(|ui| {
        let combo = egui::ComboBox::from_id_salt("second-mode").selected_text(picked.map_or("choose a mode", registry::name)).width(200.0).height(360.0).show_ui(ui, |ui| {
            for d in registry::all() {
                let id = d.info.id;
                if id == mode {
                    continue;
                }
                if ui.selectable_label(picked == Some(id), d.info.name).clicked() {
                    s.mode = id.0.to_owned();
                    // start at the tuned frequency when the mode's own is far from the band
                    let own = d.info.default_frequency;
                    let fits = snap.sample_rate > 0.0 && second_fit(snap.center, snap.sample_rate, own).is_ok();
                    s.mhz = if fits { own } else { tuned } / 1e6;
                    text.second_mhz = None;
                }
            }
        });
        let name = ui.label("Mode").id;
        combo.response.labelled_by(name);
    });
    ui.horizontal(|ui| {
        let buf = text.second_mhz.get_or_insert_with(|| format!("{:.4}", s.mhz));
        let field = ui.add(egui::TextEdit::singleline(buf).desired_width(200.0));
        if let Ok(v) = buf.trim().parse::<f64>()
            && v.is_finite()
            && v > 0.0
        {
            s.mhz = v;
        }
        if !field.has_focus() {
            text.second_mhz = None;
        }
        let name = ui.label("MHz").id;
        field.labelled_by(name);
    });
    ui.checkbox(&mut s.audio, "Play its sound").on_hover_text("In place of the sound of the first mode");
    if picked.is_some() {
        let (center, rate) = if snap.sample_rate > 0.0 { (snap.center, snap.sample_rate) } else { (tuned, registry::info(mode).map_or(0.0, |i| i.source_rate)) };
        match second_fit(center, rate, s.mhz * 1e6) {
            Ok(t) => ui.weak(t),
            Err(t) => ui.colored_label(AMBER, t),
        };
    }
    ui.horizontal(|ui| {
        if ui.add_enabled(picked.is_some(), egui::Button::new("Run")).clicked() {
            s.on = true;
        }
        if ui.add_enabled(s.on, egui::Button::new("Off")).clicked() {
            s.on = false;
        }
    });
    if let Some(note) = &snap.second.note {
        ui.colored_label(AMBER, note);
    }
    if snap.second.active {
        let st = &snap.second.status;
        ui.weak(if st.locked { "Running: locked" } else { "Running: searching" });
    }
}
