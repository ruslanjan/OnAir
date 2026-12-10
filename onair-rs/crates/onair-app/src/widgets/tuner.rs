// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The RATE box and the second mode of the Tuner section (port of the C++
//! `toolbar_source.cpp` rate box and `secondModeControl` of `toolbar.cpp`).
//! The section edits the settings and puts the engine commands in `out`.

use crate::settings::Settings;
use crate::widgets::mode_picker::mode_picker;
use egui::Ui;
use onair_core::{Hz, ModeId};
use onair_engine::{Command, SecondSpec, Snapshot};
use onair_modes::registry;
use serde::{Deserialize, Serialize};

/// The second mode as the user set it (kept in the settings).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SecondForm {
    /// It runs (Run was clicked and not Off).
    pub on: bool,
    pub mode: ModeId,
    /// The antenna frequency, Hz.
    pub freq: Hz,
    /// Play its sound in place of the sound of the first mode.
    pub audio: bool,
}

impl Default for SecondForm {
    fn default() -> Self {
        SecondForm {
            on: false,
            mode: ModeId("ais"),
            freq: 162.0e6,
            audio: false,
        }
    }
}

impl SecondForm {
    /// The engine's second mode (None: off).
    pub fn spec(&self) -> Option<SecondSpec> {
        self.on.then_some(SecondSpec {
            mode: self.mode,
            freq: self.freq,
            audio: self.audio,
        })
    }

    /// Repair a value from an old or a hand-edited settings file.
    pub fn sanitized(mut self) -> Self {
        match crate::settings::known_mode(self.mode) {
            Some(m) => self.mode = m,
            None => self = SecondForm::default(),
        }
        if !self.freq.is_finite() || self.freq <= 0.0 {
            self.freq = registry::info(self.mode).map_or(100e6, |i| i.default_frequency);
        }
        self
    }
}

/// State of the Tuner section between frames.
#[derive(Default)]
pub struct TunerUi {
    second_search: String,
}

/// Rates offered when the radio does not give its list.
const COMMON_RATES: [f64; 9] = [
    0.25e6, 1.024e6, 1.4e6, 1.8e6, 1.92e6, 2.048e6, 2.4e6, 2.56e6, 3.2e6,
];

/// "2.4 Msps", "250 ksps".
pub fn msps(r: f64) -> String {
    if !r.is_finite() || r <= 0.0 {
        return "--".to_owned();
    }
    let (v, unit) = if r >= 1e6 {
        (r / 1e6, "Msps")
    } else {
        (r / 1e3, "ksps")
    };
    let t = format!("{v:.3}");
    let t = t.trim_end_matches('0').trim_end_matches('.');
    format!("{t} {unit}")
}

/// The RATE row.
pub fn rate_row(ui: &mut Ui, s: &mut Settings, snap: &Snapshot, out: &mut Vec<Command>) {
    let auto = if snap.auto_rate > 0.0 {
        snap.auto_rate
    } else {
        registry::info(s.mode).map_or(2.4e6, |i| i.source_rate)
    };
    ui.horizontal(|ui| {
        let l = ui.weak("RATE");
        let shown = match s.sample_rate {
            Some(r) => msps(r),
            None => format!("Auto ({})", msps(auto)),
        };
        let rates: &[f64] = if snap.rates.is_empty() { &COMMON_RATES } else { &snap.rates };
        let mut pick = None;
        egui::ComboBox::from_id_salt("side-rate")
            .selected_text(shown)
            .width(140.0)
            .show_ui(ui, |ui| {
                if ui.selectable_label(s.sample_rate.is_none(), format!("Auto ({})", msps(auto))).clicked() {
                    pick = Some(None);
                }
                for &r in rates {
                    let sel = s.sample_rate.is_some_and(|c| (c - r).abs() <= 1.0);
                    if ui.selectable_label(sel, msps(r)).clicked() {
                        pick = Some(Some(r));
                    }
                }
                ui.separator();
                if ui.selectable_label(false, "Manual…").clicked() {
                    let start = s.sample_rate.map_or_else(String::new, |r| format!("{}", r / 1e6));
                    ui.data_mut(|d| d.insert_temp(manual_id(), start));
                }
            })
            .response
            .labelled_by(l.id)
            .on_hover_text("Sample rate of the radio for this mode. Auto is the mode's own rate.");
        if let Some(p) = pick
            && p != s.sample_rate
        {
            s.sample_rate = p;
            out.push(Command::SetSampleRate(p));
        }
        let mut more = String::new();
        if let Some(i) = registry::info(s.mode) {
            more.push_str(&format!("This mode asks for {}.\n", msps(i.source_rate)));
        }
        more.push_str(
            "A higher rate shows more spectrum but needs more USB bandwidth and processor time: when the status bar reports samples lost on the radio side, choose a lower rate.",
        );
        if snap.running && snap.asked_rate > 0.0 {
            more.push_str(&format!("\nThe radio runs at {}.", msps(snap.asked_rate)));
        }
        ui.weak("About the sample rate").on_hover_text(more);
    });
    // "Manual…": a typed rate in Msps
    if let Some(mut buf) = ui.data(|d| d.get_temp::<String>(manual_id())) {
        let mut done = false;
        ui.horizontal(|ui| {
            let l = ui.weak("Rate");
            let r = ui
                .add(
                    egui::TextEdit::singleline(&mut buf)
                        .desired_width(70.0)
                        .hint_text("2.4"),
                )
                .labelled_by(l.id);
            ui.weak("Msps");
            let enter = r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
            if (ui.small_button("Set").clicked() || enter)
                && let Some(rate) = manual_rate(&buf)
            {
                if s.sample_rate != Some(rate) {
                    s.sample_rate = Some(rate);
                    out.push(Command::SetSampleRate(Some(rate)));
                }
                done = true;
            }
            done |= ui.small_button("Cancel").clicked();
        });
        ui.data_mut(|d| {
            if done {
                d.remove::<String>(manual_id());
            } else {
                d.insert_temp(manual_id(), buf);
            }
        });
    }
    if let Some(n) = &snap.rate_note {
        ui.colored_label(ui.visuals().warn_fg_color, n);
    }
}

fn manual_id() -> egui::Id {
    egui::Id::unique("side-rate-manual")
}

/// A typed rate in Msps ("2.4"), from 1 ksps to 100 Msps.
pub fn manual_rate(text: &str) -> Option<f64> {
    let v = text.trim().replace(',', ".").parse::<f64>().ok()? * 1e6;
    (v.is_finite() && (1e3..=100e6).contains(&v)).then_some(v)
}

/// Part of the captured band that a second channel must be in (as the
/// engine checks it).
const SECOND_FIT: f64 = 0.45;

/// Says if a second channel at `freq` fits in the captured band (Ok) or
/// not (Err), before Run.
pub fn second_fit(center: Hz, rate: f64, freq: Hz) -> Result<String, String> {
    let d = (freq - center) / 1e6;
    if rate > 0.0 && (freq - center).abs() <= SECOND_FIT * rate {
        Ok(format!(
            "Fits: {d:.3} MHz from the centre of the {} capture",
            msps(rate)
        ))
    } else {
        Err(format!(
            "Does not fit: {d:.3} MHz from the centre; the {} capture reaches {:.3} MHz",
            msps(rate),
            SECOND_FIT * rate / 1e6
        ))
    }
}

/// The Second mode button and its pop-up.
pub fn second_mode(
    ui: &mut Ui,
    s: &mut Settings,
    snap: &Snapshot,
    t: &mut TunerUi,
    out: &mut Vec<Command>,
) {
    let first_center = s.center;
    let first_rate = registry::info(s.mode).map_or(0.0, |i| i.source_rate);
    let f = &mut s.second;
    let name = registry::info(f.mode).map_or(f.mode.0, |i| i.name);
    let label = if f.on {
        format!("Second: {name} {:.3} MHz", f.freq / 1e6)
    } else {
        "Second mode".to_owned()
    };
    let resp = ui
        .small_button(label)
        .on_hover_text("Decode a second mode from the same radio samples.\nIts frequency must lie inside the band the radio captures.");
    let before = f.clone();
    egui::Popup::from_toggle_button_response(&resp).close_behavior(egui::PopupCloseBehavior::CloseOnClickOutside).show(|ui| {
        ui.set_max_width(380.0);
        ui.weak("A second receiver decodes from the same samples as the first mode; its sound stays off unless chosen.");
        ui.horizontal(|ui| {
            if mode_picker(ui, "second-mode-picker", &mut f.mode, &mut t.second_search, false) {
                f.freq = registry::info(f.mode).map_or(f.freq, |i| i.default_frequency);
            }
            ui.label("Mode");
        });
        ui.horizontal(|ui| {
            let mut mhz = f.freq / 1e6;
            let d = ui.add(egui::DragValue::new(&mut mhz).speed(0.001).max_decimals(4).range(0.001..=100_000.0));
            if d.changed() {
                f.freq = mhz * 1e6;
            }
            d.labelled_by(ui.label("MHz").id);
        });
        ui.checkbox(&mut f.audio, "Play its sound");
        // the same check the engine makes, with what the radio runs at (or will)
        let (center, rate) = if snap.sample_rate > 0.0 { (snap.center, snap.sample_rate) } else { (first_center, first_rate) };
        match second_fit(center, rate, f.freq) {
            Ok(t) => ui.weak(t),
            Err(t) => ui.colored_label(ui.visuals().warn_fg_color, t),
        };
        ui.horizontal(|ui| {
            if ui.button("Run").clicked() {
                f.on = true;
            }
            if ui.add_enabled(f.on, egui::Button::new("Off")).clicked() {
                f.on = false;
            }
        });
        if let Some(n) = &snap.second.note {
            ui.colored_label(ui.visuals().warn_fg_color, n);
        }
        if snap.second.active {
            let st = &snap.second.status;
            let text = if st.text.is_empty() { String::new() } else { format!(", {}", st.text) };
            ui.weak(format!(
                "Running: {}level {:.1} dBFS, {} decodes{text}",
                if st.locked { "locked, " } else { "" },
                st.level_db,
                st.decodes
            ));
        }
    });
    // a running second mode follows its changes at once; a stopped one waits for Run
    if *f != before && (f.on || before.on) {
        out.push(Command::SetSecondMode(f.spec()));
    }
    if f.on
        && let Some(n) = &snap.second.note
    {
        ui.colored_label(ui.visuals().warn_fg_color, n);
    }
}
