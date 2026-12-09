// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The left panel, as in the C++ app: collapsible sections for the source,
//! recording, listening, gain, corrections, antenna power, radio settings,
//! presets, the tuner and the mode tree. Device settings go to the engine
//! through `OnAirApp::sync` (never from here), so no call here waits on a
//! radio.

use super::OnAirApp;
use crate::format::{format_rate, parse_freq_mhz};
use crate::panels::Slot;
use crate::widgets::mode_picker::mode_tree;
use crate::widgets::source::source_section;
use egui::{CollapsingHeader, RichText, Ui};
use onair_modes::registry;

/// The reason a control is off when the open radio does not have it.
const NOT_THIS_RADIO: &str = "The radio that is open now does not have this setting.";

impl OnAirApp {
    /// Diagnostics for a bug report: version, source, mode, state, errors.
    pub(super) fn diagnostics(&self) -> String {
        let snap = &self.snap;
        let mut t = String::new();
        t.push_str(&format!("{} {}\n", onair_core::FORK_NAME, env!("CARGO_PKG_VERSION")));
        t.push_str(&format!("{}\n", onair_core::ATTRIBUTION));
        t.push_str(&format!("os: {} {}\n", std::env::consts::OS, std::env::consts::ARCH));
        t.push_str(&format!("source: {}\n", if snap.source.is_empty() { "(none)" } else { &snap.source }));
        t.push_str(&format!("source form: {:?}\n", self.s.source.kind));
        t.push_str(&format!("rate: {}\n", format_rate(snap.sample_rate)));
        t.push_str(&format!("centre: {} Hz, offset: {} Hz\n", snap.center, snap.offset));
        t.push_str(&format!("mode: {}\n", self.s.mode));
        t.push_str(&format!("running: {}, finished: {}, dropped: {}\n", snap.running, snap.finished, snap.dropped));
        t.push_str(&format!("controls: {:?}\n", snap.controls));
        t.push_str(&format!("gain: {:?}, ppm: {}, dc removal: {}\n", self.s.gain(), self.s.ppm, self.s.dc_removal));
        t.push_str(&format!("taps: {}\n", snap.taps.join(", ")));
        if let Some(e) = self.engine.error() {
            t.push_str(&format!("engine error: {e}\n"));
        }
        if let Some(e) = &snap.error {
            t.push_str(&format!("error: {e}\n"));
        }
        t
    }

    pub(super) fn left_panel(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui.small_button("<<").on_hover_text("Hide the left panel (View menu shows it again)").clicked() {
                    self.s.show_left = false;
                }
            });
        });
        egui::ScrollArea::vertical().id_salt("left-panel-scroll").auto_shrink([false, false]).show(ui, |ui| {
            CollapsingHeader::new(RichText::new("Source").strong()).default_open(true).show(ui, |ui| self.source_part(ui));
            CollapsingHeader::new(RichText::new("Record").strong()).default_open(true).show(ui, |ui| {
                if !self.panel_slot(ui, Slot::Record) {
                    ui.weak("No recorder in this build");
                }
            });
            CollapsingHeader::new(RichText::new("Listen").strong()).default_open(true).show(ui, |ui| self.listen_part(ui));
            CollapsingHeader::new(RichText::new("Gain").strong()).default_open(true).show(ui, |ui| self.gain_part(ui));
            CollapsingHeader::new(RichText::new("Corrections").strong()).default_open(true).show(ui, |ui| self.corrections_part(ui));
            CollapsingHeader::new(RichText::new("Antenna power").strong()).default_open(true).show(ui, |ui| self.antenna_part(ui));
            CollapsingHeader::new(RichText::new("Radio settings").strong()).default_open(false).show(ui, |ui| self.radio_part(ui));
            CollapsingHeader::new(RichText::new("Presets").strong()).default_open(true).show(ui, |ui| {
                if !self.panel_slot(ui, Slot::Presets) {
                    ui.weak("No presets in this build");
                }
            });
            CollapsingHeader::new(RichText::new("Tuner").strong()).default_open(true).show(ui, |ui| self.tuner_part(ui));
            CollapsingHeader::new(RichText::new("Mode").strong()).default_open(true).show(ui, |ui| {
                if mode_tree(ui, &mut self.s.mode, &mut self.mode_search) {
                    self.mode_changed();
                }
            });
        });
    }

    fn source_part(&mut self, ui: &mut Ui) {
        let pending = self.engine.is_ok() && self.s.source.to_kind().ok() != self.sent.source;
        let err = self.source_error.clone();
        let out = source_section(ui, &mut self.s, &mut self.source_ui, pending, err.as_deref());
        if out.browse_file {
            self.open_file();
        }
        if out.apply_source {
            self.apply_source();
        }
        if !self.snap.source.is_empty() {
            ui.add(egui::Label::new(RichText::new(&self.snap.source).weak().small()).truncate());
        }
        ui.horizontal(|ui| {
            if ui.button("Copy diagnostics").on_hover_text("Copy the state of the radio and the engine, for a bug report").clicked() {
                ui.ctx().copy_text(self.diagnostics());
            }
            ui.hyperlink_to("Report a bug", onair_core::ISSUES_URL)
                .on_hover_text("Open the issue page of this fork. Paste the diagnostics into the report.");
            if ui.button("Radios…").on_hover_text("The radio drivers and the radios found").clicked() {
                self.open_panel("sdr_radios");
            }
        });
    }

    fn listen_part(&mut self, ui: &mut Ui) {
        let has_audio = registry::info(self.s.mode).is_some_and(|i| i.audio);
        ui.horizontal(|ui| {
            let mut hear = !self.s.muted;
            if ui
                .add_enabled(has_audio, egui::Checkbox::new(&mut hear, "Hear this channel"))
                .on_disabled_hover_text("This mode makes no sound")
                .changed()
            {
                self.s.muted = !hear;
            }
            if ui.button("Outputs…").on_hover_text("Audio output device and clean-up").clicked() {
                self.open_panel("audio_output");
            }
            if ui.button("Voice…").on_hover_text("Voice monitor, clips and transcripts").clicked() {
                self.open_panel("audio_voice");
            }
        });
    }

    fn gain_part(&mut self, ui: &mut Ui) {
        egui::Grid::new("side-gain").num_columns(2).show(ui, |ui| {
            ui.weak("Auto gain");
            egui::ComboBox::from_id_salt("side-auto-gain")
                .selected_text(if self.s.gain_auto { "Radio AGC" } else { "Off" })
                .width(140.0)
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut self.s.gain_auto, false, "Off");
                    ui.selectable_value(&mut self.s.gain_auto, true, "Radio AGC");
                })
                .response
                .on_hover_text("Off: the gain below. Radio AGC: the radio sets its own gain.");
            ui.end_row();
            ui.weak("Gain");
            ui.add_enabled(!self.s.gain_auto, egui::Slider::new(&mut self.s.gain_db, 0.0..=50.0).suffix(" dB").step_by(0.5))
                .on_hover_text("Gain of the radio (sent at most 5 times per second while you drag)")
                .on_disabled_hover_text("Set Auto gain to Off to set the gain");
            ui.end_row();
            ui.weak("Stages");
            ui.add_enabled(false, egui::Label::new("LNA / mixer / VGA"))
                .on_disabled_hover_text("The radios do not report their gain stages to the engine yet. Use the single gain.");
            ui.end_row();
        });
    }

    fn corrections_part(&mut self, ui: &mut Ui) {
        let controls = self.snap.controls;
        egui::Grid::new("side-corrections").num_columns(2).show(ui, |ui| {
            ui.weak("DC spike");
            egui::ComboBox::from_id_salt("side-dc")
                .selected_text(if self.s.dc_removal { "Remove" } else { "Keep" })
                .width(140.0)
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut self.s.dc_removal, true, "Remove");
                    ui.selectable_value(&mut self.s.dc_removal, false, "Keep");
                })
                .response
                .on_hover_text("Remove the spike at the centre of the band that most radios make");
            ui.end_row();
            ui.weak("IQ");
            let mut iq = false;
            ui.add_enabled(false, egui::Checkbox::new(&mut iq, "IQ correction"))
                .on_disabled_hover_text("IQ imbalance correction is not in the Rust engine yet.");
            ui.end_row();
            ui.weak("PPM");
            let ok = controls.is_none_or(|c| c.ppm);
            ui.add_enabled(ok, egui::DragValue::new(&mut self.s.ppm).range(-1000.0..=1000.0).speed(0.1).max_decimals(1))
                .on_hover_text("Frequency correction of the radio's clock, in parts per million")
                .on_disabled_hover_text(NOT_THIS_RADIO);
            ui.end_row();
        });
    }

    fn antenna_part(&mut self, ui: &mut Ui) {
        let ok = self.snap.controls.is_none_or(|c| c.bias_tee);
        ui.add_enabled(ok, egui::Checkbox::new(&mut self.s.bias_tee, "Bias-tee (antenna power)"))
            .on_hover_text(
                "Send DC power up the antenna cable (for an active antenna or an LNA). Do not use it with a plain antenna on a DC short.",
            )
            .on_disabled_hover_text(NOT_THIS_RADIO);
    }

    fn radio_part(&mut self, ui: &mut Ui) {
        egui::Grid::new("side-radio").num_columns(2).show(ui, |ui| {
            ui.weak("Direct sampling");
            ui.add_enabled_ui(false, |ui| {
                egui::ComboBox::from_id_salt("side-direct").selected_text("Off").show_ui(ui, |_| {});
            })
            .response
            .on_disabled_hover_text("Direct sampling (HF on an RTL-SDR) is not in the Rust sources yet.");
            ui.end_row();
            ui.weak("FFT size");
            egui::ComboBox::from_id_salt("side-fft").selected_text(self.s.fft_size.to_string()).show_ui(ui, |ui| {
                for n in crate::settings::FFT_SIZES {
                    ui.selectable_value(&mut self.s.fft_size, n, n.to_string());
                }
            });
            ui.end_row();
        });
        if ui.button("Rig control…").on_hover_text("A CAT radio next to the receiver").clicked() {
            self.open_panel("sdr_rig");
        }
    }

    fn tuner_part(&mut self, ui: &mut Ui) {
        let rate = self.band().rate;
        ui.horizontal(|ui| {
            ui.weak("RATE");
            ui.add_enabled_ui(false, |ui| {
                egui::ComboBox::from_id_salt("side-rate").selected_text(format_rate(rate)).width(110.0).show_ui(ui, |_| {});
            })
            .response
            .on_disabled_hover_text("The sample rate follows the mode: each mode asks the radio for the rate it needs.");
        });
        ui.horizontal(|ui| {
            ui.weak("Centre");
            let buf = self.center_text.get_or_insert_with(|| format!("{:.6}", self.s.center / 1e6));
            let resp = ui.add(egui::TextEdit::singleline(buf).id_salt("center-mhz").desired_width(110.0));
            if resp.lost_focus() {
                if let Some(f) = parse_freq_mhz(buf) {
                    self.s.center = f;
                }
                self.center_text = None;
            } else if !resp.has_focus() {
                self.center_text = Some(format!("{:.6}", self.s.center / 1e6));
            }
            ui.label("MHz");
        });
        self.panel_slot(ui, Slot::KnownFrequencies);
    }
}
