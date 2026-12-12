// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The left panel, as in the C++ app: collapsible sections for the source,
//! recording, listening, gain, corrections, antenna power, radio settings,
//! presets, the tuner and the mode tree. Device settings go to the engine
//! through `RustyAirSdrApp::sync` (never from here), so no call here waits on a
//! radio.

use super::RustyAirSdrApp;
use super::tour_ui::mark_section;
use crate::tour::Anchor;
use crate::format::{format_rate, parse_freq_mhz};
use crate::panels::Slot;
use crate::widgets::mode_picker::{mode_tree, tune_toggle};
use crate::widgets::source::source_section;
use egui::{CollapsingHeader, RichText, Ui};
use rusty_air_sdr_modes::registry;

/// The reason a control is off when the open radio does not have it.
const NOT_THIS_RADIO: &str = "The radio that is open now does not have this setting.";

/// A sub-heading inside a section of the left panel ("Record", "Level"),
/// with a rule to the right edge, as in the C++ app.
fn sub_heading(ui: &mut Ui, text: &str) {
    ui.add_space(2.0);
    ui.horizontal(|ui| {
        ui.weak(text);
        ui.add(egui::Separator::default().horizontal());
    });
}

impl RustyAirSdrApp {
    /// Diagnostics for a bug report: version, source, mode, state, errors.
    pub(super) fn diagnostics(&self) -> String {
        let snap = &self.snap;
        let mut t = String::new();
        t.push_str(&format!("{} {}\n", rusty_air_sdr_core::FORK_NAME, crate::update_check::running_version()));
        t.push_str(&format!("{}\n", rusty_air_sdr_core::ATTRIBUTION));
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
        // the phone layout shows this panel as a page: it has nothing to hide
        if !self.mobile.on {
            ui.horizontal(|ui| {
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.small_button("<<").on_hover_text("Hide the left panel (View menu shows it again)").clicked() {
                        self.s.show_left = false;
                    }
                });
            });
        }
        egui::ScrollArea::vertical().id_salt("left-panel-scroll").auto_shrink([false, false]).show(ui, |ui| {
            // the sections of the C++ app: Source (Radio, Record, Listen),
            // Gain (Level, Corrections, Antenna power, Radio settings, Presets)
            let r = CollapsingHeader::new(RichText::new("Source").strong()).default_open(true).show(ui, |ui| {
                self.source_part(ui);
                sub_heading(ui, "Record");
                if !self.panel_slot(ui, Slot::Record) {
                    ui.weak("No recorder in this build");
                }
                sub_heading(ui, "Listen");
                self.listen_part(ui);
            });
            mark_section(ui, Anchor::Source, &r);
            CollapsingHeader::new(RichText::new("Gain").strong()).default_open(true).show(ui, |ui| {
                sub_heading(ui, "Level");
                self.gain_part(ui);
                sub_heading(ui, "Corrections");
                self.corrections_part(ui);
                sub_heading(ui, "Antenna power");
                self.antenna_part(ui);
                let r = CollapsingHeader::new("Radio settings").open(self.more.show_once("radio")).show(ui, |ui| self.radio_part(ui));
                self.more.scroll_once("radio", &r.header_response);
                self.panel_slot(ui, Slot::Presets);
            });
            let r = CollapsingHeader::new(RichText::new("Tuner").strong()).default_open(true).show(ui, |ui| self.tuner_part(ui));
            self.more.scroll_once("tuner", &r.header_response);
            mark_section(ui, Anchor::Tuning, &r);
            CollapsingHeader::new(RichText::new("Display").strong()).default_open(false).show(ui, |ui| self.display_items(ui));
            let r = CollapsingHeader::new(RichText::new("Mode").strong()).default_open(true).show(ui, |ui| {
                tune_toggle(ui, &mut self.s.mode_tunes);
                if mode_tree(ui, &mut self.s.mode, &mut self.mode_search) {
                    self.mode_picked_now(ui.ctx());
                }
            });
            mark_section(ui, Anchor::Modes, &r);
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
        for n in &self.snap.source_notes {
            ui.colored_label(ui.visuals().warn_fg_color, n);
        }
        ui.horizontal(|ui| {
            if ui.button("Copy diagnostics").on_hover_text("Copy the state of the radio and the engine, for a bug report").clicked() {
                ui.ctx().copy_text(self.diagnostics());
            }
            ui.hyperlink_to("Report a bug", rusty_air_sdr_core::ISSUES_URL)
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
            if !self.snap.gain_stages.is_empty() {
                self.gain_stage_rows(ui);
                return;
            }
            ui.weak("Gain");
            ui.add_enabled(!self.s.gain_auto, egui::Slider::new(&mut self.s.gain_db, 0.0..=50.0).suffix(" dB").step_by(0.5))
                .on_hover_text(match self.snap.gain {
                    Some(g) if !self.s.gain_auto && (g - self.s.gain_db).abs() > 0.25 => format!("Gain of the radio. The radio has {g:.1} dB now."),
                    _ => "Gain of the radio (sent at most 5 times per second while you drag)".to_owned(),
                })
                .on_disabled_hover_text("Set Auto gain to Off to set the gain");
            ui.end_row();
        });
    }

    /// One slider for each gain stage of the open radio (LNA, mixer, VGA
    /// ...) in the place of the one Gain slider. With automatic gain they
    /// show what the radio has. The first change by hand keeps the other
    /// stages where they are.
    fn gain_stage_rows(&mut self, ui: &mut Ui) {
        let stages = self.snap.gain_stages.clone();
        let mut changed = None;
        for st in &stages {
            let mut v = match self.s.stage_gains.get(&st.key) {
                Some(&v) if !self.s.gain_auto => st.snap(v),
                _ => st.value,
            };
            ui.weak(&st.label);
            let unit = if st.unit.is_empty() { String::new() } else { format!(" {}", st.unit) };
            let slider = egui::Slider::new(&mut v, st.min..=st.max).step_by(f64::from(st.step)).suffix(unit);
            let hover = if st.unit.is_empty() {
                format!("{} of the radio, in the steps of its chip ({} is the most gain)", st.label, st.max)
            } else {
                format!("{} of the radio, in steps of {} {}", st.label, st.step, st.unit)
            };
            let r = ui.add_enabled(!self.s.gain_auto, slider).on_hover_text(hover).on_disabled_hover_text("Set Auto gain to Off to set this stage");
            if r.changed() {
                changed = Some((st.key.clone(), v));
            }
            ui.end_row();
        }
        if let Some((key, v)) = changed {
            for st in &stages {
                self.s.stage_gains.entry(st.key.clone()).or_insert(st.value);
            }
            self.s.stage_gains.insert(key, v);
        }
    }

    fn corrections_part(&mut self, ui: &mut Ui) {
        egui::Grid::new("side-corrections").num_columns(2).show(ui, |ui| {
            ui.weak("DC spike");
            ui.horizontal(|ui| {
                crate::prefs::dc_choice(ui, "side-dc", &mut self.s.dc_removal, &mut self.s.prefs);
                if self.snap.dc_shift != 0.0 {
                    ui.weak(format!("radio {:+.0} kHz", -self.snap.dc_shift / 1e3)).on_hover_text("The radio is tuned beside the channel, so the DC spike is outside the channel");
                }
            });
            ui.end_row();
            ui.weak("IQ");
            let skipped = self.s.iq_correction && rusty_air_sdr_engine::iq_not_circular(self.s.mode);
            ui.checkbox(&mut self.s.iq_correction, "IQ correction").on_hover_text(if skipped {
                "Not used in this mode: its signal is not symmetrical around the centre, and the correction would damage it."
            } else {
                "Removes the mirror image that the IQ imbalance of a radio makes. The imbalance is measured from the signal."
            });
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
        let ok = self.snap.controls.is_some_and(|c| c.amp);
        ui.add_enabled(ok, egui::Checkbox::new(&mut self.s.rf_amp, "RF amplifier (amp / preamp)"))
            .on_hover_text(
                "The amplifier at the radio's input (HackRF amp, Airspy HF+ preamp). Only this switch turns it on or off: the automatic gain and the gain slider never touch it. It is off at every start. A strong signal can damage it.",
            )
            .on_disabled_hover_text("Open a radio that has a switchable RF amplifier to use this.");
    }

    fn radio_part(&mut self, ui: &mut Ui) {
        self.radio_settings_part(ui);
        ui.separator();
        ui.horizontal(|ui| {
            ui.weak("FFT size");
            egui::ComboBox::from_id_salt("side-fft").selected_text(self.s.fft_size.to_string()).show_ui(ui, |ui| {
                for n in crate::settings::FFT_SIZES {
                    ui.selectable_value(&mut self.s.fft_size, n, n.to_string());
                }
            });
        });
        if ui.button("Rig control…").on_hover_text("A CAT radio next to the receiver").clicked() {
            self.open_panel("sdr_rig");
        }
    }

    fn tuner_part(&mut self, ui: &mut Ui) {
        self.tuner_rate(ui);
        ui.horizontal(|ui| {
            ui.weak("Centre");
            if !self.can_retune() {
                // an IQ file or the test signal: the centre is that of the source
                let c = self.band().center;
                let mut text = if c > 0.0 { format!("{:.6}", c / 1e6) } else { String::new() };
                ui.add_enabled(false, egui::TextEdit::singleline(&mut text).id_salt("center-mhz").desired_width(110.0))
                    .on_disabled_hover_text("The centre frequency of this source cannot change. Tune in its band with the readout or a click on the spectrum.");
                self.center_text = None;
                ui.label("MHz");
                return;
            }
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
        self.tuner_second(ui);
        self.panel_slot(ui, Slot::KnownFrequencies);
    }
}
