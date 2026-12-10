// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The controls of the Sweep tab: the Scan menu, Start fast scan / Stop,
//! Whole span, the help, the bands, the presets, the Advanced section and
//! the status lines.

use super::FastPanel;
use crate::panels::PanelCtx;
use egui::{Color32, RichText, Ui};
use onair_scan::fastscan::{
    FastScanCmd, ScanPhase, builtin_profiles, ceiling_mhz_per_s, radio_profiles,
};

/// The amber of the messages.
pub(super) const AMBER: Color32 = Color32::from_rgb(230, 170, 60);

const HELP: &[&str] = &[
    "The sweep retunes the radio step by step over the range and shows the traces of the whole range.",
    "Whole span: one button sweeps everything this radio can tune, with an automatic step and dwell.",
    "A channel is listed as confirmed once it was seen in two sweeps. Images of strong signals, steady spurs and the radio's DC spike are flagged.",
    "Click a channel to tune and listen; Save puts it in the memories, Lock ignores it from now on, Prio visits it more often.",
    "A file or the test signal cannot retune: the sweep then looks only at the part of the range that is in the capture.",
    "Everything else (step, dwell, threshold) is under Advanced.",
];

impl FastPanel {
    pub(super) fn controls_ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let run = self.running();
        ui.horizontal(|ui| {
            ui.menu_button("Scan…", |ui| {
                if ui.button("Hunt the channels found").on_hover_text("The channels of the list become the hunt list, and the hunt starts").clicked() {
                    self.send_to_hunt(true);
                    ui.close();
                }
                if ui.button("Copy the channels to the hunt list").clicked() {
                    self.send_to_hunt(false);
                    ui.close();
                }
                if ui.button("Clear the channel list").clicked() {
                    self.command(FastScanCmd::ClearChannels);
                    ui.close();
                }
            });
            let label = if run { "Stop" } else { "Start fast scan" };
            if ui.button(label).clicked() {
                if run {
                    self.stop();
                } else {
                    let s = self.start_of(cx, false);
                    self.start(cx, s);
                }
            }
            let whole = ui.add_enabled(!run, egui::Button::new("Whole span")).on_hover_text(
                "Sweeps everything this radio can tune (RTL-SDR 25-1766 MHz, HackRF 1-6000 MHz ...) with an automatic step and dwell. Confirmed channels appear in the list below.",
            );
            if whole.clicked() {
                let s = self.start_of(cx, true);
                self.saved.profile = s.profile.clone();
                self.start(cx, s);
            }
            ui.menu_button("?", |ui| {
                ui.set_max_width(460.0);
                for l in HELP {
                    ui.label(format!("- {l}"));
                }
            });
            ui.add_enabled(!run, egui::TextEdit::singleline(&mut self.saved.profile.bands).desired_width(220.0))
                .on_hover_text("Ranges in MHz, comma separated: 118-137, 156-162.025. A lone number is one channel.");
            ui.label("bands MHz");
            self.preset_combo(ui, run);
        });
        egui::CollapsingHeader::new("Advanced")
            .id_salt("fs-advanced")
            .show(ui, |ui| self.advanced_ui(ui, run));
        if !self.msg.is_empty() {
            ui.colored_label(AMBER, &self.msg);
        }
        if !self.snap.note.is_empty() {
            ui.colored_label(AMBER, &self.snap.note);
        }
        self.status_ui(ui);
    }

    fn preset_combo(&mut self, ui: &mut Ui, run: bool) {
        let mut pick = None;
        ui.add_enabled_ui(!run, |ui| {
            egui::ComboBox::from_id_salt("fs-preset")
                .selected_text("Profile preset...")
                .width(240.0)
                .show_ui(ui, |ui| {
                    for p in builtin_profiles() {
                        if ui.selectable_label(false, &p.name).clicked() {
                            pick = Some(p);
                        }
                    }
                    if !self.saved.presets.is_empty() {
                        ui.separator();
                    }
                    for p in &self.saved.presets {
                        if ui
                            .selectable_label(false, format!("{} (yours)", p.name))
                            .clicked()
                        {
                            pick = Some(p.clone());
                        }
                    }
                });
        });
        if let Some(p) = pick {
            self.preset_name = p.name.clone();
            self.saved.profile = p;
        }
    }

    fn advanced_ui(&mut self, ui: &mut Ui, run: bool) {
        let p = &mut self.saved.profile;
        ui.add_enabled_ui(!run, |ui| {
            ui.horizontal(|ui| {
                ui.add(egui::TextEdit::singleline(&mut p.exclusions).desired_width(220.0))
                    .on_hover_text("Known interferers and FM broadcast: steps wholly inside are skipped, bins inside never report.");
                ui.label("exclude MHz");
                ui.add(egui::TextEdit::singleline(&mut p.priority_bands).desired_width(140.0)).on_hover_text("Ranges visited more often.");
                ui.label("priority MHz");
            });
            ui.horizontal(|ui| {
                ui.checkbox(&mut self.saved.auto_params, "automatic step and dwell")
                    .on_hover_text("Wide spans (over 150 MHz) get wider bins and a short dwell that suit the radio; narrow bands keep the values below.");
                ui.checkbox(&mut self.saved.normal_speed, "full dwell").on_hover_text("Use the dwell below (more averages: weak signals show). Off: the radio's shortest dwell.");
            });
            ui.horizontal(|ui| {
                ui.add(egui::DragValue::new(&mut p.step_khz).range(0.5..=1000.0).speed(0.1).max_decimals(2));
                ui.label("step kHz");
                ui.add(egui::DragValue::new(&mut p.dwell_ms).range(0.5..=1000.0).speed(0.1).max_decimals(1));
                ui.label("dwell ms");
                ui.add(egui::DragValue::new(&mut p.channel_khz).range(0.0..=1000.0).speed(0.1).max_decimals(2))
                    .on_hover_text("0: hits are free frequencies. A channel width snaps hits to that raster (25, 12.5, 8.33 ...).");
                ui.label("channel kHz");
                ui.add(egui::DragValue::new(&mut self.saved.settle_ms).range(0.0..=500.0).speed(0.1).max_decimals(1))
                    .on_hover_text("Time after a retune before the samples count. 0: the radio's own value.");
                ui.label("settle ms");
            });
            ui.horizontal(|ui| {
                ui.add(egui::Slider::new(&mut p.threshold_db, 3.0..=30.0).text("floor + dB")).on_hover_text("A hit starts this far above the noise floor of its own bin.");
                ui.add(egui::DragValue::new(&mut p.min_dur_s).range(0.0..=60.0).speed(0.01).max_decimals(2));
                ui.label("min s");
                ui.add(egui::DragValue::new(&mut p.hang_s).range(0.0..=600.0).speed(0.1).max_decimals(1));
                ui.label("hang s");
            });
        });
        ui.horizontal(|ui| {
            ui.checkbox(&mut self.saved.reliable_only, "confirmed channels only")
                .on_hover_text("Hides signals seen in one sweep only, steady spurs and images of strong signals. Untick to see every raw hit, flagged.");
            ui.add_enabled(false, egui::Checkbox::new(&mut false, "name new signals")).on_disabled_hover_text("Not ported yet.");
            ui.add_enabled(false, egui::Checkbox::new(&mut false, "record hits")).on_disabled_hover_text("Not ported yet.");
            ui.add_enabled(false, egui::Checkbox::new(&mut false, "HackRF firmware sweep")).on_disabled_hover_text("Not ported yet.");
        });
        ui.horizontal(|ui| {
            ui.add(
                egui::TextEdit::singleline(&mut self.preset_name)
                    .desired_width(160.0)
                    .hint_text("preset name"),
            );
            if ui
                .add_enabled(
                    !self.preset_name.trim().is_empty(),
                    egui::Button::new("Save preset"),
                )
                .clicked()
            {
                let mut q = self.saved.profile.clone();
                q.name = self.preset_name.trim().to_owned();
                match self.saved.presets.iter_mut().find(|x| x.name == q.name) {
                    Some(x) => *x = q,
                    None => self.saved.presets.push(q),
                }
            }
            let mine = self
                .saved
                .presets
                .iter()
                .position(|x| x.name == self.preset_name.trim());
            if ui
                .add_enabled(mine.is_some(), egui::Button::new("Delete preset"))
                .clicked()
                && let Some(i) = mine
            {
                self.saved.presets.remove(i);
            }
        });
        ui.horizontal(|ui| {
            ui.checkbox(&mut self.saved.show_cur, "current");
            ui.checkbox(&mut self.saved.show_avg, "average");
            ui.checkbox(&mut self.saved.show_max, "max-hold");
            ui.checkbox(&mut self.saved.show_min, "min-hold");
            ui.checkbox(&mut self.saved.show_floor, "floor");
            if ui.small_button("Reset traces").clicked() {
                self.command(FastScanCmd::ResetTraces);
            }
        });
    }

    fn status_ui(&mut self, ui: &mut Ui) {
        let s = &self.snap;
        if !s.running {
            if let Some(c) = s.restored_center {
                ui.label(
                    RichText::new(format!(
                        "Stopped after pass {}; the radio is back on {:.6} MHz.",
                        s.pass,
                        c / 1e6
                    ))
                    .weak(),
                );
            }
            return;
        }
        let phase = match s.phase {
            ScanPhase::Idle => "idle",
            ScanPhase::WaitingForSource => "waiting for the source",
            ScanPhase::Tuning => "tuning",
            ScanPhase::Settling => "settling",
            ScanPhase::Measuring => "measuring",
        };
        let dwell = s.profile.as_ref().map_or(0.0, |p| p.dwell_ms);
        let ceiling = radio_profiles()
            .into_iter()
            .find(|r| r.name == s.radio)
            .map(|r| ceiling_mhz_per_s(&r, dwell / 1e3));
        let mut line = format!("{}: {:.1} MHz/s measured", s.radio, s.stats.mhz_per_s);
        if let Some(c) = ceiling {
            line.push_str(&format!(" (ceiling {c:.0})"));
        }
        if let Some(p) = &s.plan {
            line.push_str(&format!(
                ", {} steps per pass, pass {:.2} s, settle {:.1} ms",
                p.hops,
                s.stats.pass_s,
                p.settle_s * 1e3
            ));
        }
        line.push_str(&format!(", {} active hits", s.stats.active_hits));
        ui.label(RichText::new(line).weak());
        let mut line2 = format!(
            "pass {}, step {}/{} at {:.3} MHz, {phase}; {} confirmed of {} channels",
            s.pass,
            s.hop + 1,
            s.hops,
            s.center_hz / 1e6,
            s.stats.confirmed,
            s.channels.len()
        );
        if let Some(p) = &s.profile {
            line2.push_str(&format!(
                "; step {:.1} kHz, dwell {:.1} ms{}",
                p.step_khz,
                p.dwell_ms,
                if self.saved.auto_params {
                    " (automatic)"
                } else {
                    ""
                }
            ));
        }
        if s.fixed_source {
            line2.push_str("; the source does not retune");
        }
        ui.label(RichText::new(line2).weak());
    }
}
