// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! "Calibrate..." of the Radio settings: measure the clock error of the
//! running radio against an FM station or a carrier of known frequency
//! (`onair_tools::selfcal::CalibrateTap`) and set the frequency correction.

use super::OnAirApp;
use egui::{Color32, RichText};
use onair_engine::TapId;
use onair_tools::selfcal::{CalibrateHandle, CalibrateTap, LiveKind, Stage};

/// The state of the Calibrate window.
#[derive(Default)]
pub(super) struct CalUi {
    pub open: bool,
    carrier: bool,
    quick: bool,
    /// The reference frequency in MHz, as typed.
    reference: String,
    run: Option<(CalibrateHandle, Option<TapId>)>,
    /// The result of "Apply".
    applied: Option<f64>,
}

/// The text of a result: "+1.25 ppm (to within 0.05 ppm)".
pub(super) fn result_text(ppm: f64, sigma: f64) -> String {
    format!("{ppm:+.2} ppm (to within {sigma:.2} ppm)")
}

impl OnAirApp {
    pub(super) fn open_calibrate(&mut self) {
        self.cal.open = true;
        if self.cal.reference.trim().is_empty() {
            self.cal.reference = format!("{:.4}", (self.band().center + self.s.offset) / 1e6);
        }
    }

    fn stop_calibrate(&mut self) {
        if let Some((_, Some(id))) = self.cal.run.take() {
            self.engine.remove_tap(id);
        }
    }

    pub(super) fn calibrate_window(&mut self, ctx: &egui::Context) {
        if !self.cal.open {
            if self.cal.run.is_some() {
                self.stop_calibrate();
            }
            return;
        }
        let mut open = true;
        let mut start = false;
        let mut stop = false;
        let mut apply = None;
        let running = self.snap.running;
        let status = self.cal.run.as_ref().map(|r| r.0.status());
        let busy = status.as_ref().is_some_and(|s| matches!(s.stage, Stage::Searching | Stage::Integrating));
        egui::Window::new("Calibrate frequency").open(&mut open).resizable(false).default_width(380.0).show(ctx, |ui| {
            ui.label("Tune so that the reference is inside the band on the screen. The measurement gives the error of the radio's clock in ppm.");
            ui.add_enabled_ui(!busy, |ui| {
                ui.horizontal(|ui| {
                    ui.radio_value(&mut self.cal.carrier, false, "FM station").on_hover_text("A broadcast FM station: its 19 kHz stereo pilot is the reference");
                    ui.radio_value(&mut self.cal.carrier, true, "Carrier")
                        .on_hover_text("A steady carrier of known frequency: a time signal, an ATSC pilot, an AM carrier, a beacon");
                });
                ui.horizontal(|ui| {
                    let name = ui.label("Reference").id;
                    ui.add(egui::TextEdit::singleline(&mut self.cal.reference).desired_width(110.0)).labelled_by(name);
                    ui.label("MHz");
                });
                ui.checkbox(&mut self.cal.quick, "Quick check").on_hover_text("About one minute, to 0.3 ppm. Off: up to three minutes, to 0.05 ppm.");
            });
            let reference = self.cal.reference.trim().parse::<f64>().ok().filter(|v| v.is_finite() && *v > 0.0);
            ui.horizontal(|ui| {
                if busy {
                    stop = ui.button("Stop").clicked();
                } else {
                    start = ui
                        .add_enabled(running && reference.is_some(), egui::Button::new("Start"))
                        .on_disabled_hover_text(if running { "Type the reference frequency in MHz" } else { "Start the receiver first" })
                        .clicked();
                }
            });
            if let Some(s) = &status {
                ui.add(egui::ProgressBar::new(s.progress.clamp(0.0, 1.0) as f32).show_percentage());
                ui.label(&s.text);
                if s.estimate.valid {
                    ui.weak(format!("{} after {:.0} s, on top of {:+.1} ppm", result_text(s.estimate.ppm, s.estimate.sigma_ppm), s.seconds, s.base_ppm));
                }
                if s.stage == Stage::Failed {
                    ui.colored_label(Color32::from_rgb(240, 120, 90), "No steady reference was found. Check the frequency and the antenna.");
                }
                if let Some(ppm) = s.new_ppm()
                    && ui.button(format!("Apply {ppm:+.2} ppm")).on_hover_text("Set the frequency correction of the Radio settings").clicked()
                {
                    apply = Some(ppm);
                }
            }
            if let Some(p) = self.cal.applied {
                ui.label(RichText::new(format!("The frequency correction is now {p:+.2} ppm.")).strong());
            }
        });
        self.cal.open = open;
        if stop || start || apply.is_some() {
            self.stop_calibrate();
        }
        if let Some(p) = apply {
            self.s.ppm = ((p * 100.0).round() / 100.0).clamp(-1000.0, 1000.0);
            self.cal.applied = Some(self.s.ppm);
        }
        if start && let Ok(mhz) = self.cal.reference.trim().parse::<f64>() {
            let kind = if self.cal.carrier { LiveKind::Carrier } else { LiveKind::FmStation };
            let (tap, handle) = CalibrateTap::new(kind, mhz * 1e6, self.cal.quick, self.s.ppm);
            let id = self.engine.add_tap(Box::new(tap));
            self.cal.applied = None;
            self.cal.run = Some((handle, id));
        }
    }
}
