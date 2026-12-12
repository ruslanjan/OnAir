// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The interference hunter and the bearing fix.

use super::*;

pub(super) struct RfiPanel {
    on: bool,
    walk_mode: bool,
    monitor: Monitor,
    walk: Walk,
    last_seq: u64,
    last_t: f64,
    interval: f64,
    alerts: Vec<String>,
    msg: String,
}

impl Default for RfiPanel {
    fn default() -> Self {
        RfiPanel {
            on: false,
            walk_mode: false,
            monitor: Monitor::new(MonitorConfig::default()),
            walk: Walk::new(WalkConfig::default()),
            last_seq: 0,
            last_t: 0.0,
            interval: 1.0,
            alerts: Vec::new(),
            msg: String::new(),
        }
    }
}

pub(super) fn now_sec() -> f64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

impl Panel for RfiPanel {
    fn id(&self) -> &'static str {
        "tools_rfi"
    }
    fn title(&self) -> &str {
        "Interference hunter"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Tools
    }
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        let s = cx.snapshot;
        if !self.on || !s.running || s.spectrum.len() < 16 || s.spectrum_seq == self.last_seq {
            return;
        }
        let t = now_sec();
        if t - self.last_t < self.interval {
            return;
        }
        self.last_seq = s.spectrum_seq;
        self.last_t = t;
        let n = s.spectrum.len();
        let mut sorted = s.spectrum.clone();
        sorted.sort_by(f32::total_cmp);
        let floor = sorted[n / 2];
        let sw = Sweep {
            start_hz: s.center - s.sample_rate / 2.0,
            bin_hz: s.sample_rate / n as f64,
            time_sec: t,
            db: s.spectrum.clone(),
            floor_db: Vec::new(),
            floor_overall_db: floor,
        };
        if self.walk_mode {
            self.walk.add(&sw, cx.station.position);
        } else {
            for a in self.monitor.add(&sw) {
                self.alerts.push(format!(
                    "{} {}: {:.4} MHz, {:.1} dB, {} ({:.0} %)",
                    rfi::iso_time(a.time),
                    a.kind_of_alert.name(),
                    a.freq_hz / 1e6,
                    a.level_db,
                    a.kind.name(),
                    a.confidence * 100.0
                ));
                if self.alerts.len() > 500 {
                    self.alerts.remove(0);
                }
            }
        }
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        ui.label("Watches the spectrum for new interference and names the likely source. Walk mode: a loud / quiet meter to find the source on foot.");
        ui.horizontal(|ui| {
            ui.checkbox(&mut self.on, "Running");
            ui.radio_value(&mut self.walk_mode, false, "Monitor");
            ui.radio_value(&mut self.walk_mode, true, "Walk");
            ui.label("Every (s):");
            ui.add(
                egui::DragValue::new(&mut self.interval)
                    .range(0.1..=60.0)
                    .speed(0.1),
            );
        });
        if !self.walk_mode {
            if self.monitor.learning() {
                ui.label(format!(
                    "Learning the baseline: {} of {} spectra.",
                    self.monitor.learned(),
                    self.monitor.config().learn_sweeps
                ));
            }
            ui.horizontal(|ui| {
                if ui.button("Learn again").clicked() {
                    self.monitor.relearn();
                    crate::notice::show(ui.ctx(), "Learning the normal band again");
                }
                if ui.button("Accept what is there now").clicked() {
                    self.monitor.accept();
                    crate::notice::show(ui.ctx(), "What is on the band now is the new normal");
                }
                if ui.button("Save log CSV...").clicked() {
                    self.msg = save_text("rfi_log", "csv", &self.monitor.log_csv());
                }
                if ui.button("Save floor CSV...").clicked() {
                    self.msg = save_text("rfi_floor", "csv", &self.monitor.floor_csv());
                }
            });
            ui.label(RichText::new("Active:").strong());
            for f in self.monitor.active() {
                ui.label(format!(
                    "{} ({:.0} %): {:.4} - {:.4} MHz{}",
                    f.kind.name(),
                    f.confidence * 100.0,
                    f.start_hz / 1e6,
                    f.stop_hz / 1e6,
                    if f.spacing_hz > 0.0 {
                        format!(", comb {:.1} kHz x {}", f.spacing_hz / 1e3, f.count)
                    } else {
                        String::new()
                    }
                ));
            }
            egui::ScrollArea::vertical()
                .max_height(200.0)
                .show(ui, |ui| {
                    for a in self.alerts.iter().rev() {
                        ui.monospace(a);
                    }
                });
        } else {
            ui.add(egui::ProgressBar::new(self.walk.meter()).text(format!(
                "{:+.1} dB over the reference",
                self.walk.smoothed_db() - self.walk.reference_db()
            )));
            ui.label(match self.walk.trend() {
                1 => "Louder",
                -1 => "Quieter",
                _ => "Steady",
            });
            if let Some(r) = self.walk.readings().last() {
                ui.label(format!(
                    "Strongest spur {:.4} MHz ({:.1} dB); likely source: {}",
                    r.peak_hz / 1e6,
                    r.peak_db,
                    r.kind.name()
                ));
            }
            // the walk acts on its readings: none yet, nothing to act on
            let any = !self.walk.readings().is_empty();
            let why = "No reading yet: start the walk";
            ui.horizontal(|ui| {
                if ui.add_enabled(any, egui::Button::new("Here is quiet")).on_disabled_hover_text(why).clicked() {
                    self.walk.set_reference_now();
                }
                if ui.add_enabled(any, egui::Button::new("Ignore the signals now")).on_disabled_hover_text(why).clicked() {
                    self.walk.ignore_now();
                }
                if ui.add_enabled(any, egui::Button::new("Clear")).on_disabled_hover_text(why).clicked() {
                    self.walk.clear();
                }
                if ui.button("Save CSV...").clicked() {
                    self.msg = save_text("walk", "csv", &self.walk.csv());
                }
                if ui.button("Save GPX...").clicked() {
                    self.msg = save_text("walk", "gpx", &self.walk.gpx());
                }
            });
        }
        if !self.msg.is_empty() {
            ui.label(&self.msg);
        }
    }
}

// ------------------------------------------------------------------ bearing fix

#[derive(Serialize, Deserialize)]
pub(super) struct BearingPanel {
    lines: Vec<BearingLine>,
    robust: bool,
    ml: bool,
    range_km: f64,
    range_sigma_km: f64,
    #[serde(skip)]
    fix: Option<PosFix>,
}

impl Default for BearingPanel {
    fn default() -> Self {
        BearingPanel {
            lines: Vec::new(),
            robust: true,
            ml: true,
            range_km: 10.0,
            range_sigma_km: 3.0,
            fix: None,
        }
    }
}

impl Panel for BearingPanel {
    fn id(&self) -> &'static str {
        "tools_df_fix"
    }
    fn title(&self) -> &str {
        "Direction finding: position fix"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Tools
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        ui.label("Bearing lines (stations or one moving station) to a transmitter position with a 95 % ellipse.");
        let mut remove = None;
        egui::Grid::new("df_lines").striped(true).show(ui, |ui| {
            ui.label("Latitude");
            ui.label("Longitude");
            ui.label("Bearing");
            ui.label("Sigma");
            ui.label("");
            ui.end_row();
            for (i, l) in self.lines.iter_mut().enumerate() {
                ui.add(
                    egui::DragValue::new(&mut l.lat)
                        .range(-90.0..=90.0)
                        .speed(0.001)
                        .max_decimals(6),
                );
                ui.add(
                    egui::DragValue::new(&mut l.lon)
                        .range(-180.0..=180.0)
                        .speed(0.001)
                        .max_decimals(6),
                );
                ui.add(
                    egui::DragValue::new(&mut l.bearing_deg)
                        .range(0.0..=360.0)
                        .speed(0.5),
                );
                ui.add(
                    egui::DragValue::new(&mut l.sigma_deg)
                        .range(0.1..=45.0)
                        .speed(0.1),
                );
                if ui.button("Remove").clicked() {
                    remove = Some(i);
                }
                ui.end_row();
            }
        });
        if let Some(i) = remove {
            self.lines.remove(i);
        }
        ui.horizontal(|ui| {
            if ui.button("Add a line").clicked() {
                let (lat, lon) = cx.station.position.unwrap_or((0.0, 0.0));
                self.lines.push(BearingLine {
                    lat,
                    lon,
                    bearing_deg: 0.0,
                    sigma_deg: 3.0,
                });
            }
            ui.checkbox(&mut self.robust, "Drop bad lines");
            ui.checkbox(&mut self.ml, "Maximum likelihood");
        });
        ui.horizontal(|ui| {
            let m = if self.ml {
                FixMethod::MaxLikelihood
            } else {
                FixMethod::Stansfield
            };
            if ui.button("Fix").clicked() {
                self.fix = Some(if self.lines.len() == 1 {
                    fix_with_range_prior(
                        &self.lines[0],
                        self.range_km * 1e3,
                        self.range_sigma_km * 1e3,
                    )
                } else if self.robust {
                    fix_position_robust(&self.lines, m, 3.0, 6.0)
                } else {
                    fix_position(&self.lines, m)
                });
            }
            let name_lbl = ui.label("One line: range km");
            ui.add(egui::DragValue::new(&mut self.range_km).range(0.1..=5000.0)).labelled_by(name_lbl.id);
            let name_lbl = ui.label("+-");
            ui.add(egui::DragValue::new(&mut self.range_sigma_km).range(0.01..=5000.0)).labelled_by(name_lbl.id);
        });
        if let Some(f) = &self.fix {
            if f.ok {
                ui.label(RichText::new(format!("{:.5}, {:.5}", f.lat, f.lon)).strong());
                ui.label(format!(
                    "95 %: {:.0} x {:.0} m at {:.0} deg, CEP50 {:.0} m, rms residual {:.1} deg, {} lines used",
                    f.e95.semi_major_m, f.e95.semi_minor_m, f.e95.orientation_deg, f.cep50_m, f.rms_residual_deg, f.inliers
                ));
            } else {
                ui.label("No fix: the lines are parallel, meet behind a station, or are too few.");
            }
        }
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(self).ok()
    }
    fn load(&mut self, saved: &str) {
        if let Ok(p) = serde_json::from_str::<BearingPanel>(saved) {
            *self = p;
        }
    }
}
