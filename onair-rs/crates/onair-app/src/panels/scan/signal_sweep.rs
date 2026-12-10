// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `scan_sweep`: the older signal sweep with a trace and a signal log.

use super::*;

#[derive(Default)]
pub(super) struct SweepPanel {
    cfg: SweepConfig,
    handle: Option<SweepHandle>,
    new_signals: VecDeque<String>,
    note: String,
}

impl Panel for SweepPanel {
    fn id(&self) -> &'static str {
        "scan_sweep"
    }
    fn title(&self) -> &str {
        "Signal sweep"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Scan
    }
    fn attach(&mut self, engine: &mut EngineHost<'_>) {
        let (tap, h) = SweepTap::new();
        self.handle = engine.add_tap(Box::new(tap)).map(|_| h);
    }
    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        let Some(h) = &self.handle else { return };
        for e in h.take_events(256) {
            if let SweepEvent::NewSignal(s) = e {
                push_row(
                    &mut self.new_signals,
                    format!(
                        "{} new signal {} ({:.1} dB)",
                        clock(wall_now()),
                        mhz(s.freq_hz),
                        s.snr_db
                    ),
                );
            }
        }
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        let st = self.handle.as_ref().map(|h| h.status()).unwrap_or_default();
        egui::Grid::new("sweep_cfg").num_columns(4).show(ui, |ui| {
            let mut start = self.cfg.start_hz / 1e6;
            let mut stop = self.cfg.stop_hz / 1e6;
            let mut bin = self.cfg.bin_hz / 1e3;
            ui.label("From");
            ui.add(
                egui::DragValue::new(&mut start)
                    .range(0.01..=10_000.0)
                    .speed(0.1)
                    .suffix(" MHz"),
            );
            ui.label("To");
            ui.add(
                egui::DragValue::new(&mut stop)
                    .range(0.01..=10_000.0)
                    .speed(0.1)
                    .suffix(" MHz"),
            );
            ui.end_row();
            ui.label("Bin");
            ui.add(
                egui::DragValue::new(&mut bin)
                    .range(0.01..=1000.0)
                    .speed(0.1)
                    .suffix(" kHz"),
            );
            ui.label("Threshold");
            ui.add(
                egui::DragValue::new(&mut self.cfg.threshold_db)
                    .range(1.0..=60.0)
                    .suffix(" dB"),
            );
            ui.end_row();
            ui.label("Frames per step");
            ui.add(egui::DragValue::new(&mut self.cfg.frames).range(1..=64));
            ui.checkbox(&mut self.cfg.repeat, "Repeat");
            ui.checkbox(&mut self.cfg.flatten_hops, "Level-match the steps");
            ui.end_row();
            self.cfg.start_hz = start * 1e6;
            self.cfg.stop_hz = stop * 1e6;
            self.cfg.bin_hz = bin * 1e3;
        });
        ui.horizontal(|ui| {
            if !st.running {
                if ui.button("Start").clicked() {
                    match (&self.handle, self.cfg.problem()) {
                        (None, _) => self.note = "Start the engine first.".into(),
                        (_, Some(p)) => self.note = p,
                        (Some(h), None) => {
                            self.note.clear();
                            h.send(SweepCmd::Start(self.cfg.clone()));
                        }
                    }
                }
            } else if ui.button("Stop").clicked()
                && let Some(h) = &self.handle
            {
                h.send(SweepCmd::Stop);
            }
            if ui.button("Clear signals").clicked()
                && let Some(h) = &self.handle
            {
                h.send(SweepCmd::ClearLog);
                self.new_signals.clear();
            }
            ui.label(format!("step {}/{}, sweeps {}", st.hop, st.hops, st.sweeps));
        });
        for n in [&st.note, &self.note] {
            if !n.is_empty() {
                ui.label(n.as_str());
            }
        }
        if let Some(s) = &st.last {
            ui.horizontal(|ui| {
                ui.label(format!(
                    "Floor {:.1} dB, {} signals, {:.1} s",
                    s.floor_overall_db,
                    s.signals.len(),
                    s.elapsed_s
                ));
                if ui.button("Copy sweep as CSV").clicked() {
                    ui.ctx()
                        .copy_text(sweep::to_csv(std::slice::from_ref(s.as_ref())));
                }
                if ui.button("Copy signals as CSV").clicked() {
                    ui.ctx().copy_text(sweep::signals_csv(&st.signals));
                }
            });
            let cols = sweep::panorama_columns(s, 4000);
            let n = cols.len().max(1);
            let span = s.bin_hz * s.bins() as f64;
            let pts: Vec<[f64; 2]> = cols
                .iter()
                .enumerate()
                .map(|(i, &v)| {
                    [
                        (s.start_hz + span * i as f64 / n as f64) / 1e6,
                        f64::from(v),
                    ]
                })
                .collect();
            let floor: Vec<[f64; 2]> = vec![
                [s.start_hz / 1e6, f64::from(s.floor_overall_db)],
                [(s.start_hz + span) / 1e6, f64::from(s.floor_overall_db)],
            ];
            Plot::new("scan_sweep_plot")
                .height(220.0)
                .x_axis_label("MHz")
                .y_axis_label("dB")
                .show(ui, |p| {
                    p.line(Line::new("level", PlotPoints::new(pts)));
                    p.line(Line::new("floor", PlotPoints::new(floor)));
                });
        }
        egui::CollapsingHeader::new(format!("Signal log ({})", st.signals.len())).show(ui, |ui| {
            egui::ScrollArea::vertical()
                .id_salt("sweep_sig")
                .max_height(180.0)
                .show(ui, |ui| {
                    for r in st.signals.iter() {
                        ui.label(format!(
                            "{} {:.1} kHz wide, SNR {:.1} dB (max {:.1}), seen {} times",
                            mhz(r.freq_hz),
                            r.bw_hz / 1e3,
                            r.snr_db,
                            r.max_snr_db,
                            r.count
                        ));
                    }
                });
        });
        egui::CollapsingHeader::new("New signals").show(ui, |ui| {
            for l in self.new_signals.iter().rev().take(50) {
                ui.label(l);
            }
        });
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.cfg).ok()
    }
    fn load(&mut self, saved: &str) {
        if let Ok(c) = serde_json::from_str(saved) {
            self.cfg = c;
        }
    }
}
