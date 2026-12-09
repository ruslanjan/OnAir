// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The signal identifier.

use super::*;

pub(super) struct Identifier {
    wide: Rc<Wide>,
    cap: Capture,
    seconds: f64,
    tps: Option<Vec<Transponder>>,
    tp_min_rs: f64,
    note: String,
}

impl Identifier {
    pub(super) fn new(wide: Rc<Wide>) -> Identifier {
        Identifier {
            wide,
            cap: Capture::new(),
            seconds: 0.0,
            tps: None,
            tp_min_rs: 1e6,
            note: String::new(),
        }
    }
}

impl Panel for Identifier {
    fn id(&self) -> &'static str {
        "wide_identify"
    }
    fn title(&self) -> &str {
        "Signal identifier"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Radio
    }

    fn attach(&mut self, engine: &mut EngineHost<'_>) {
        if engine.add_tap(Box::new(self.cap.tap())).is_none() {
            self.note = "the engine refused the identifier tap".into();
        }
    }

    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        // "Identify signal" of the spectrum's right-click menu
        if let Some((lo_hz, hi_hz)) = cx.identify {
            self.cap.start(Job::One { lo_hz, hi_hz }, self.seconds);
        }
    }

    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let snap = cx.snapshot;
        ui.horizontal_wrapped(|ui| {
            if ui.button("Strongest signal").clicked() {
                self.cap.start(
                    Job::One {
                        lo_hz: 0.0,
                        hi_hz: 0.0,
                    },
                    self.seconds,
                );
            }
            if ui
                .button("Tuned channel")
                .on_hover_text("The band of the main receiver's channel")
                .clicked()
            {
                let bw = registry::info(cx.mode).map_or(25e3, |i| i.bandwidth.abs().max(1e3));
                self.cap.start(
                    Job::One {
                        lo_hz: cx.offset - bw / 2.0,
                        hi_hz: cx.offset + bw / 2.0,
                    },
                    self.seconds,
                );
            }
            if ui.button("All signals").clicked() {
                self.cap.start(Job::All { max_n: 12 }, self.seconds);
            }
            ui.label("seconds");
            ui.add(
                egui::DragValue::new(&mut self.seconds)
                    .range(0.0..=4.0)
                    .speed(0.05)
                    .max_decimals(2),
            )
            .on_hover_text("0: automatic");
        });
        if !self.note.is_empty() {
            ui.colored_label(egui::Color32::LIGHT_RED, &self.note);
        }
        let mut add = None;
        match self.cap.state() {
            CaptureState::Idle => {
                ui.label("Pick what to identify.");
            }
            CaptureState::Collecting(p) => {
                ui.add(egui::ProgressBar::new(p).text("collecting samples"));
                if ui.button("Cancel").clicked() {
                    self.cap.cancel();
                }
            }
            CaptureState::Working => {
                ui.horizontal(|ui| {
                    ui.spinner();
                    ui.label("working it out");
                });
            }
            CaptureState::Done(r) => {
                if r.found.is_empty() {
                    ui.label("No signal above the noise floor.");
                }
                egui::ScrollArea::vertical()
                    .id_salt("wide-id-results")
                    .max_height(420.0)
                    .show(ui, |ui| {
                        for (i, (reg, res)) in r.found.iter().enumerate() {
                            let rf = r.center + res.f.centre_hz;
                            let colour = match res.verdict {
                                Verdict::Likely => egui::Color32::LIGHT_GREEN,
                                Verdict::Ambiguous => egui::Color32::YELLOW,
                                Verdict::Unknown => ui.visuals().text_color(),
                            };
                            ui.colored_label(colour, format!("{} MHz: {}", mhz(rf), res.headline));
                            ui.collapsing(format!("Details {}", i + 1), |ui| {
                                ui.label(format!(
                                    "region {:.1} .. {:.1} kHz, SNR {:.1} dB, {:.0} ms",
                                    reg.lo_hz / 1e3,
                                    reg.hi_hz / 1e3,
                                    res.f.snr_db,
                                    res.ms
                                ));
                                for c in res.cands.iter().take(6) {
                                    ui.horizontal(|ui| {
                                        ui.strong(format!(
                                            "{} ({:.0} %)",
                                            c.name,
                                            c.confidence * 100.0
                                        ));
                                        if let Some(m) = c.mode {
                                            if ui.small_button("Tune").clicked() {
                                                cx.tune(None, Some(res.f.centre_hz));
                                                cx.set_mode(m);
                                            }
                                            if ui.small_button("Add wide channel").clicked() {
                                                add = Some(ChannelSpec::new(m, rf).named(&c.name));
                                            }
                                        }
                                    });
                                    for e in &c.evidence {
                                        ui.label(format!("    {e}"));
                                    }
                                }
                                if ui.small_button("Copy as text").clicked() {
                                    ui.ctx().copy_text(sigid::to_text(res));
                                }
                            });
                        }
                    });
            }
        }
        if let Some(s) = add
            && let Err(e) = self.wide.add(s)
        {
            self.note = e;
        }
        ui.separator();
        // ---- transponders (from the engine's spectrum: cheap, on the UI thread)
        ui.horizontal(|ui| {
            if ui.button("Find transponders").clicked() {
                let p = TransponderParams {
                    min_rs_hz: self.tp_min_rs,
                    ..TransponderParams::default()
                };
                self.tps = Some(detect_transponders(&snap.spectrum, snap.sample_rate, &p));
            }
            ui.label("narrowest");
            ui.add(
                egui::DragValue::new(&mut self.tp_min_rs)
                    .range(10e3..=50e6)
                    .speed(1e4)
                    .suffix(" Bd"),
            );
        });
        if let Some(t) = &self.tps {
            if t.is_empty() {
                ui.label("No transponder in the spectrum.");
            }
            egui::Grid::new("wide-tp-grid")
                .striped(true)
                .show(ui, |ui| {
                    for h in ["MHz", "Symbol rate", "Width", "Roll-off", "SNR"] {
                        ui.strong(h);
                    }
                    ui.end_row();
                    for x in t {
                        ui.monospace(mhz(snap.center + x.center_hz));
                        ui.monospace(sigid::rate_text(x.rs_hz));
                        ui.monospace(sigid::hz_text(x.bw_hz));
                        ui.monospace(if x.roll_off > 0.0 {
                            format!("{:.2}", x.roll_off)
                        } else {
                            "-".into()
                        });
                        ui.monospace(format!(
                            "{:.1} dB{}",
                            x.snr_db,
                            if x.clipped { " (edge)" } else { "" }
                        ));
                        ui.end_row();
                    }
                });
        }
    }

    fn save(&self) -> Option<String> {
        Some(format!("{} {}", self.seconds, self.tp_min_rs))
    }

    fn load(&mut self, saved: &str) {
        let mut it = saved.split_whitespace().map(|s| s.parse::<f64>().ok());
        if let Some(Some(s)) = it.next()
            && (0.0..=4.0).contains(&s)
        {
            self.seconds = s;
        }
        if let Some(Some(r)) = it.next()
            && (10e3..=50e6).contains(&r)
        {
            self.tp_min_rs = r;
        }
    }
}
