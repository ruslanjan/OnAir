// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The signal identifier.

use super::*;

pub(super) struct Identifier {
    wide: Rc<Wide>,
    pub(super) cap: Capture,
    seconds: f64,
    tps: Option<Vec<Transponder>>,
    tp_min_rs: f64,
    note: String,
    /// The note is an error (red), not a confirmation.
    note_bad: bool,
}

/// What a button of the results asks for.
enum Act {
    /// Tune the main receiver to this frequency (Hz); with a mode: set
    /// it and start decoding.
    Tune(f64, Option<ModeId>),
    /// A channel of the wide receivers.
    Wide(ChannelSpec),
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
            note_bad: false,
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
            self.note_bad = true;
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
                .on_hover_text("The signal the main receiver is tuned to, whatever mode is set")
                .clicked()
            {
                let width_hz = registry::info(cx.mode).map_or(25e3, |i| i.bandwidth.abs().max(1e3));
                // the capture is centred on the radio's centre: the offset is the place
                self.cap.start(
                    Job::At {
                        hz: cx.offset,
                        width_hz,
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
            let colour = if self.note_bad {
                egui::Color32::LIGHT_RED
            } else {
                egui::Color32::LIGHT_GREEN
            };
            ui.colored_label(colour, &self.note);
        }
        let mut act = None;
        match self.cap.state() {
            CaptureState::Idle => {
                ui.label("Pick what to identify, or switch Identify on over the spectrum and click a signal.");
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
                    ui.label("measuring it and trying the decoders that fit");
                });
            }
            CaptureState::Done(r) => {
                if r.found.is_empty() {
                    ui.label("No signal above the noise floor.");
                }
                let single = r.found.len() == 1;
                egui::ScrollArea::vertical()
                    .id_salt("wide-id-results")
                    .max_height(420.0)
                    .show(ui, |ui| {
                        for (i, (reg, res)) in r.found.iter().enumerate() {
                            if i > 0 {
                                ui.separator();
                            }
                            if let Some(a) =
                                result_ui(ui, i, r.center + res.f.centre_hz, reg, res, single)
                            {
                                act = Some(a);
                            }
                        }
                    });
            }
        }
        match act {
            Some(Act::Tune(rf, mode)) => {
                // the frequency itself, not the offset in the capture: the
                // radio may have been retuned since
                let off = rf - cx.center;
                if off.abs() <= 0.45 * snap.sample_rate.max(1.0) {
                    cx.tune(None, Some(off));
                } else {
                    cx.tune(Some(rf), Some(0.0));
                }
                self.note_bad = false;
                self.note = match mode {
                    Some(m) => {
                        cx.set_mode(m);
                        cx.start_receiver();
                        format!("Decoding {} MHz as {}.", mhz(rf), registry::name(m))
                    }
                    None => format!("Tuned to {} MHz.", mhz(rf)),
                };
            }
            Some(Act::Wide(spec)) => {
                let text = format!("{} MHz as {}", mhz(spec.freq_hz), registry::name(spec.mode));
                match self.wide.add(spec) {
                    Ok(_) => {
                        self.note_bad = false;
                        self.note = format!("Added {text} to the wide receivers.");
                        cx.open_panel("wide_receivers");
                    }
                    Err(e) => {
                        self.note_bad = true;
                        self.note = format!("Could not add {text}: {e}");
                    }
                }
            }
            None => {}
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

/// How sure, as a bar with the percentage in it.
fn confidence_bar(ui: &mut Ui, p: f64) {
    let p = p.clamp(0.0, 1.0) as f32;
    let colour = if p >= 0.6 {
        egui::Color32::from_rgb(60, 140, 70)
    } else if p >= 0.3 {
        egui::Color32::from_rgb(160, 130, 40)
    } else {
        egui::Color32::from_gray(90)
    };
    ui.add(
        egui::ProgressBar::new(p)
            .desired_width(70.0)
            .fill(colour)
            .text(format!("{:.0} %", p * 100.0)),
    )
    .on_hover_text("How sure the identifier is that this is the signal");
}

/// One identified signal: the answer, how sure, the candidates with their
/// buttons, and the reasons.
fn result_ui(
    ui: &mut Ui,
    i: usize,
    rf: f64,
    reg: &sigid::Region,
    res: &sigid::IdResult,
    open: bool,
) -> Option<Act> {
    let mut act = None;
    let colour = match res.verdict {
        Verdict::Likely => egui::Color32::LIGHT_GREEN,
        Verdict::Ambiguous => egui::Color32::YELLOW,
        Verdict::Unknown => ui.visuals().text_color(),
    };
    ui.horizontal_wrapped(|ui| {
        ui.colored_label(colour, format!("{} MHz: {}", mhz(rf), res.headline));
        if res.f.valid
            && ui
                .small_button("Tune")
                .on_hover_text("Tune the main receiver to this signal; the mode stays")
                .clicked()
        {
            act = Some(Act::Tune(rf, None));
        }
    });
    if !res.f.valid {
        return act;
    }
    if res.cands.is_empty() {
        ui.weak("No signal of the list has this modulation, rate and width.");
    }
    for (n, c) in res.cands.iter().take(3).enumerate() {
        ui.push_id((i, n), |ui| {
            ui.horizontal_wrapped(|ui| {
                confidence_bar(ui, c.confidence);
                ui.strong(&c.name);
                if c.decodes.is_some_and(|d| d > 0) {
                    ui.colored_label(egui::Color32::LIGHT_GREEN, "decoder reads it")
                        .on_hover_text("Its decoder read frames from the captured samples");
                }
                match c.mode {
                    Some(m) => {
                        if ui
                            .small_button("Decode")
                            .on_hover_text("Tune the main receiver to the signal, set this mode and start")
                            .clicked()
                        {
                            act = Some(Act::Tune(rf, Some(m)));
                        }
                        if ui
                            .small_button("Add wide channel")
                            .on_hover_text("Decode it beside the main receiver (the Wide receivers window)")
                            .clicked()
                        {
                            act = Some(Act::Wide(ChannelSpec::new(m, rf).named(&c.name)));
                        }
                    }
                    None => {
                        ui.weak("no decoder for it")
                            .on_hover_text("The identifier knows this signal, but the program has no mode that decodes it");
                    }
                }
            });
        });
    }
    egui::CollapsingHeader::new("Why")
        .id_salt(("wide-id-why", i))
        .default_open(open)
        .show(ui, |ui| {
            ui.label(format!(
                "region {:.1} .. {:.1} kHz, SNR {:.1} dB, {:.0} ms",
                reg.lo_hz / 1e3,
                reg.hi_hz / 1e3,
                res.f.snr_db,
                res.ms
            ));
            for c in res.cands.iter().take(6) {
                ui.strong(format!(
                    "{} ({:.0} %, score {:.0} of 100)",
                    c.name,
                    c.confidence * 100.0,
                    c.score
                ));
                for e in &c.evidence {
                    ui.label(format!("    {e}"));
                }
            }
            if ui.small_button("Copy as text").clicked() {
                ui.ctx().copy_text(sigid::to_text(res));
            }
        });
    act
}
