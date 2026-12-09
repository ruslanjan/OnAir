// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The panels of the platform package `wide` (onair-wide); see
//! `docs/PLATFORM_PLAN.md`. Only that package edits this file.
//!
//! * "Wide receivers": more receivers of any mode on the span of the radio
//!   (the channels, their level, quality and decodes).
//! * "Signal identifier": what is this signal; the transponders of a wide
//!   capture.
//! * "Wide search": find the carriers of the span, identify them and give
//!   each one a receiver (whole-span decoding); in `wide_search.rs`.

use super::{EngineHost, Panel, PanelCtx, PanelGroup};
use egui::Ui;
use onair_core::{ModeId, Station};
use onair_modes::registry;
use onair_wide::auto::AUTO_ID_BASE;
use onair_wide::capture::{Capture, CaptureState, Job};
use onair_wide::quality::QualityMeter;
use onair_wide::sigid::{self, Verdict};
use onair_wide::transponders::{Transponder, TransponderParams, detect_transponders};
use onair_wide::{ChannelId, ChannelSpec, ChannelState, Wide, WideConfig};
use std::collections::HashMap;
use std::rc::Rc;

/// The panels of this package, in menu order.
pub fn panels() -> Vec<Box<dyn Panel>> {
    let wide = Rc::new(Wide::spawn(WideConfig::default()));
    vec![
        Box::new(Receivers::new(wide.clone())),
        Box::new(Identifier::new(wide.clone())),
        Box::new(super::wide_search::Search::new(wide)),
    ]
}

pub(super) fn mhz(hz: f64) -> String {
    format!("{:.4}", hz / 1e6)
}

/// A mode picker with a search box.
pub(super) fn mode_picker(ui: &mut Ui, id: &str, mode: &mut ModeId, search: &mut String) {
    egui::ComboBox::from_id_salt(id)
        .selected_text(registry::name(*mode))
        .width(160.0)
        .show_ui(ui, |ui| {
            ui.add(egui::TextEdit::singleline(search).hint_text("search"));
            let q = search.to_lowercase();
            let mut shown = 0;
            for d in registry::all() {
                if !q.is_empty() && !d.info.matches(&q) {
                    continue;
                }
                shown += 1;
                if shown > 60 {
                    ui.label("...");
                    break;
                }
                ui.selectable_value(mode, d.info.id, d.info.name)
                    .on_hover_text(d.info.blurb);
            }
        });
}

// ------------------------------------------------------------------ receivers

struct Receivers {
    wide: Rc<Wide>,
    new_mode: ModeId,
    new_mhz: f64,
    new_name: String,
    search: String,
    selected: Option<ChannelId>,
    station: Option<Station>,
    quality: HashMap<ChannelId, QualityMeter>,
    error: String,
    /// Loaded channels that the worker has not shown yet (saved as they are).
    pending: Vec<ChannelSpec>,
}

impl Receivers {
    fn new(wide: Rc<Wide>) -> Receivers {
        Receivers {
            wide,
            new_mode: ModeId("pocsag"),
            new_mhz: 0.0,
            new_name: String::new(),
            search: String::new(),
            selected: None,
            station: None,
            quality: HashMap::new(),
            error: String::new(),
            pending: Vec::new(),
        }
    }

    fn add(&mut self, spec: ChannelSpec) {
        match self.wide.add(spec.clone()) {
            Ok(_) => self.error.clear(),
            Err(e) => self.error = e,
        }
    }
}

impl Panel for Receivers {
    fn id(&self) -> &'static str {
        "wide_receivers"
    }
    fn title(&self) -> &str {
        "Wide receivers"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Radio
    }

    fn attach(&mut self, engine: &mut EngineHost<'_>) {
        if engine.add_tap(Box::new(self.wide.tap())).is_none() {
            self.error = "the engine refused the wide tap".into();
        }
        match engine.decode_injector() {
            Some(inj) => {
                self.wide.set_output(Some(Box::new(inj)));
            }
            None => {
                self.wide.set_output(None);
            }
        }
    }

    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        if self.station.as_ref() != Some(cx.station) {
            self.station = Some(cx.station.clone());
            self.wide.set_station(cx.station.clone());
        }
        let st = self.wide.status();
        if !st.bank.channels.is_empty() {
            self.pending.clear();
        }
        for c in &st.bank.channels {
            self.quality.entry(c.id).or_default().update(&c.status);
        }
        if self.quality.len() > st.bank.channels.len() {
            self.quality
                .retain(|i, _| st.bank.channels.iter().any(|c| c.id == *i));
        }
    }

    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let st = self.wide.status();
        let b = &st.bank;
        ui.horizontal_wrapped(|ui| {
            if b.rate > 0.0 {
                ui.label(format!(
                    "Span {} MHz, {:.3} Msps",
                    mhz(b.center),
                    b.rate / 1e6
                ));
            } else {
                ui.label("No span yet (start the radio).");
            }
            if b.bins > 0 {
                ui.label(format!("polyphase bank: {} bins", b.bins));
            }
            ui.label(format!("load {:.0} %", b.load * 100.0));
            if st.dropped_blocks > 0 {
                ui.colored_label(
                    egui::Color32::YELLOW,
                    format!("{} blocks dropped (too slow)", st.dropped_blocks),
                );
            }
            if b.dropped_decodes > 0 {
                ui.label(format!("{} decodes lost", b.dropped_decodes));
            }
        });
        ui.separator();
        // ---- add a channel
        ui.horizontal_wrapped(|ui| {
            ui.label("Add");
            mode_picker(ui, "wide-new-mode", &mut self.new_mode, &mut self.search);
            ui.label("at");
            ui.add(
                egui::DragValue::new(&mut self.new_mhz)
                    .range(0.0..=100_000.0)
                    .speed(0.001)
                    .max_decimals(6)
                    .suffix(" MHz"),
            );
            if ui
                .button("Here")
                .on_hover_text("The mode and frequency of the main receiver")
                .clicked()
            {
                self.new_mhz = (cx.center + cx.offset) / 1e6;
                self.new_mode = cx.mode;
            }
            ui.add(
                egui::TextEdit::singleline(&mut self.new_name)
                    .hint_text("name")
                    .desired_width(100.0),
            );
            if ui.button("Add").clicked() {
                let spec =
                    ChannelSpec::new(self.new_mode, self.new_mhz * 1e6).named(self.new_name.trim());
                self.add(spec);
                self.new_name.clear();
            }
        });
        if !self.error.is_empty() {
            ui.colored_label(egui::Color32::LIGHT_RED, &self.error);
        }
        ui.separator();
        // ---- the channels
        let mut remove = None;
        let mut toggle = None;
        egui::ScrollArea::vertical()
            .id_salt("wide-channels")
            .max_height(260.0)
            .show(ui, |ui| {
                egui::Grid::new("wide-channel-grid")
                    .num_columns(10)
                    .striped(true)
                    .show(ui, |ui| {
                        for h in [
                            "Name", "MHz", "Mode", "State", "Level", "SNR", "Quality", "Decodes",
                            "Last", "",
                        ] {
                            ui.strong(h);
                        }
                        ui.end_row();
                        for c in &b.channels {
                            let sel = self.selected == Some(c.id);
                            if ui.selectable_label(sel, c.spec.label()).clicked() {
                                self.selected = if sel { None } else { Some(c.id) };
                            }
                            ui.monospace(mhz(c.spec.freq_hz));
                            ui.label(registry::name(c.spec.mode));
                            let state = match c.state {
                                ChannelState::Running => egui::RichText::new(c.state.text()),
                                _ => egui::RichText::new(c.state.text()).weak(),
                            };
                            ui.label(state).on_hover_text(&c.path);
                            ui.monospace(if c.level_db > -190.0 {
                                format!("{:.1} dB", c.level_db)
                            } else {
                                "-".into()
                            });
                            ui.monospace(
                                c.status
                                    .snr_db
                                    .map(|s| format!("{s:.1} dB"))
                                    .unwrap_or_else(|| "-".into()),
                            );
                            let q = self.quality.get(&c.id).map(|q| q.report().clone());
                            ui.label(q.map_or("-".to_owned(), |q| {
                                if q.valid {
                                    format!("{} ({:.0} %)", q.label, q.percent)
                                } else {
                                    q.label.to_owned()
                                }
                            }));
                            ui.monospace(c.decodes.to_string());
                            ui.label(
                                c.recent
                                    .last()
                                    .map(|(_, s)| s.chars().take(48).collect::<String>())
                                    .unwrap_or_default(),
                            );
                            ui.horizontal(|ui| {
                                if ui
                                    .small_button("Listen")
                                    .on_hover_text("Tune the main receiver here")
                                    .clicked()
                                {
                                    let f = c.spec.freq_hz;
                                    if b.rate > 0.0 && (f - b.center).abs() < 0.45 * b.rate {
                                        cx.tune(None, Some(f - b.center));
                                    } else {
                                        cx.tune(Some(f), Some(0.0));
                                    }
                                    cx.set_mode(c.spec.mode);
                                }
                                let on = c.spec.enabled;
                                if ui.small_button(if on { "Off" } else { "On" }).clicked() {
                                    toggle = Some((c.id, !on));
                                }
                                if ui.small_button("Remove").clicked() {
                                    remove = Some(c.id);
                                }
                            });
                            ui.end_row();
                        }
                    });
            });
        if let Some(id) = remove {
            self.wide.remove(id);
            self.quality.remove(&id);
        }
        if let Some((id, on)) = toggle
            && let Some(c) = b.channels.iter().find(|c| c.id == id)
        {
            let mut s = c.spec.clone();
            s.enabled = on;
            self.wide.update(id, s);
        }
        // ---- the selected channel
        if let Some(c) = self
            .selected
            .and_then(|id| b.channels.iter().find(|c| c.id == id))
        {
            ui.separator();
            ui.strong(c.spec.label());
            if !c.status.text.is_empty() {
                ui.label(&c.status.text);
            }
            if !c.note.is_empty() {
                ui.colored_label(egui::Color32::YELLOW, &c.note);
            }
            egui::ScrollArea::vertical()
                .id_salt("wide-detail")
                .max_height(200.0)
                .show(ui, |ui| {
                    for (t, s) in c.recent.iter().rev() {
                        let age = t.elapsed().map(|d| d.as_secs()).unwrap_or(0);
                        ui.monospace(format!("{age:>5} s  {s}"));
                    }
                    if !c.text.is_empty() {
                        ui.separator();
                        let tail: String = c
                            .text
                            .chars()
                            .rev()
                            .take(2000)
                            .collect::<Vec<_>>()
                            .into_iter()
                            .rev()
                            .collect();
                        ui.monospace(tail);
                    }
                    for t in &c.tables {
                        ui.separator();
                        ui.strong(&t.title);
                        egui::Grid::new(format!("wide-table-{}-{}", c.id.0, t.key))
                            .striped(true)
                            .show(ui, |ui| {
                                for h in &t.columns {
                                    ui.strong(h);
                                }
                                ui.end_row();
                                for r in t.rows.iter().take(50) {
                                    for v in r {
                                        ui.label(v);
                                    }
                                    ui.end_row();
                                }
                            });
                    }
                });
        }
        if !b.notes.is_empty() {
            ui.separator();
            ui.collapsing(format!("Notes ({})", b.notes.len()), |ui| {
                for n in b.notes.iter().rev() {
                    ui.label(n);
                }
            });
        }
    }

    fn save(&self) -> Option<String> {
        // the channels as the worker has them (a receiver may have moved one)
        let st = self.wide.status();
        // (the channels of the automatic search are not saved)
        let mut v: Vec<&ChannelSpec> = st
            .bank
            .channels
            .iter()
            .filter(|c| c.id.0 < AUTO_ID_BASE)
            .map(|c| &c.spec)
            .collect();
        if v.is_empty() {
            v = self.pending.iter().collect();
        }
        serde_json::to_string(&v).ok()
    }

    fn load(&mut self, saved: &str) {
        let Ok(v) = serde_json::from_str::<Vec<ChannelSpec>>(saved) else {
            return;
        };
        for s in v.into_iter().take(onair_wide::bank::MAX_CHANNELS) {
            if registry::get(s.mode).is_some() {
                self.pending.push(s.clone());
                self.add(s);
            }
        }
    }
}

// ------------------------------------------------------------------ identifier

struct Identifier {
    wide: Rc<Wide>,
    cap: Capture,
    seconds: f64,
    tps: Option<Vec<Transponder>>,
    tp_min_rs: f64,
    note: String,
}

impl Identifier {
    fn new(wide: Rc<Wide>) -> Identifier {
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
