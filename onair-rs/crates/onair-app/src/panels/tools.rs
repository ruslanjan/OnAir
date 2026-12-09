// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The panels of the platform package `tools` (onair-tools); see
//! `docs/PLATFORM_PLAN.md`. Only that package edits this file.
//!
//! One shared IQ clip: the "IQ capture" panel fills it from the engine (a
//! tap) or from a file. The analysis panels (Signal Lab, Protocol Lab,
//! reception doctor, self-calibration) work on that clip on a job thread.
//! The interference hunter reads the engine spectrum. The bearing fix panel
//! needs no IQ.

use super::{EngineHost, Panel, PanelCtx, PanelGroup};
use egui::{RichText, Ui};
use onair_tools::df::position::{
    BearingLine, Fix as PosFix, FixMethod, fix_position, fix_position_robust, fix_with_range_prior,
};
use onair_tools::doctor::{self, Context, Fix, Severity};
use onair_tools::rfi::{self, Monitor, MonitorConfig, Sweep, Walk, WalkConfig};
use onair_tools::selfcal::{self, Estimate, LiveKind, PpmAverager, RefKind, Tcxo};
use onair_tools::{CaptureBuffer, CaptureKind, IqClip, Job, capture, protolab, signallab};
use serde::{Deserialize, Serialize};
use std::cell::RefCell;
use std::rc::Rc;
use std::sync::Arc;

/// The default length of a capture, seconds.
const DEFAULT_SECONDS: f64 = 2.0;
/// The most samples a clip may hold (64 M samples, 512 MB).
const MAX_CLIP: usize = 64 << 20;

/// What the panels share: the capture buffer and the latest clip.
struct Shared {
    buf: CaptureBuffer,
    clip: Option<Arc<IqClip>>,
    /// Increments when a new clip arrives.
    seq: u64,
    seconds: f64,
    capturing: bool,
}

impl Shared {
    fn set_clip(&mut self, c: IqClip) {
        self.clip = Some(Arc::new(c));
        self.seq += 1;
    }
}

type SharedRc = Rc<RefCell<Shared>>;

/// The panels of this package, in menu order.
pub fn panels() -> Vec<Box<dyn Panel>> {
    let sh: SharedRc = Rc::new(RefCell::new(Shared {
        buf: CaptureBuffer::new((DEFAULT_SECONDS * 2.4e6) as usize),
        clip: None,
        seq: 0,
        seconds: DEFAULT_SECONDS,
        capturing: false,
    }));
    vec![
        Box::new(CapturePanel {
            sh: sh.clone(),
            kind: CaptureKind::Source,
            msg: String::new(),
        }),
        Box::new(SignalLabPanel {
            sh: sh.clone(),
            job: None,
            res: None,
            msg: String::new(),
        }),
        Box::new(ProtoLabPanel {
            sh: sh.clone(),
            job: None,
            res: None,
            pick: 0,
            msg: String::new(),
        }),
        Box::new(DoctorPanel {
            sh: sh.clone(),
            job: None,
            res: None,
            msg: String::new(),
        }),
        Box::new(SelfCalPanel::new(sh)),
        Box::new(RfiPanel::default()),
        Box::new(BearingPanel::default()),
    ]
}

/// The current clip, or a note in `msg`.
fn take_clip(sh: &SharedRc, msg: &mut String) -> Option<Arc<IqClip>> {
    let c = sh.borrow().clip.clone();
    if c.is_none() {
        *msg = "No IQ yet: open Tools > IQ capture and capture or load a clip.".into();
    }
    c
}

fn clip_line(ui: &mut Ui, sh: &SharedRc) {
    let s = sh.borrow();
    match &s.clip {
        Some(c) => ui.label(format!(
            "Clip: {} - {} samples at {:.0} S/s ({:.2} s), centre {:.6} MHz",
            c.label,
            c.samples.len(),
            c.rate,
            c.duration(),
            c.center / 1e6
        )),
        None => ui.label("No clip. Use Tools > IQ capture."),
    };
}

fn save_text(name: &str, ext: &str, text: &str) -> String {
    let Some(p) = rfd::FileDialog::new()
        .set_file_name(format!("{name}.{ext}"))
        .add_filter(ext, &[ext])
        .save_file()
    else {
        return String::new();
    };
    match std::fs::write(&p, text) {
        Ok(()) => format!("Saved {}", p.display()),
        Err(e) => format!("Cannot write {}: {e}", p.display()),
    }
}

// ------------------------------------------------------------------ capture

struct CapturePanel {
    sh: SharedRc,
    kind: CaptureKind,
    msg: String,
}

impl Panel for CapturePanel {
    fn id(&self) -> &'static str {
        "tools_capture"
    }
    fn title(&self) -> &str {
        "IQ capture"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Tools
    }
    fn attach(&mut self, engine: &mut EngineHost<'_>) {
        let tap = self.sh.borrow().buf.tap();
        engine.add_tap(Box::new(tap));
    }
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        let mut s = self.sh.borrow_mut();
        if !s.capturing {
            return;
        }
        let full = s.buf.pump();
        if full || !cx.snapshot.running {
            s.buf.stop();
            s.capturing = false;
            let mut c = s.buf.clip();
            if c.samples.is_empty() {
                self.msg = "Nothing was captured (is the radio running?).".into();
                return;
            }
            c.label = format!(
                "{} capture",
                match self.kind {
                    CaptureKind::Source => "source",
                    CaptureKind::Channel => "channel",
                }
            );
            self.msg = format!("Captured {:.2} s.", c.duration());
            s.set_clip(c);
        }
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        ui.horizontal(|ui| {
            ui.radio_value(&mut self.kind, CaptureKind::Source, "Source (full band)");
            ui.radio_value(&mut self.kind, CaptureKind::Channel, "Channel (after the mixer)");
        });
        {
            let mut s = self.sh.borrow_mut();
            ui.horizontal(|ui| {
                ui.label("Seconds:");
                ui.add(egui::DragValue::new(&mut s.seconds).range(0.05..=60.0).speed(0.05));
            });
            let rate = cx.snapshot.sample_rate.max(1.0);
            let n = ((s.seconds * rate) as usize).clamp(1024, MAX_CLIP);
            ui.horizontal(|ui| {
                if !s.capturing {
                    let can = cx.snapshot.running;
                    if ui
                        .add_enabled(can, egui::Button::new("Capture"))
                        .on_disabled_hover_text("Start the radio first.")
                        .clicked()
                    {
                        s.buf.set_max_samples(n);
                        s.buf.arm(self.kind);
                        s.capturing = true;
                        self.msg = "Capturing...".into();
                    }
                } else {
                    ui.spinner();
                    ui.label(format!("{} / {}", s.buf.len(), s.buf.max_samples()));
                    if ui.button("Stop").clicked() {
                        s.buf.stop();
                        s.capturing = false;
                        let mut c = s.buf.clip();
                        c.label = "capture (stopped)".into();
                        if !c.samples.is_empty() {
                            s.set_clip(c);
                        }
                    }
                }
            });
            ui.label(format!(
                "Blocks dropped by the tap: {}",
                s.buf.shared().dropped()
            ));
        }
        ui.horizontal(|ui| {
            if ui.button("Load IQ file...").clicked()
                && let Some(p) = rfd::FileDialog::new().pick_file()
            {
                match capture::load_file(&p, MAX_CLIP, 0) {
                    Ok(c) => {
                        self.msg = format!("Loaded {:.2} s.", c.duration());
                        self.sh.borrow_mut().set_clip(c);
                    }
                    Err(e) => self.msg = e,
                }
            }
            let clip = self.sh.borrow().clip.clone();
            if ui
                .add_enabled(clip.is_some(), egui::Button::new("Save as SigMF..."))
                .clicked()
                && let Some(c) = clip
                && let Some(p) = rfd::FileDialog::new()
                    .set_file_name("capture.sigmf-data")
                    .save_file()
            {
                self.msg = match capture::save_sigmf(&p, &c) {
                    Ok(()) => format!("Saved {}", p.display()),
                    Err(e) => e,
                };
            }
        });
        clip_line(ui, &self.sh);
        if !self.msg.is_empty() {
            ui.label(&self.msg);
        }
    }
}

// ------------------------------------------------------------------ Signal Lab

struct SignalLabPanel {
    sh: SharedRc,
    job: Option<Job<signallab::Analysis>>,
    res: Option<signallab::Analysis>,
    msg: String,
}

impl Panel for SignalLabPanel {
    fn id(&self) -> &'static str {
        "tools_signallab"
    }
    fn title(&self) -> &str {
        "Signal Lab"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Tools
    }
    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        if let Some(j) = &mut self.job
            && let Some(r) = j.poll()
        {
            self.job = None;
            match r {
                Ok(a) => self.res = Some(a),
                Err(e) => self.msg = e,
            }
        }
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        ui.label("Blind analysis of an unknown digital signal: channel, modulation, symbol rate, line code, frames, checksums, fields.");
        clip_line(ui, &self.sh);
        ui.horizontal(|ui| {
            if self.job.is_some() {
                ui.spinner();
                ui.label("Analysing...");
            } else if ui.button("Analyse the clip").clicked()
                && let Some(c) = take_clip(&self.sh, &mut self.msg)
            {
                self.msg.clear();
                self.job = Some(Job::spawn("signallab", move || {
                    signallab::analyse(&c.samples, c.rate, &signallab::Options::default())
                }));
            }
            if let Some(a) = &self.res {
                if ui.button("Save JSON...").clicked() {
                    self.msg = save_text(
                        "signal",
                        "json",
                        &signallab::export::save_analysis_json(a),
                    );
                }
                if ui.button("Save CSV...").clicked() {
                    self.msg = save_text("frames", "csv", &signallab::export::to_csv(a));
                }
                if ui.button("Save mode JSON...").clicked() {
                    self.msg = save_text("mode", "json", &signallab::export::to_mode_json(a));
                }
            }
        });
        if !self.msg.is_empty() {
            ui.label(&self.msg);
        }
        let Some(a) = &self.res else { return };
        ui.separator();
        egui::Grid::new("sl_sum").striped(true).show(ui, |ui| {
            ui.label("Modulation");
            ui.label(format!("{:?} ({} levels)", a.used_mod, a.used_order));
            ui.end_row();
            ui.label("Symbol rate");
            ui.label(format!("{:.1} Bd", a.rate.baud));
            ui.end_row();
            ui.label("Bandwidth / offset");
            ui.label(format!(
                "{:.0} Hz / {:+.0} Hz, SNR {:.1} dB",
                a.channel.bw99_hz, a.channel.offset_hz, a.channel.snr_db
            ));
            ui.end_row();
            ui.label("Line code");
            ui.label(a.line.code.name());
            ui.end_row();
            ui.label("Frames");
            ui.label(format!(
                "{} (sync {})",
                a.frame.frames.len(),
                signallab::bits_to_hex(&a.frame.sync.pattern)
            ));
            ui.end_row();
            ui.label("Checksums");
            ui.label(
                a.checks
                    .first()
                    .map(|c| format!("{c:?}"))
                    .unwrap_or_else(|| "none found".into()),
            );
            ui.end_row();
        });
        ui.collapsing("What each stage decided", |ui| {
            for l in &a.log {
                ui.label(l);
            }
        });
        ui.collapsing("Frames (hex)", |ui| {
            egui::ScrollArea::vertical().max_height(240.0).show(ui, |ui| {
                ui.monospace(signallab::export::to_hex_dump(a));
            });
        });
    }
}

// ------------------------------------------------------------------ Protocol Lab

struct ProtoLabPanel {
    sh: SharedRc,
    job: Option<Job<protolab::pipeline::Report>>,
    res: Option<protolab::pipeline::Report>,
    pick: usize,
    msg: String,
}

impl Panel for ProtoLabPanel {
    fn id(&self) -> &'static str {
        "tools_protolab"
    }
    fn title(&self) -> &str {
        "Protocol Lab"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Tools
    }
    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        if let Some(j) = &mut self.job
            && let Some(r) = j.poll()
        {
            self.job = None;
            match r {
                Ok(a) => {
                    self.res = Some(a);
                    self.pick = 0;
                }
                Err(e) => self.msg = e,
            }
        }
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        ui.label("Work out a packet protocol: bursts, demodulator, baud rate, line code, sync, bytes, CRC search, fields.");
        clip_line(ui, &self.sh);
        ui.horizontal(|ui| {
            if self.job.is_some() {
                ui.spinner();
            } else if ui.button("Analyse the clip").clicked()
                && let Some(c) = take_clip(&self.sh, &mut self.msg)
            {
                self.msg.clear();
                self.job = Some(Job::spawn("protolab", move || {
                    protolab::pipeline::analyse(
                        &c.samples,
                        c.rate,
                        &protolab::pipeline::AnalyseOptions::default(),
                    )
                }));
            }
        });
        if !self.msg.is_empty() {
            ui.label(&self.msg);
        }
        let Some(r) = &self.res else { return };
        ui.label(format!(
            "{} bursts, {} packets. {}",
            r.bursts.len(),
            r.packets_found,
            r.note
        ));
        if r.candidates.is_empty() {
            return;
        }
        egui::ComboBox::from_id_salt("pl_pick")
            .selected_text(format!("Candidate {}", self.pick + 1))
            .show_ui(ui, |ui| {
                for (i, c) in r.candidates.iter().enumerate() {
                    ui.selectable_value(
                        &mut self.pick,
                        i,
                        format!(
                            "{}: {:?} {:?} {:.0} Bd, score {:.0}",
                            i + 1,
                            c.demod,
                            c.coding,
                            c.baud,
                            c.score
                        ),
                    );
                }
            });
        let Some(c) = r.candidates.get(self.pick) else {
            return;
        };
        ui.label(format!(
            "Sync {:?}, CRC {}",
            c.sync,
            c.crc
                .first()
                .map(|h| h.name.clone())
                .unwrap_or_else(|| "not found".into())
        ));
        ui.horizontal(|ui| {
            if ui.button("Save protocol JSON...").clicked() {
                self.msg = save_text(
                    "protocol",
                    "json",
                    &protolab::protocol_json(c, &r.fields, "unknown", 0.0),
                );
            }
            if ui.button("Save rtl_433 flex spec...").clicked() {
                self.msg = save_text("rtl433", "conf", &protolab::rtl433_spec(c, "unknown"));
            }
        });
        egui::ScrollArea::vertical().max_height(260.0).show(ui, |ui| {
            ui.monospace(protolab::packet_text(c));
        });
    }
}

// ------------------------------------------------------------------ reception doctor

struct DoctorPanel {
    sh: SharedRc,
    job: Option<Job<doctor::Report>>,
    res: Option<doctor::Report>,
    msg: String,
}

impl Panel for DoctorPanel {
    fn id(&self) -> &'static str {
        "tools_doctor"
    }
    fn title(&self) -> &str {
        "Reception doctor"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Tools
    }
    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        if let Some(j) = &mut self.job
            && let Some(r) = j.poll()
        {
            self.job = None;
            match r {
                Ok(a) => self.res = Some(a),
                Err(e) => self.msg = e,
            }
        }
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        ui.label("Why does it not decode? Capture the source (full band) first, with the mode selected.");
        clip_line(ui, &self.sh);
        if self.job.is_some() {
            ui.spinner();
        } else if ui.button("Diagnose the clip").clicked()
            && let Some(c) = take_clip(&self.sh, &mut self.msg)
        {
            self.msg.clear();
            let info = onair_modes::registry::info(cx.mode);
            let ctx = Context {
                rate_hz: c.rate,
                mode_bw_hz: info.map(|i| i.bandwidth).unwrap_or(0.0),
                mode_offset_hz: cx.offset,
                live: cx.snapshot.running,
                locked: cx.snapshot.status.locked,
                delivered_pct: -1.0,
                mode_id: cx.mode.0.to_string(),
                rf_hz: cx.center,
                ..Default::default()
            };
            self.job = Some(Job::spawn("doctor", move || {
                doctor::diagnose(&c.samples, &ctx, None)
            }));
        }
        if !self.msg.is_empty() {
            ui.label(&self.msg);
        }
        let Some(r) = &self.res else { return };
        if !r.valid {
            ui.label("The clip is too short (at least 16 384 samples).");
            return;
        }
        ui.separator();
        for f in &r.findings {
            ui.horizontal(|ui| {
                let col = match f.severity {
                    Severity::Bad => egui::Color32::from_rgb(230, 80, 70),
                    Severity::Warn => egui::Color32::from_rgb(230, 180, 60),
                    Severity::Info => ui.visuals().text_color(),
                };
                ui.label(RichText::new(&f.text).color(col));
                match f.fix {
                    Fix::ApplyOffset => {
                        if ui.button("Fix: retune").clicked() {
                            cx.tune(None, Some(cx.offset + f.value));
                        }
                    }
                    Fix::SwitchMode => {
                        if let Some(d) = onair_modes::registry::lookup(&f.mode_id)
                            && ui.button(format!("Fix: open {}", d.info.name)).clicked()
                        {
                            cx.set_mode(d.info.id);
                        }
                    }
                    Fix::LowerGain | Fix::RaiseGain => {
                        ui.label(format!("(change the gain by {:+.0} dB)", f.value));
                    }
                    _ => {}
                }
            });
        }
        let m = &r.m;
        ui.collapsing("Measurements", |ui| {
            ui.label(format!(
                "RMS {:.1} dBFS, peak {:.2}, clipped {:.3} %, floor {:.1} dBFS/bin, strongest {:.1} dB at {:+.0} Hz ({:.0} Hz wide), DC {:.1} dB, image rejection {:.1} dB",
                m.rms_dbfs, m.peak, m.clip_pct, m.floor_dbfs, m.strongest_over_floor_db, m.strongest_hz, m.strongest_bw_hz, m.dc_over_db, m.image_rej_db
            ));
        });
    }
}

// ------------------------------------------------------------------ self-calibration

#[derive(Default, Serialize, Deserialize)]
struct SelfCalSaved {
    history: String,
    serial: String,
    group: String,
    label: String,
}

struct SelfCalPanel {
    sh: SharedRc,
    refs: Vec<selfcal::RefChannel>,
    group: String,
    pick: usize,
    am_khz: f64,
    serial: String,
    tcxo: Tcxo,
    store: selfcal::Store,
    avg: PpmAverager,
    job: Option<Job<Estimate>>,
    last: Option<Estimate>,
    msg: String,
}

impl SelfCalPanel {
    fn new(sh: SharedRc) -> SelfCalPanel {
        let mut refs = selfcal::all_references();
        refs.push(selfcal::am_carrier(0.0));
        SelfCalPanel {
            sh,
            refs,
            group: "FM".into(),
            pick: 0,
            am_khz: 1000.0,
            serial: "radio".into(),
            tcxo: Tcxo::Unknown,
            store: Default::default(),
            avg: Default::default(),
            job: None,
            last: None,
            msg: String::new(),
        }
    }
    fn chosen(&self) -> Option<selfcal::RefChannel> {
        if self.group == "AM" {
            return Some(selfcal::am_carrier(self.am_khz * 1e3));
        }
        self.refs
            .iter()
            .filter(|r| r.group == self.group)
            .nth(self.pick)
            .cloned()
    }
}

impl Panel for SelfCalPanel {
    fn id(&self) -> &'static str {
        "tools_selfcal"
    }
    fn title(&self) -> &str {
        "Frequency calibration"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Tools
    }
    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        if let Some(j) = &mut self.job
            && let Some(r) = j.poll()
        {
            self.job = None;
            match r {
                Ok(e) => {
                    if e.valid {
                        self.avg.add(e.ppm, e.sigma_ppm);
                    } else {
                        self.msg = "No steady reference was found in the clip. Tune so that the reference is inside the capture, and capture at least 2 s.".into();
                    }
                    self.last = Some(e);
                }
                Err(e) => self.msg = e,
            }
        }
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        ui.label("Measures the clock error (ppm) of the radio against a reference of known frequency in a source capture.");
        clip_line(ui, &self.sh);
        let groups = ["FM", "ATSC", "DVB-T", "DAB", "GSM", "Time", "AM"];
        ui.horizontal(|ui| {
            egui::ComboBox::from_id_salt("sc_group")
                .selected_text(self.group.clone())
                .show_ui(ui, |ui| {
                    for g in groups {
                        if ui.selectable_label(self.group == g, g).clicked() {
                            self.group = g.into();
                            self.pick = 0;
                        }
                    }
                });
            if self.group == "AM" {
                ui.label("kHz:");
                ui.add(egui::DragValue::new(&mut self.am_khz).range(100.0..=30_000.0));
            } else {
                let list: Vec<String> = self
                    .refs
                    .iter()
                    .filter(|r| r.group == self.group)
                    .map(|r| r.label.clone())
                    .collect();
                egui::ComboBox::from_id_salt("sc_ref")
                    .selected_text(list.get(self.pick).cloned().unwrap_or_default())
                    .height(300.0)
                    .show_ui(ui, |ui| {
                        for (i, l) in list.iter().enumerate() {
                            ui.selectable_value(&mut self.pick, i, l);
                        }
                    });
            }
        });
        let chosen = self.chosen();
        if let Some(r) = &chosen {
            ui.label(format!("{:.6} MHz. {}", r.nominal_hz / 1e6, r.note));
            if matches!(r.kind, RefKind::DecoderOffset | RefKind::GsmFcch) {
                ui.label("This reference needs the offset that its decoder measures; it cannot be measured on a clip here.");
            }
        }
        ui.horizontal(|ui| {
            ui.label("Radio serial:");
            ui.text_edit_singleline(&mut self.serial);
            egui::ComboBox::from_id_salt("sc_tcxo")
                .selected_text(match self.tcxo {
                    Tcxo::Unknown => "TCXO: unknown",
                    Tcxo::No => "No TCXO",
                    Tcxo::Yes => "TCXO",
                })
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut self.tcxo, Tcxo::Unknown, "TCXO: unknown");
                    ui.selectable_value(&mut self.tcxo, Tcxo::No, "No TCXO");
                    ui.selectable_value(&mut self.tcxo, Tcxo::Yes, "TCXO");
                });
        });
        ui.horizontal(|ui| {
            let measurable = chosen
                .as_ref()
                .is_some_and(|r| matches!(r.kind, RefKind::FmPilot | RefKind::Carrier));
            if self.job.is_some() {
                ui.spinner();
            } else if ui
                .add_enabled(measurable, egui::Button::new("Measure the clip"))
                .clicked()
                && let Some(c) = take_clip(&self.sh, &mut self.msg)
                && let Some(r) = chosen.clone()
            {
                self.msg.clear();
                let kind = if r.kind == RefKind::FmPilot {
                    LiveKind::FmStation
                } else {
                    LiveKind::Carrier
                };
                self.job = Some(Job::spawn("selfcal", move || {
                    selfcal::measure_clip(&c.samples, c.rate, c.center, kind, r.nominal_hz)
                }));
            }
            if ui.button("Reset the mean").clicked() {
                self.avg.reset();
            }
        });
        if !self.msg.is_empty() {
            ui.label(&self.msg);
        }
        if let Some(e) = &self.last
            && e.valid
        {
            ui.label(format!(
                "Last: {:+.3} ppm (+-{:.3}), SNR {:.0} dB, {:.1} s",
                e.ppm, e.sigma_ppm, e.snr_db, e.seconds
            ));
        }
        if self.avg.count() > 0 {
            let sub = chosen.as_ref().is_some_and(|r| r.sub_carrier);
            let s = selfcal::check_ppm(self.avg.mean(), self.tcxo, sub, self.avg.ci95());
            ui.label(
                RichText::new(format!(
                    "Mean of {}: {:+.3} ppm, 95 % +-{:.3} ppm",
                    self.avg.count(),
                    self.avg.mean(),
                    self.avg.ci95()
                ))
                .strong(),
            );
            for n in &s.notes {
                ui.label(n);
            }
            if s.accepted && ui.button("Keep in the history").clicked() {
                self.store.add(selfcal::Entry {
                    serial: self.serial.clone(),
                    utc: std::time::SystemTime::now()
                        .duration_since(std::time::UNIX_EPOCH)
                        .map(|d| d.as_secs_f64())
                        .unwrap_or(0.0),
                    ppm: self.avg.mean(),
                    sigma_ppm: self.avg.sigma(),
                    temp_c: -999.0,
                    source: chosen.map(|r| r.label).unwrap_or_default(),
                });
            }
        }
        if let Some(v) = self.store.value(&self.serial) {
            ui.label(format!(
                "Value to put in the ppm setting of '{}': {:+.2}",
                self.serial, v
            ));
            if let Some(d) = self.store.drift(&self.serial, 3600.0) {
                ui.label(format!("Drift: {d:+.3} ppm per minute"));
            }
        }
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&SelfCalSaved {
            history: self.store.to_text(),
            serial: self.serial.clone(),
            group: self.group.clone(),
            label: self
                .chosen()
                .map(|r| r.label)
                .unwrap_or_default(),
        })
        .ok()
    }
    fn load(&mut self, saved: &str) {
        if let Ok(s) = serde_json::from_str::<SelfCalSaved>(saved) {
            self.store = selfcal::Store::from_text(&s.history);
            self.serial = s.serial;
            if !s.group.is_empty() {
                self.group = s.group;
            }
            self.pick = self
                .refs
                .iter()
                .filter(|r| r.group == self.group)
                .position(|r| r.label == s.label)
                .unwrap_or(0);
        }
    }
}

// ------------------------------------------------------------------ RFI hunter

struct RfiPanel {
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

fn now_sec() -> f64 {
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
            ui.add(egui::DragValue::new(&mut self.interval).range(0.1..=60.0).speed(0.1));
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
                }
                if ui.button("Accept what is there now").clicked() {
                    self.monitor.accept();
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
            egui::ScrollArea::vertical().max_height(200.0).show(ui, |ui| {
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
            ui.horizontal(|ui| {
                if ui.button("Here is quiet").clicked() {
                    self.walk.set_reference_now();
                }
                if ui.button("Ignore the signals now").clicked() {
                    self.walk.ignore_now();
                }
                if ui.button("Clear").clicked() {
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
struct BearingPanel {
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
                ui.add(egui::DragValue::new(&mut l.lat).range(-90.0..=90.0).speed(0.001).max_decimals(6));
                ui.add(egui::DragValue::new(&mut l.lon).range(-180.0..=180.0).speed(0.001).max_decimals(6));
                ui.add(egui::DragValue::new(&mut l.bearing_deg).range(0.0..=360.0).speed(0.5));
                ui.add(egui::DragValue::new(&mut l.sigma_deg).range(0.1..=45.0).speed(0.1));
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
            ui.label("One line: range km");
            ui.add(egui::DragValue::new(&mut self.range_km).range(0.1..=5000.0));
            ui.label("+-");
            ui.add(egui::DragValue::new(&mut self.range_sigma_km).range(0.01..=5000.0));
        });
        if let Some(f) = &self.fix {
            if f.ok {
                ui.label(
                    RichText::new(format!("{:.5}, {:.5}", f.lat, f.lon)).strong(),
                );
                ui.label(format!(
                    "95 %: {:.0} x {:.0} m at {:.0} deg, CEP50 {:.0} m, rms residual {:.1} deg, {} lines used",
                    f.e95.semi_major_m,
                    f.e95.semi_minor_m,
                    f.e95.orientation_deg,
                    f.cep50_m,
                    f.rms_residual_deg,
                    f.inliers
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
