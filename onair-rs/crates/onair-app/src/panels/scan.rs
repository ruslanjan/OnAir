// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The panels of the platform package `scan` (onair-scan); see
//! `docs/PLATFORM_PLAN.md`. Only that package edits this file.
//!
//! - `scan_scanner`: scan lists, squelch, dwell, hang, lockouts, hit log.
//! - `scan_sweep`: wide sweeps with a trace and a signal log.
//! - `scan_scheduler`: timed jobs that tune the radio.
//! - `scan_watchlists`: aircraft, ships, APRS stations, frequencies, words.
//! - `scan_rules`: automation rules ("when this decode comes, do that").
//! - `scan_triggers`: decode triggers and the clips that they plan.
//!
//! The taps run on the engine thread and the rule and scheduler threads
//! run on their own. The panels only read their status and send commands
//! through bounded queues, so nothing here waits.

use super::{EngineHost, Panel, PanelCtx, PanelGroup};
use egui::Ui;
use egui_plot::{Line, Plot, PlotPoints};
use onair_core::{Decode, ModeId};
use onair_engine::Command;
use onair_scan::automation::{self, AutoCmd, AutoRunner, EngineSettings, Rule as AutoRule};
use onair_scan::event::Event;
use onair_scan::hitlog::{HitLogFile, HitRecord, HitWriter};
use onair_scan::lists::ScanList;
use onair_scan::lockout::{LockKind, LockoutBook};
use onair_scan::scanner::{ScanCmd, ScanEvent, ScanHandle, ScanSettings, ScannerTap};
use onair_scan::sched::{self, HostRequest, Job, RadioState, SchedCmd, SchedRunner, Schedule, Scheduler};
use onair_scan::sweep::{self, SweepCmd, SweepConfig, SweepEvent, SweepHandle, SweepTap};
use onair_scan::trigger::{self, Compiled, Planner};
use onair_scan::util::wall_now;
use onair_scan::watchlist::{self, Kind as WatchKind, List as WatchList, Watcher};
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;

/// The panels of this package, in menu order.
pub fn panels() -> Vec<Box<dyn Panel>> {
    vec![
        Box::new(ScannerPanel::default()),
        Box::new(SweepPanel::default()),
        Box::new(SchedulerPanel::default()),
        Box::new(WatchPanel::default()),
        Box::new(RulesPanel::default()),
        Box::new(TriggerPanel::default()),
    ]
}

/// The most rows that a panel keeps in its own log.
const MAX_ROWS: usize = 500;

fn push_row<T>(v: &mut VecDeque<T>, x: T) {
    if v.len() >= MAX_ROWS {
        v.pop_front();
    }
    v.push_back(x);
}

fn mhz(hz: f64) -> String {
    format!("{:.5} MHz", hz / 1e6)
}

/// Seconds since the Unix epoch as "HH:MM:SS" UTC.
fn clock(t: f64) -> String {
    let s = (t.max(0.0) as i64) % 86_400;
    format!("{:02}:{:02}:{:02}", s / 3600, s / 60 % 60, s % 60)
}

/// The events of this frame's decodes, at the frequency the radio is on.
fn decode_events(cx: &PanelCtx<'_>) -> Vec<Event> {
    let f = cx.center + cx.offset;
    cx.new_decodes.iter().take(256).map(|d: &Decode| Event::from_decode(d, f)).collect()
}

// =============================================================================================== scanner

#[derive(Serialize, Deserialize)]
#[serde(default)]
struct ScannerSaved {
    list_csv: String,
    settings: ScanSettings,
    lockouts: LockoutBook,
    /// Empty: no hit log file.
    hit_log: String,
}

impl Default for ScannerSaved {
    fn default() -> Self {
        ScannerSaved {
            list_csv: "freq_mhz,mode,name,step_khz\n# 446.00625,nfm,PMR 1\n# 446.0-446.2,nfm,PMR band,12.5\n".into(),
            settings: ScanSettings::default(),
            lockouts: LockoutBook::default(),
            hit_log: String::new(),
        }
    }
}

#[derive(Default)]
struct ScannerPanel {
    saved: ScannerSaved,
    handle: Option<ScanHandle>,
    writer: Option<(String, HitWriter)>,
    hits: VecDeque<HitRecord>,
    log: VecDeque<String>,
    note: String,
    lock_s: f64,
}

impl ScannerPanel {
    fn send(&mut self, c: ScanCmd) {
        match &self.handle {
            Some(h) => {
                if !h.send(c) {
                    self.note = "The scanner is busy: try again.".into();
                }
            }
            None => self.note = "Start the engine first.".into(),
        }
    }

    fn start(&mut self) {
        let (list, bad) = ScanList::from_csv("list", &self.saved.list_csv);
        let (channels, cut) = list.channels();
        if channels.is_empty() {
            self.note = "The list has no channels.".into();
            return;
        }
        self.note = format!(
            "{} channels{}{}",
            channels.len(),
            if bad > 0 { format!(", {bad} bad lines skipped") } else { String::new() },
            if cut { ", the list was cut" } else { "" }
        );
        let settings = self.saved.settings.checked();
        self.send(ScanCmd::Start { channels, settings });
    }

    fn writer(&mut self) -> Option<&HitWriter> {
        let path = self.saved.hit_log.trim().to_owned();
        if path.is_empty() {
            self.writer = None;
            return None;
        }
        if self.writer.as_ref().is_none_or(|(p, _)| *p != path) {
            self.writer = Some((path.clone(), HitWriter::spawn(HitLogFile::new(path))));
        }
        self.writer.as_ref().map(|(_, w)| w)
    }
}

impl Panel for ScannerPanel {
    fn id(&self) -> &'static str {
        "scan_scanner"
    }
    fn title(&self) -> &str {
        "Scanner"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Scan
    }
    fn attach(&mut self, engine: &mut EngineHost<'_>) {
        let (tap, h) = ScannerTap::new();
        if engine.add_tap(Box::new(tap)).is_some() {
            let _ = h.send(ScanCmd::LoadLockouts(self.saved.lockouts.clone()));
            self.handle = Some(h);
        }
    }
    fn tick(&mut self, _cx: &mut PanelCtx<'_>) {
        let Some(h) = &self.handle else { return };
        let events = h.take_events(256);
        if !events.is_empty() {
            self.saved.lockouts = h.lockouts();
        }
        for e in events {
            match e {
                ScanEvent::Opened { freq_hz, snr_db } => push_row(&mut self.log, format!("{} open on {} ({snr_db:.1} dB)", clock(wall_now()), mhz(freq_hz))),
                ScanEvent::Hit(r) => {
                    if let Some(w) = self.writer() {
                        w.write(r.clone());
                    }
                    push_row(&mut self.hits, r);
                }
                ScanEvent::AutoLocked(f) => push_row(&mut self.log, format!("{} locked out {} (no proof)", clock(wall_now()), mhz(f as f64))),
                ScanEvent::Pass(n) => push_row(&mut self.log, format!("{} pass {n} done", clock(wall_now()))),
            }
        }
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        let st = self.handle.as_ref().map(|h| h.status()).unwrap_or_default();
        ui.horizontal(|ui| {
            if !st.running {
                if ui.button("Start").clicked() {
                    self.start();
                }
            } else if ui.button("Stop").clicked() {
                self.send(ScanCmd::Stop);
            }
            if st.held {
                if ui.button("Resume").clicked() {
                    self.send(ScanCmd::Resume);
                }
            } else if ui.add_enabled(st.running, egui::Button::new("Hold")).clicked() {
                self.send(ScanCmd::Hold);
            }
            if ui.add_enabled(st.running, egui::Button::new("Skip")).clicked() {
                self.send(ScanCmd::Skip);
            }
            let ch = st.channel.as_ref().map(|c| c.key());
            if ui.add_enabled(ch.is_some(), egui::Button::new("Lock out")).clicked()
                && let Some(f) = ch
            {
                self.send(ScanCmd::Lock { freq_hz: f, kind: LockKind::Perm, seconds: 0.0 });
            }
            ui.add(egui::DragValue::new(&mut self.lock_s).range(0.0..=86_400.0).suffix(" s"));
            if ui.add_enabled(ch.is_some() && self.lock_s > 0.0, egui::Button::new("Lock for a time")).clicked()
                && let Some(f) = ch
            {
                self.send(ScanCmd::Lock { freq_hz: f, kind: LockKind::Timed, seconds: self.lock_s });
            }
        });
        ui.label(format!(
            "{} {}/{} {} level {:.1} dB, floor {:.1} dB, SNR {:.1} dB, passes {}, hits {}",
            st.phase.name(),
            st.index + usize::from(st.total > 0),
            st.total,
            st.channel.as_ref().map(|c| format!("{} {} {}", mhz(c.freq_hz), c.mode, c.name)).unwrap_or_default(),
            st.level_db,
            st.floor_db,
            st.snr_db,
            st.passes,
            st.hits
        ));
        if !st.note.is_empty() {
            ui.label(&st.note);
        }
        if !self.note.is_empty() {
            ui.label(&self.note);
        }
        egui::CollapsingHeader::new("Settings").show(ui, |ui| {
            let s = &mut self.saved.settings;
            let mut changed = false;
            egui::Grid::new("scan_settings").num_columns(2).show(ui, |ui| {
                let mut row = |ui: &mut Ui, label: &str, v: &mut f64, lo: f64, hi: f64, suffix: &str| {
                    ui.label(label);
                    changed |= ui.add(egui::DragValue::new(v).range(lo..=hi).speed(0.05).suffix(suffix)).changed();
                    ui.end_row();
                };
                row(ui, "Squelch above the floor", &mut s.squelch_db, 0.0, 60.0, " dB");
                row(ui, "Dwell", &mut s.dwell_s, 0.02, 30.0, " s");
                row(ui, "Hang", &mut s.hang_s, 0.0, 60.0, " s");
                row(ui, "Settle", &mut s.settle_s, 0.0, 5.0, " s");
                row(ui, "Longest hold (0: no limit)", &mut s.max_hold_s, 0.0, 3600.0, " s");
                row(ui, "Channel width", &mut s.bandwidth_hz, 500.0, 500_000.0, " Hz");
                row(ui, "Priority visit every (0: off)", &mut s.priority_every_s, 0.0, 60.0, " s");
            });
            changed |= ui.checkbox(&mut s.auto_lockout, "Lock out a channel that opens three times with no proof").changed();
            changed |= ui.checkbox(&mut s.stop_on_hit, "Stay on a hit until Resume").changed();
            if changed && st.running {
                let c = self.saved.settings.checked();
                self.send(ScanCmd::Settings(c));
            }
        });
        egui::CollapsingHeader::new("Frequency list (CSV)").show(ui, |ui| {
            ui.label("freq_mhz,mode,name  or  lo_mhz-hi_mhz,mode,name,step_khz");
            egui::ScrollArea::vertical().id_salt("scan_list").max_height(160.0).show(ui, |ui| {
                ui.add(egui::TextEdit::multiline(&mut self.saved.list_csv).code_editor().desired_width(f32::INFINITY));
            });
        });
        egui::CollapsingHeader::new(format!("Lockouts ({})", st.locks.len())).show(ui, |ui| {
            if ui.button("Clear all").clicked() {
                self.send(ScanCmd::ClearLockouts);
            }
            let mut unlock = None;
            egui::ScrollArea::vertical().id_salt("scan_locks").max_height(140.0).show(ui, |ui| {
                for l in &st.locks {
                    ui.horizontal(|ui| {
                        let left = if l.seconds_left.is_finite() { format!("{:.0} s left", l.seconds_left) } else { "permanent".into() };
                        ui.label(format!("{} {:?} {left}", mhz(l.freq_hz as f64), l.kind));
                        if ui.small_button("Unlock").clicked() {
                            unlock = Some(l.freq_hz);
                        }
                    });
                }
            });
            if let Some(f) = unlock {
                self.send(ScanCmd::Unlock(f));
            }
        });
        egui::CollapsingHeader::new(format!("Hits ({})", self.hits.len())).default_open(true).show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label("Hit log file (empty: off):");
                ui.text_edit_singleline(&mut self.saved.hit_log);
            });
            if let Some((_, w)) = &self.writer {
                if let Some(e) = w.error() {
                    ui.colored_label(egui::Color32::LIGHT_RED, e);
                }
                if w.dropped() > 0 {
                    ui.label(format!("{} hits not written (queue full)", w.dropped()));
                }
            }
            ui.horizontal(|ui| {
                if ui.button("Copy as CSV").clicked() {
                    let v: Vec<HitRecord> = self.hits.iter().cloned().collect();
                    ui.ctx().copy_text(onair_scan::hitlog::to_csv(&v));
                }
                if ui.button("Clear").clicked() {
                    self.hits.clear();
                }
            });
            egui::ScrollArea::vertical().id_salt("scan_hits").max_height(200.0).show(ui, |ui| {
                for h in self.hits.iter().rev() {
                    ui.label(format!(
                        "{} {} {} {:.1} s {:.1} dB {}",
                        onair_scan::util::iso_utc_ms(h.at_ms),
                        mhz(h.freq_hz),
                        h.mode,
                        h.duration_ms as f64 / 1000.0,
                        h.level_db,
                        h.proof
                    ));
                }
            });
        });
        egui::CollapsingHeader::new("Log").show(ui, |ui| {
            egui::ScrollArea::vertical().id_salt("scan_log").max_height(140.0).show(ui, |ui| {
                for l in self.log.iter().rev() {
                    ui.label(l);
                }
            });
        });
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.saved).ok()
    }
    fn load(&mut self, saved: &str) {
        if let Ok(s) = serde_json::from_str::<ScannerSaved>(saved) {
            self.saved = s;
        }
    }
}

// =============================================================================================== sweep

#[derive(Default)]
struct SweepPanel {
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
        "Sweep"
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
                push_row(&mut self.new_signals, format!("{} new signal {} ({:.1} dB)", clock(wall_now()), mhz(s.freq_hz), s.snr_db));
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
            ui.add(egui::DragValue::new(&mut start).range(0.01..=10_000.0).speed(0.1).suffix(" MHz"));
            ui.label("To");
            ui.add(egui::DragValue::new(&mut stop).range(0.01..=10_000.0).speed(0.1).suffix(" MHz"));
            ui.end_row();
            ui.label("Bin");
            ui.add(egui::DragValue::new(&mut bin).range(0.01..=1000.0).speed(0.1).suffix(" kHz"));
            ui.label("Threshold");
            ui.add(egui::DragValue::new(&mut self.cfg.threshold_db).range(1.0..=60.0).suffix(" dB"));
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
                ui.label(format!("Floor {:.1} dB, {} signals, {:.1} s", s.floor_overall_db, s.signals.len(), s.elapsed_s));
                if ui.button("Copy sweep as CSV").clicked() {
                    ui.ctx().copy_text(sweep::to_csv(std::slice::from_ref(s.as_ref())));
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
                .map(|(i, &v)| [(s.start_hz + span * i as f64 / n as f64) / 1e6, f64::from(v)])
                .collect();
            let floor: Vec<[f64; 2]> = vec![[s.start_hz / 1e6, f64::from(s.floor_overall_db)], [(s.start_hz + span) / 1e6, f64::from(s.floor_overall_db)]];
            Plot::new("scan_sweep_plot").height(220.0).x_axis_label("MHz").y_axis_label("dB").show(ui, |p| {
                p.line(Line::new("level", PlotPoints::new(pts)));
                p.line(Line::new("floor", PlotPoints::new(floor)));
            });
        }
        egui::CollapsingHeader::new(format!("Signal log ({})", st.signals.len())).show(ui, |ui| {
            egui::ScrollArea::vertical().id_salt("sweep_sig").max_height(180.0).show(ui, |ui| {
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

// =============================================================================================== scheduler

#[derive(Default)]
struct SchedulerPanel {
    jobs: Vec<Job>,
    settings: sched::Settings,
    runner: Option<SchedRunner>,
    messages: VecDeque<String>,
    // the "add a job" form
    name: String,
    freq_mhz: f64,
    mode: String,
    hour: u32,
    minute: u32,
    duration_min: i64,
    cron: String,
    note: String,
}

impl SchedulerPanel {
    fn runner(&mut self) -> &SchedRunner {
        if self.runner.is_none() {
            let s = Scheduler::new(self.jobs.clone(), self.settings.clone());
            self.runner = Some(SchedRunner::spawn(s, None));
        }
        self.runner.as_ref().expect("made above")
    }
    fn push_jobs(&mut self) {
        let j = self.jobs.clone();
        if !self.runner().send(SchedCmd::SetJobs(j)) {
            self.note = "The scheduler is busy: try again.".into();
        }
    }
}

impl Panel for SchedulerPanel {
    fn id(&self) -> &'static str {
        "scan_scheduler"
    }
    fn title(&self) -> &str {
        "Scheduler"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Scan
    }
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        if self.jobs.is_empty() && self.runner.is_none() {
            return;
        }
        let radio = RadioState {
            freq_hz: cx.center + cx.offset,
            mode: cx.mode.as_str().to_owned(),
            gain_db: -1.0,
            running: cx.snapshot.running,
        };
        let r = self.runner();
        r.set_radio(radio);
        for q in r.take_requests() {
            match q {
                HostRequest::Apply(a) => {
                    if !a.mode.is_empty() {
                        cx.set_mode(ModeId::intern(&a.mode));
                    }
                    if a.freq_hz > 0.0 {
                        cx.tune(Some(a.freq_hz), Some(0.0));
                    }
                    if a.gain_db >= 0.0 {
                        cx.send(Command::SetGain(Some(a.gain_db as f32)));
                    }
                }
                HostRequest::Restore(s) => {
                    if !s.mode.is_empty() {
                        cx.set_mode(ModeId::intern(&s.mode));
                    }
                    if s.freq_hz > 0.0 {
                        cx.tune(Some(s.freq_hz), Some(0.0));
                    }
                }
                HostRequest::Warn(w) => push_row(&mut self.messages, format!("{} {w}", clock(wall_now()))),
            }
        }
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        let view = self.runner.as_ref().map(|r| r.view()).unwrap_or_default();
        ui.label(format!("Times are in the zone: {}", self.settings.zone.describe()));
        if let Some((id, end)) = &view.active {
            ui.horizontal(|ui| {
                ui.label(format!("Running: {id}, ends {}", clock(*end as f64)));
                if ui.button("Stop").clicked() {
                    self.runner().send(SchedCmd::StopActive);
                }
            });
        }
        if !view.warning.is_empty() {
            ui.colored_label(egui::Color32::YELLOW, &view.warning);
        }
        egui::CollapsingHeader::new("Add a daily job").show(ui, |ui| {
            egui::Grid::new("sched_add").num_columns(2).show(ui, |ui| {
                ui.label("Name");
                ui.text_edit_singleline(&mut self.name);
                ui.end_row();
                ui.label("Frequency (0: leave)");
                ui.add(egui::DragValue::new(&mut self.freq_mhz).range(0.0..=10_000.0).speed(0.01).suffix(" MHz"));
                ui.end_row();
                ui.label("Mode (empty: leave)");
                ui.text_edit_singleline(&mut self.mode);
                ui.end_row();
                ui.label("Time");
                ui.horizontal(|ui| {
                    ui.add(egui::DragValue::new(&mut self.hour).range(0..=23));
                    ui.label(":");
                    ui.add(egui::DragValue::new(&mut self.minute).range(0..=59));
                });
                ui.end_row();
                ui.label("Or a cron line");
                ui.text_edit_singleline(&mut self.cron);
                ui.end_row();
                ui.label("Duration");
                ui.add(egui::DragValue::new(&mut self.duration_min).range(1..=1440).suffix(" min"));
                ui.end_row();
            });
            if ui.button("Add").clicked() {
                let when = if self.cron.trim().is_empty() {
                    Schedule::Daily { hour: self.hour, minute: self.minute }
                } else {
                    Schedule::Cron { line: self.cron.trim().to_owned() }
                };
                if let Some(p) = when.problem() {
                    self.note = p;
                } else {
                    let mut j = Job {
                        id: sched::new_job_id(&self.jobs),
                        name: if self.name.trim().is_empty() { "Job".into() } else { self.name.trim().into() },
                        when,
                        duration_s: self.duration_min.max(1) * 60,
                        ..Job::default()
                    };
                    j.action.freq_hz = self.freq_mhz * 1e6;
                    j.action.mode = self.mode.trim().to_owned();
                    self.jobs.push(j);
                    self.note.clear();
                    self.push_jobs();
                }
            }
            if !self.note.is_empty() {
                ui.label(&self.note);
            }
        });
        egui::CollapsingHeader::new(format!("Jobs ({})", self.jobs.len())).default_open(true).show(ui, |ui| {
            let mut remove = None;
            let mut toggled = false;
            let mut run = None;
            for (i, j) in self.jobs.iter_mut().enumerate() {
                ui.horizontal(|ui| {
                    toggled |= ui.checkbox(&mut j.enabled, "").changed();
                    ui.label(format!("{}: {}, {} min, {}", j.name, j.when.describe(), j.duration_s / 60, if j.action.freq_hz > 0.0 { mhz(j.action.freq_hz) } else { "no retune".into() }));
                    if ui.small_button("Run now").clicked() {
                        run = Some(j.id.clone());
                    }
                    if ui.small_button("Remove").clicked() {
                        remove = Some(i);
                    }
                });
            }
            if let Some(i) = remove {
                self.jobs.remove(i);
                toggled = true;
            }
            if toggled {
                self.push_jobs();
            }
            if let Some(id) = run {
                self.runner().send(SchedCmd::RunNow(id));
            }
        });
        egui::CollapsingHeader::new("Next runs").show(ui, |ui| {
            for p in view.upcoming.iter().take(30) {
                ui.label(format!("{} {} to {} {}", p.job_id, clock(p.start as f64), clock(p.end as f64), p.note));
            }
        });
        egui::CollapsingHeader::new(format!("History ({})", view.history.len())).show(ui, |ui| {
            if ui.button("Clear").clicked() {
                self.runner().send(SchedCmd::ClearHistory);
            }
            egui::ScrollArea::vertical().id_salt("sched_hist").max_height(180.0).show(ui, |ui| {
                for r in view.history.iter().rev() {
                    ui.label(format!("{} {} {} {}", clock(r.planned as f64), r.job_name, r.result.name(), r.error));
                }
            });
        });
        egui::CollapsingHeader::new("Messages").show(ui, |ui| {
            for m in self.messages.iter().rev() {
                ui.label(m);
            }
        });
    }
    fn save(&self) -> Option<String> {
        Some(sched::to_json(&self.jobs, &self.settings))
    }
    fn load(&mut self, saved: &str) {
        if let Ok((j, s)) = sched::from_json(saved) {
            self.jobs = j;
            self.settings = s;
            if let Some(r) = &self.runner {
                r.send(SchedCmd::SetJobs(self.jobs.clone()));
                r.send(SchedCmd::SetSettings(self.settings.clone()));
            }
        }
    }
}

// =============================================================================================== watchlists

#[derive(Default)]
struct WatchPanel {
    w: Watcher,
    alerts: VecDeque<String>,
    edit_values: Vec<String>,
}

impl Panel for WatchPanel {
    fn id(&self) -> &'static str {
        "scan_watchlists"
    }
    fn title(&self) -> &str {
        "Watchlists"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Scan
    }
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        if self.w.lists.is_empty() || cx.new_decodes.is_empty() {
            return;
        }
        let now = wall_now();
        for ev in decode_events(cx) {
            for a in self.w.process(&ev, now) {
                let mut line = format!("{} {}: {}", clock(now), a.title, a.body);
                if !a.hit.delivered {
                    line += &format!(" (not sent: {})", a.hit.why);
                } else if !a.requests.is_empty() {
                    line += " (push sending is not in this build: see the net package)";
                }
                for e in &a.errors {
                    line += &format!(" [{e}]");
                }
                push_row(&mut self.alerts, line);
            }
        }
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        ui.checkbox(&mut self.w.settings.enabled, "Alerts on");
        ui.horizontal(|ui| {
            ui.label("Same thing again after");
            ui.add(egui::DragValue::new(&mut self.w.settings.cooldown_s).range(0.0..=86_400.0).suffix(" s"));
            ui.label("At most per hour (0: no limit)");
            ui.add(egui::DragValue::new(&mut self.w.settings.max_per_hour).range(0..=10_000));
        });
        if self.edit_values.len() != self.w.lists.len() {
            self.edit_values = self.w.lists.iter().map(|l| watchlist::join_values(&l.values)).collect();
        }
        let mut remove = None;
        for (i, l) in self.w.lists.iter_mut().enumerate() {
            ui.separator();
            ui.horizontal(|ui| {
                ui.checkbox(&mut l.enabled, "");
                ui.text_edit_singleline(&mut l.name);
                egui::ComboBox::from_id_salt(("watch_kind", i)).selected_text(l.kind.name()).show_ui(ui, |ui| {
                    for k in WatchKind::ALL {
                        ui.selectable_value(&mut l.kind, k, k.name());
                    }
                });
                if ui.small_button("Remove").clicked() {
                    remove = Some(i);
                }
            });
            ui.label("Values (one per line or comma separated; a trailing * is a prefix):");
            if ui.add(egui::TextEdit::multiline(&mut self.edit_values[i]).desired_rows(2).desired_width(f32::INFINITY)).changed() {
                l.values = watchlist::split_values(&self.edit_values[i]);
            }
        }
        if let Some(i) = remove {
            self.w.lists.remove(i);
            self.edit_values.remove(i);
        }
        if ui.button("Add a list").clicked() {
            self.w.lists.push(WatchList { id: format!("list{}", self.w.lists.len() + 1), ..WatchList::default() });
        }
        ui.separator();
        ui.label(format!("Alerts ({} sent)", self.w.alerts_sent()));
        egui::ScrollArea::vertical().id_salt("watch_alerts").max_height(200.0).show(ui, |ui| {
            for a in self.alerts.iter().rev() {
                ui.label(a);
            }
        });
    }
    fn save(&self) -> Option<String> {
        Some(watchlist::to_json(&self.w.lists, &self.w.settings))
    }
    fn load(&mut self, saved: &str) {
        if let Ok((l, s)) = watchlist::from_json(saved) {
            self.w = Watcher::new(l, s);
            self.edit_values.clear();
        }
    }
}

// =============================================================================================== rules

#[derive(Default, Serialize, Deserialize)]
#[serde(default)]
struct RulesSaved {
    rules: Vec<AutoRule>,
    settings: EngineSettings,
}

#[derive(Default)]
struct RulesPanel {
    saved: RulesSaved,
    runner: Option<AutoRunner>,
    text: String,
    note: String,
    notices: VecDeque<String>,
}

impl RulesPanel {
    fn runner(&mut self) -> &AutoRunner {
        if self.runner.is_none() {
            let r = AutoRunner::spawn();
            r.send(AutoCmd::Settings(self.saved.settings.clone()));
            r.send(AutoCmd::Rules(self.saved.rules.clone()));
            self.runner = Some(r);
        }
        self.runner.as_ref().expect("made above")
    }
}

impl Panel for RulesPanel {
    fn id(&self) -> &'static str {
        "scan_rules"
    }
    fn title(&self) -> &str {
        "Automation rules"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Scan
    }
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        if self.saved.rules.is_empty() && self.runner.is_none() {
            return;
        }
        let events = decode_events(cx);
        let r = self.runner();
        for e in events {
            r.submit(e);
        }
        for q in r.take_requests() {
            match q.kind.as_str() {
                "tune" => {
                    let f = q.p.get("freq_mhz").and_then(|s| s.trim().parse::<f64>().ok());
                    if let Some(m) = q.p.get("mode").filter(|m| !m.is_empty()) {
                        cx.set_mode(ModeId::intern(m));
                    }
                    if let Some(f) = f.filter(|f| *f > 0.0) {
                        cx.tune(Some(f * 1e6), Some(0.0));
                    }
                }
                "webhook" => push_row(&mut self.notices, format!("{} webhook built, not sent (sending comes with the net package)", clock(wall_now()))),
                k => {
                    let t = q.p.get("title").cloned().unwrap_or_default();
                    let b = q.p.get("body").cloned().unwrap_or_default();
                    push_row(&mut self.notices, format!("{} {k}: {t} {b}", clock(wall_now())));
                }
            }
        }
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        ui.label("The rules as JSON (a list). The 'run' action is not available.");
        if self.text.is_empty() {
            self.text = serde_json::to_string_pretty(&self.saved.rules).unwrap_or_default();
        }
        egui::ScrollArea::vertical().id_salt("rules_text").max_height(220.0).show(ui, |ui| {
            ui.add(egui::TextEdit::multiline(&mut self.text).code_editor().desired_width(f32::INFINITY));
        });
        ui.horizontal(|ui| {
            if ui.button("Apply").clicked() {
                match serde_json::from_str::<Vec<AutoRule>>(&self.text) {
                    Err(e) => self.note = format!("bad JSON: {e}"),
                    Ok(mut rules) => {
                        let mut problems = Vec::new();
                        for r in &mut rules {
                            if r.id.is_empty() {
                                r.id = automation::make_id(&r.name);
                            }
                            if let Some(p) = automation::validate_rule(r) {
                                problems.push(format!("{}: {p}", r.name));
                            }
                        }
                        if problems.is_empty() {
                            self.saved.rules = rules;
                            let rr = self.saved.rules.clone();
                            self.runner().send(AutoCmd::Rules(rr));
                            self.note = "Applied.".into();
                        } else {
                            self.note = problems.join("; ");
                        }
                    }
                }
            }
            if ui.button("Add an example").clicked() {
                let mut v: Vec<AutoRule> = serde_json::from_str(&self.text).unwrap_or_default();
                v.push(AutoRule {
                    name: "Emergency squawk".into(),
                    trigger: "adsb.*".into(),
                    when: "squawk == \"7700\"".into(),
                    actions: vec![automation::ActionSpec::new("notify", &[("title", "Squawk 7700"), ("body", "{{callsign}} {{hex}}")])],
                    ..AutoRule::default()
                });
                self.text = serde_json::to_string_pretty(&v).unwrap_or_default();
            }
        });
        if !self.note.is_empty() {
            ui.label(&self.note);
        }
        if let Some(r) = &self.runner {
            let (firings, stats) = r.firings();
            egui::CollapsingHeader::new("Rule counters").show(ui, |ui| {
                for (id, s, err) in &stats {
                    ui.label(format!("{id}: matched {}, fired {}, held back {}, errors {} {err}", s.matched, s.fired, s.suppressed, s.errors));
                }
                if r.dropped() > 0 {
                    ui.label(format!("{} events dropped (queue full)", r.dropped()));
                }
            });
            egui::CollapsingHeader::new(format!("Firings ({})", firings.len())).default_open(true).show(ui, |ui| {
                egui::ScrollArea::vertical().id_salt("rules_fire").max_height(160.0).show(ui, |ui| {
                    for f in firings.iter().rev() {
                        ui.label(format!("{} {} {} {} {}", clock(f.time), f.rule, f.event_type, f.summary, f.actions.join(", ")));
                    }
                });
            });
        }
        egui::CollapsingHeader::new("Notices").show(ui, |ui| {
            for n in self.notices.iter().rev() {
                ui.label(n);
            }
        });
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.saved).ok()
    }
    fn load(&mut self, saved: &str) {
        if let Ok(s) = serde_json::from_str::<RulesSaved>(saved) {
            self.saved = s;
            self.text.clear();
            if let Some(r) = &self.runner {
                r.send(AutoCmd::Rules(self.saved.rules.clone()));
            }
        }
    }
}

// =============================================================================================== triggers

#[derive(Default, Serialize, Deserialize)]
#[serde(default)]
struct TriggerSaved {
    rules: Vec<trigger::Rule>,
    settings: trigger::Settings,
}

#[derive(Default)]
struct TriggerPanel {
    saved: TriggerSaved,
    compiled: Vec<Compiled>,
    planner: Planner,
    matches: VecDeque<String>,
    clips: VecDeque<String>,
}

impl TriggerPanel {
    fn compile(&mut self) {
        self.compiled = self.saved.rules.iter().filter(|r| r.enabled).cloned().map(Compiled::new).collect();
        self.planner.settings = self.saved.settings.clone();
    }
}

impl Panel for TriggerPanel {
    fn id(&self) -> &'static str {
        "scan_triggers"
    }
    fn title(&self) -> &str {
        "Decode triggers"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Scan
    }
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        if self.compiled.len() != self.saved.rules.iter().filter(|r| r.enabled).count() {
            self.compile();
        }
        let now = wall_now();
        if !self.compiled.is_empty() {
            for ev in decode_events(cx) {
                for c in &self.compiled {
                    if let Some(text) = c.matches(&ev) {
                        let name = c.rule.name.clone();
                        push_row(&mut self.matches, format!("{} {name}: {text}", clock(now)));
                        self.planner.on_match(now, &name, &text, &ev.mode, ev.freq_hz);
                    }
                }
            }
        }
        for c in self.planner.poll(now) {
            push_row(
                &mut self.clips,
                format!("clip {} to {} ({} matches): not recorded, the IQ recorder comes with the audio package", clock(c.start), clock(c.end), c.matches.len()),
            );
        }
    }
    fn ui(&mut self, ui: &mut Ui, _cx: &mut PanelCtx<'_>) {
        let mut changed = false;
        let mut remove = None;
        for (i, r) in self.saved.rules.iter_mut().enumerate() {
            ui.horizontal(|ui| {
                changed |= ui.checkbox(&mut r.enabled, "").changed();
                changed |= ui.add(egui::TextEdit::singleline(&mut r.name).desired_width(100.0)).changed();
                egui::ComboBox::from_id_salt(("trig_kind", i)).selected_text(r.kind.name()).show_ui(ui, |ui| {
                    for k in trigger::Kind::ALL {
                        changed |= ui.selectable_value(&mut r.kind, k, k.name()).changed();
                    }
                });
                ui.label("mode");
                changed |= ui.add(egui::TextEdit::singleline(&mut r.mode).desired_width(60.0)).changed();
                ui.label("pattern");
                changed |= ui.add(egui::TextEdit::singleline(&mut r.pattern).desired_width(160.0)).changed();
                if let Some(p) = trigger::rule_problem(r) {
                    ui.colored_label(egui::Color32::LIGHT_RED, p);
                }
                if ui.small_button("Remove").clicked() {
                    remove = Some(i);
                }
            });
        }
        if let Some(i) = remove {
            self.saved.rules.remove(i);
            changed = true;
        }
        if ui.button("Add a trigger").clicked() {
            self.saved.rules.push(trigger::Rule { id: format!("t{}", self.saved.rules.len() + 1), ..trigger::Rule::default() });
            changed = true;
        }
        ui.horizontal(|ui| {
            ui.label("Before");
            changed |= ui.add(egui::DragValue::new(&mut self.saved.settings.pre_s).range(0.0..=600.0).suffix(" s")).changed();
            ui.label("After");
            changed |= ui.add(egui::DragValue::new(&mut self.saved.settings.post_s).range(0.0..=600.0).suffix(" s")).changed();
        });
        if changed {
            self.compile();
        }
        egui::CollapsingHeader::new(format!("Matches ({})", self.matches.len())).default_open(true).show(ui, |ui| {
            egui::ScrollArea::vertical().id_salt("trig_m").max_height(160.0).show(ui, |ui| {
                for m in self.matches.iter().rev() {
                    ui.label(m);
                }
            });
        });
        egui::CollapsingHeader::new("Planned clips").show(ui, |ui| {
            for c in self.clips.iter().rev() {
                ui.label(c);
            }
        });
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.saved).ok()
    }
    fn load(&mut self, saved: &str) {
        if let Ok(s) = serde_json::from_str::<TriggerSaved>(saved) {
            self.saved = s;
            self.compile();
        }
    }
}
