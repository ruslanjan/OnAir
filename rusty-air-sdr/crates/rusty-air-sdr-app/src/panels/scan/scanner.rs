// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `scan_scanner`: the Hunt tab: the hunt over ranges and a channel list
//! (squelch, dwell, hang, lockouts, hit log), with "Look for", the proof
//! filter, the Catch card, the Found list and the numbers of the hunt
//! (`hunt_ui`).

use super::*;
use egui::{Color32, RichText};

#[path = "hunt_rec.rs"]
mod hunt_rec;
#[path = "hunt_ui.rs"]
mod hunt_ui;
use hunt_ui::{HuntRun, HuntSaved};


#[derive(Serialize, Deserialize)]
#[serde(default)]
struct ScannerSaved {
    list_csv: String,
    settings: ScanSettings,
    lockouts: LockoutBook,
    /// Empty: no hit log file.
    hit_log: String,
    hunt: HuntSaved,
}

impl Default for ScannerSaved {
    fn default() -> Self {
        ScannerSaved {
            list_csv: shared::DEFAULT_LIST.into(),
            settings: ScanSettings::default(),
            lockouts: LockoutBook::default(),
            hit_log: String::new(),
            hunt: HuntSaved::default(),
        }
    }
}

pub(super) struct ScannerPanel {
    sh: Sh,
    saved: ScannerSaved,
    handle: Option<ScanHandle>,
    writer: Option<(String, HitWriter)>,
    hits: VecDeque<HitRecord>,
    log: VecDeque<String>,
    note: String,
    lock_s: f64,
    run: HuntRun,
}

impl ScannerPanel {
    pub(super) fn new(sh: Sh) -> Self {
        ScannerPanel {
            sh,
            saved: ScannerSaved::default(),
            handle: None,
            writer: None,
            hits: VecDeque::new(),
            log: VecDeque::new(),
            note: String::new(),
            lock_s: 0.0,
            run: HuntRun::default(),
        }
    }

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

    /// Start: the ranges of the Hunt tab and the list.
    fn start(&mut self) {
        let csv = self.sh.get().list_csv.clone();
        let (list, bad) = self.saved.hunt.list(&csv);
        self.start_list(list, bad);
    }

    /// Start on a list (the Lists tab: memories, band plans).
    fn start_list(&mut self, list: ScanList, bad: usize) {
        let (channels, cut) = list.channels();
        if channels.is_empty() {
            self.note = "Nothing to hunt: add a range or channels to the list.".into();
            return;
        }
        self.note = format!(
            "{} channels{}{}",
            channels.len(),
            if bad > 0 { format!(", {bad} bad lines skipped") } else { String::new() },
            if cut { ", the list was cut" } else { "" }
        );
        let settings = self.saved.hunt.settings(&self.saved.settings);
        self.run.started = Some(std::time::Instant::now());
        self.send(ScanCmd::Start { channels, settings });
    }

    /// Start on the items of the list in `mode` ("": all of them).
    fn start_mode(&mut self, mode: &str) {
        let (mut list, bad) = ScanList::from_csv("list", &self.sh.get().list_csv);
        if !mode.is_empty() {
            list.items.retain(|i| i.mode == mode);
        }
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
        let settings = self.saved.hunt.settings(&self.saved.settings);
        self.run.started = Some(std::time::Instant::now());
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
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        let hunt = self.sh.get().hunt_request.take();
        if let Some(mode) = hunt {
            self.start_mode(&mode);
        }
        let list = self.sh.get().hunt_list.take();
        if let Some(l) = list {
            self.start_list(l, 0);
        }
        let Some(h) = &self.handle else { return };
        let st = h.status();
        self.sh.get().hunt_open = match (&st.channel, st.phase) {
            (Some(c), rusty_air_sdr_scan::scanner::Phase::Open) => Some((c.freq_hz, c.mode.clone())),
            _ => None,
        };
        let events = h.take_events(256);
        if !events.is_empty() {
            self.saved.lockouts = h.lockouts();
        }
        let mut skip = false;
        let now = self.run.now();
        for e in &events {
            self.book_event(e, &st, now);
        }
        for e in events {
            match e {
                ScanEvent::Opened { freq_hz, snr_db } => {
                    let mode = st.channel.as_ref().map(|c| c.mode.clone()).filter(|m| !m.is_empty()).unwrap_or_else(|| cx.mode.0.to_owned());
                    let act = hunt_pool::on_open(cx.source, freq_hz, &mode);
                    let to = if act == hunt_pool::Act::Skip { ", handed to another radio" } else { "" };
                    push_row(&mut self.log, format!("{} open on {} ({snr_db:.1} dB){to}", clock(wall_now()), mhz(freq_hz)));
                    skip |= act == hunt_pool::Act::Skip;
                }
                ScanEvent::Hit(r) => {
                    hunt_pool::on_close(cx.source);
                    self.rec_hit_closed(cx);
                    if let Some(w) = self.writer() {
                        w.write(r.clone());
                    }
                    let mut row = r.clone();
                    if row.tags.is_empty() {
                        row.tags.push("hunt".into());
                    }
                    self.sh.get().push_log(row);
                    push_row(&mut self.hits, r);
                }
                ScanEvent::AutoLocked(f) => push_row(&mut self.log, format!("{} locked out {} (no proof)", clock(wall_now()), mhz(f as f64))),
                ScanEvent::Pass(n) => push_row(&mut self.log, format!("{} pass {n} done", clock(wall_now()))),
            }
        }
        if skip {
            self.send(ScanCmd::Skip);
        }
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let st = self.handle.as_ref().map(|h| h.status()).unwrap_or_default();
        self.setup_ui(ui, st.running);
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
        ui.horizontal_top(|ui| {
            ui.vertical(|ui| {
                ui.set_max_width((ui.available_width() - 360.0).max(300.0));
                self.found_ui(ui, cx);
            });
            ui.vertical(|ui| self.catch_ui(ui, cx, &st));
        });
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
                let c = self.saved.hunt.settings(&self.saved.settings);
                self.send(ScanCmd::Settings(c));
            }
        });
        egui::CollapsingHeader::new("Frequency list (CSV)").show(ui, |ui| {
            ui.label("freq_mhz,mode,name  or  lo_mhz-hi_mhz,mode,name,step_khz");
            egui::ScrollArea::vertical().id_salt("scan_list").max_height(160.0).show(ui, |ui| {
                ui.add(egui::TextEdit::multiline(&mut self.sh.get().list_csv).code_editor().desired_width(f32::INFINITY));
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
                let name_lbl = ui.label("Hit log file (empty: off):");
                ui.text_edit_singleline(&mut self.saved.hit_log).labelled_by(name_lbl.id);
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
                if crate::widgets::act_button(ui, "Copy as CSV", !self.hits.is_empty(), crate::widgets::NOTHING_YET).clicked() {
                    let v: Vec<HitRecord> = self.hits.iter().cloned().collect();
                    ui.ctx().copy_text(rusty_air_sdr_scan::hitlog::to_csv(&v));
                }
                if crate::widgets::act_button(ui, "Clear", !self.hits.is_empty(), crate::widgets::NOTHING_YET).clicked() {
                    self.hits.clear();
                }
            });
            egui::ScrollArea::vertical().id_salt("scan_hits").max_height(200.0).show(ui, |ui| {
                for h in self.hits.iter().rev() {
                    ui.label(format!(
                        "{} {} {} {:.1} s {:.1} dB {}",
                        rusty_air_sdr_scan::util::iso_utc_ms(h.at_ms),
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
        let mut s = serde_json::to_value(&self.saved).ok()?;
        s["list_csv"] = serde_json::Value::String(self.sh.0.borrow().list_csv.clone());
        serde_json::to_string(&s).ok()
    }
    fn load(&mut self, saved: &str) {
        if let Ok(s) = serde_json::from_str::<ScannerSaved>(saved) {
            self.sh.get().list_csv = s.list_csv.clone();
            self.saved = s;
        }
    }
}
