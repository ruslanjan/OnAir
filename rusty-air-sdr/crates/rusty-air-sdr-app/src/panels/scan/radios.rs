// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `scan_radios`: the Radios tab of the Scan page (C++
//! `app/scan/radios_tab.cpp`). One card per radio: name, use, role
//! (Scan / Listen / Decode / Off), the task it does now, span, usable
//! width and sweep speed. "Auto roles": the fastest radio scans, the
//! others listen or decode what it catches. "Find radios" looks on USB
//! again. The pool is `pool_bus` (one for all the receivers).
//!
//! More than one radio: open each radio in its own receiver (RX +). The
//! hunt of the receiver whose radio has the Scan role gives each catch to
//! a free Listen or Decode radio; that receiver tunes to it and keeps it
//! for the listen time, then it is free again. Below the cards, the table
//! of every radio family that the sweep knows.

use super::super::sdr::inventory::{self, RadioRow};
use super::super::{Panel, PanelCtx, PanelGroup};
use super::pool_bus::board;
use super::shared::Sh;
use egui::{Color32, RichText, Ui};
use rusty_air_sdr_core::SourceKind;
use rusty_air_sdr_scan::fastscan::{RadioProfile, ceiling_mhz_per_s, radio_for_source, radio_profiles, whole_span};
use rusty_air_sdr_scan::radiopool::RadioRole;
use serde::{Deserialize, Serialize};
use std::sync::mpsc::{Receiver, TryRecvError, channel};
use std::time::Instant;

type Found = (Vec<(u32, String)>, Vec<rusty_air_sdr_sdr::DeviceInfo>);

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
struct Saved {
    /// A listening receiver keeps a catch this long, seconds.
    listen_s: f64,
}

impl Default for Saved {
    fn default() -> Self {
        Saved { listen_s: 15.0 }
    }
}

pub(super) struct RadiosPanel {
    sh: Sh,
    saved: Saved,
    pending: Option<Receiver<Found>>,
    /// "Find radios" was pressed: say what was found when it is in.
    announce: bool,
    looked: bool,
    /// The catch this receiver works on: the board's seq, since.
    task: Option<(u64, Instant)>,
}

impl RadiosPanel {
    pub(super) fn new(sh: Sh) -> Self {
        RadiosPanel { sh, saved: Saved::default(), pending: None, looked: false, announce: false, task: None }
    }

    /// Look for radios on USB (a background thread: USB can be slow).
    fn find(&mut self) {
        if self.pending.is_some() {
            return;
        }
        let (tx, rx) = channel();
        let ok = std::thread::Builder::new()
            .name("scan-find-radios".into())
            .spawn(move || {
                let _ = tx.send((rusty_air_sdr_source::list_rtl_devices(), rusty_air_sdr_sdr::list_devices()));
            })
            .is_ok();
        if ok {
            self.pending = Some(rx);
        }
        self.looked = true;
    }

    /// A Listen or Decode radio: take a new catch of the pool and tune
    /// there; let it go after the listen time.
    fn serve(&mut self, cx: &mut PanelCtx<'_>) {
        let Some(key) = cx.source.and_then(inventory::key_of) else { return };
        let mut b = board();
        let id = b.id_of(&key);
        let seq = b.seq;
        let Some(r) = b.pool.find(id).cloned() else { return };
        if r.role == RadioRole::Scan {
            return; // the hunt of this receiver holds and lets go itself
        }
        match (&r.task, self.task) {
            (Some(t), None) => {
                self.task = Some((seq, Instant::now()));
                if let Some(def) = rusty_air_sdr_modes::registry::lookup(&t.mode)
                    && def.info.id != cx.mode
                {
                    cx.set_mode(def.info.id);
                }
                cx.tune(Some(t.freq_hz), Some(0.0));
                if !cx.snapshot.running {
                    cx.start_receiver();
                }
            }
            (Some(_), Some((_, since))) if since.elapsed().as_secs_f64() >= self.saved.listen_s => {
                b.pool.release(id);
                self.task = None;
            }
            (None, Some(_)) => self.task = None,
            _ => {}
        }
    }

    fn card(&mut self, ui: &mut Ui, row: &RadioRow, mine: Option<&str>) {
        let profile = radio_for_source(&row.source);
        let (span, usable, speed) = figures(&profile);
        let (role, task) = {
            let mut b = board();
            let id = b.id_of(&row.key);
            let p = b.pool.find(id).cloned();
            (p.as_ref().map(|r| r.role), p.and_then(|r| r.task))
        };
        ui.group(|ui| {
            ui.set_width(300.0);
            ui.label(RichText::new(&row.name).strong());
            ui.label(RichText::new(format!("{} {}", row.driver, row.args)).weak().monospace());
            let me = mine == Some(row.key.as_str());
            if row.users.is_empty() {
                ui.label(RichText::new("free: open it in a receiver (RX +, Source) to give it a role").weak());
            } else {
                let running = row.users.iter().any(|u| u.1);
                let who = if me { "this receiver" } else { "another receiver" };
                let c = if running { Color32::from_rgb(90, 220, 110) } else { Color32::GRAY };
                ui.colored_label(c, format!("{} by {who}", if running { "receiving" } else { "stopped" }));
            }
            if let Some(role) = role {
                ui.horizontal(|ui| {
                    for r in RadioRole::ALL {
                        if ui.selectable_label(role == r, r.name()).clicked() && role != r {
                            let mut b = board();
                            let id = b.id_of(&row.key);
                            b.pool.set_role(id, r);
                        }
                    }
                });
                let now = match (&task, role) {
                    (Some(t), RadioRole::Scan) => format!("Parked on {:.4} MHz {}", t.freq_hz / 1e6, t.mode),
                    (Some(t), RadioRole::Decode) => format!("Decoding {:.4} MHz {}", t.freq_hz / 1e6, t.mode),
                    (Some(t), _) => format!("Listening {:.4} MHz {}", t.freq_hz / 1e6, t.mode),
                    (None, RadioRole::Scan) => if self.sh.get().sweeping { "Sweeping" } else { "Scans (idle)" }.to_owned(),
                    (None, RadioRole::Off) => "Off".into(),
                    (None, _) => "Idle".into(),
                };
                ui.label(now);
                if task.is_some()
                    && role != RadioRole::Scan
                    && ui.small_button("Release").on_hover_text("Let this catch go: the radio is free for the next one").clicked()
                {
                    let mut b = board();
                    let id = b.id_of(&row.key);
                    b.pool.release(id);
                }
            }
            egui::Grid::new(("radio-card", row.key.as_str())).num_columns(2).show(ui, |ui| {
                for (k, v) in [("Span", span), ("Usable", usable), ("Sweep", speed)] {
                    ui.label(RichText::new(k).weak());
                    ui.label(v);
                    ui.end_row();
                }
            });
        });
    }
}

/// The numbers of a radio family: span, usable width per step, sweep speed.
pub(super) fn figures(r: &RadioProfile) -> (String, String, String) {
    let span = whole_span(r);
    (
        format!("{} - {} MHz", trim(span.lo_hz / 1e6), trim(span.hi_hz / 1e6)),
        format!("{:.1} MHz", r.rate_hz * r.usable_frac / 1e6),
        format!("{:.1} MHz/s", ceiling_mhz_per_s(r, r.min_dwell_s)),
    )
}

fn trim(v: f64) -> String {
    let t = format!("{v:.1}");
    t.trim_end_matches('0').trim_end_matches('.').to_owned()
}

impl Panel for RadiosPanel {
    fn id(&self) -> &'static str {
        "scan_radios"
    }
    fn title(&self) -> &str {
        "Scan radios"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Scan
    }
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        if let Some(rx) = &self.pending {
            match rx.try_recv() {
                Ok((rtl, sdr)) => {
                    let mut b = board();
                    b.found_rtl = rtl;
                    b.found_sdr = sdr;
                    self.pending = None;
                }
                Err(TryRecvError::Disconnected) => self.pending = None,
                Err(TryRecvError::Empty) => {}
            }
        }
        board().sync(&inventory::in_use());
        self.serve(cx);
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        if !self.looked {
            self.find();
        }
        ui.horizontal(|ui| {
            let mut auto = board().pool.auto_roles();
            if ui.checkbox(&mut auto, "Auto roles").on_hover_text("The fastest radio scans. The others listen or decode what it finds. Pick a role yourself to turn this off.").changed() {
                board().pool.set_auto_roles(auto);
            }
            ui.add(egui::DragValue::new(&mut self.saved.listen_s).range(1.0..=600.0).suffix(" s"))
                .on_hover_text("A Listen or Decode radio keeps a catch this long, then it is free for the next one");
            ui.label("listen time");
            if ui.button("Find radios").on_hover_text("Look for radios on USB again").clicked() {
                self.find();
                self.announce = true;
            }
            if self.pending.is_some() {
                ui.spinner();
            }
        });
        let mine = cx.source.and_then(inventory::key_of);
        let rows = board().rows.clone();
        if self.announce && self.pending.is_none() {
            self.announce = false;
            crate::notice::show(ui.ctx(), format!("Looked on USB again: {} radios", rows.len()));
        }
        if rows.is_empty() {
            match cx.source {
                Some(k) if inventory::key_of(k).is_none() => {
                    ui.label(RichText::new(format!("This receiver uses {}: not a radio on this computer.", source_text(k))).weak());
                }
                _ => {
                    ui.label(RichText::new("No radio: plug one in and press Find radios.").weak());
                }
            }
        }
        let several = board().several();
        if !several && !rows.is_empty() {
            ui.label(RichText::new("One radio in use: it scans and stops on what it finds. Open another radio in a second receiver (RX +) to listen while this one scans.").weak());
        }
        for chunk in rows.chunks(3) {
            ui.horizontal_top(|ui| {
                for r in chunk {
                    self.card(ui, r, mine.as_deref());
                }
            });
        }
        ui.add_space(8.0);
        ui.label(RichText::new("Radio families that the sweep knows").strong());
        egui::Grid::new("radio-families").striped(true).num_columns(6).spacing([16.0, 3.0]).show(ui, |ui| {
            for h in ["Radio", "Span", "Usable per step", "Settle", "Sweep (ceiling)", "Firmware sweep"] {
                ui.label(RichText::new(h).strong());
            }
            ui.end_row();
            for r in radio_profiles() {
                let (span, usable, speed) = figures(&r);
                ui.label(&r.name);
                ui.label(span);
                ui.label(usable);
                ui.label(format!("{:.1} ms", r.settle_s * 1e3));
                ui.label(speed);
                ui.label(if r.native_sweep { "yes" } else { "-" });
                ui.end_row();
            }
        });
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.saved).ok()
    }
    fn load(&mut self, saved: &str) {
        if let Ok(s) = serde_json::from_str(saved) {
            self.saved = s;
        }
    }
}

/// The source as the user sees it.
fn source_text(k: &SourceKind) -> String {
    match k {
        SourceKind::TestSignal(m) => format!("the test signal ({})", m.as_str()),
        SourceKind::File { path, .. } => format!("the IQ file {path}"),
        SourceKind::RtlTcp { host, port } => format!("rtl_tcp {host}:{port}"),
        SourceKind::RtlUsb { index } => format!("RTL-SDR on USB #{index}"),
        SourceKind::Device { driver, args } => format!("{driver} ({args})"),
    }
}

#[cfg(test)]
#[path = "radios_tests.rs"]
mod tests;
