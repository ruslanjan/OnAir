// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Scan > Trunking follower (port of the follow part of
//! `app/trunkpool/trunkpool_ui.cpp`): the voice grants of a control channel
//! mode (P25, DMR, NXDN, TETRA, MPT 1327, EDACS, LTR...) go to the trunk
//! pool of `rusty_air_sdr_scan::trunkfollow`, which follows one call at a time as
//! the second mode inside the capture. With "Retune for calls outside the
//! capture" a call outside it moves the capture to the call and back to the
//! control channel at its end (a radio only, not a recording). Encrypted
//! calls are logged and never followed. Receive only.

use super::{now_unix, utc_text};
use crate::panels::{Panel, PanelCtx, PanelGroup};
use egui::{DragValue, Grid, RichText, Ui};
use rusty_air_sdr_core::SourceKind;
use rusty_air_sdr_engine::Command;
use rusty_air_sdr_scan::trunkfollow::{Follower, is_trunk_mode};
use rusty_air_sdr_scan::trunkpool::{CallRecord, PoolConfig, Proto};
use serde::{Deserialize, Serialize};
use std::path::PathBuf;
use std::time::Instant;

/// The most call log rows drawn.
const SHOWN_CALLS: usize = 200;

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub(super) struct Saved {
    /// "Follow calls" is on.
    pub on: bool,
    pub cfg: PoolConfig,
    /// The channel plan and the access list, as CSV (their export).
    pub plan_csv: String,
    pub access_csv: String,
}

pub(crate) struct TrunkingPanel {
    pub(super) s: Saved,
    pub(super) f: Follower,
    dir: PathBuf,
    t0: Instant,
    /// The follower runs (it has sent commands that must be undone at Off).
    pub(super) active: bool,
    pub(super) msg: String,
}

impl TrunkingPanel {
    pub(crate) fn new(dir: PathBuf) -> Self {
        let s = Saved::default();
        let mut f = Follower::new(s.cfg.clone());
        f.pool.wall_base = now_unix() as i64;
        TrunkingPanel { s, f, dir, t0: Instant::now(), active: false, msg: String::new() }
    }

    fn now(&self) -> f64 {
        self.t0.elapsed().as_secs_f64()
    }

    /// One frame with this time (tests give their own clock).
    pub(super) fn step(&mut self, cx: &mut PanelCtx<'_>, now: f64) {
        let top = by_top(cx);
        if !self.s.on && !top {
            if self.active {
                self.active = false;
                for c in self.f.stop(now) {
                    send(cx, c);
                }
            }
            return;
        }
        self.active = true;
        // Follow calls above the spectrum: the user wants every call they can get, so a call outside the
        // capture is followed by a retune (a radio only; a recording never moves)
        let mut cfg = self.s.cfg.clone();
        cfg.leave_control |= top;
        if *self.f.pool.config() != cfg {
            self.f.pool.set_config(cfg);
        }
        // A recording cannot retune; a radio can (the top bar tunes it).
        self.f.set_can_retune(matches!(cx.source, Some(k) if !matches!(k, SourceKind::File { .. })));
        self.keep_on_control_channel(cx, top, now);
        for c in self.f.step(cx.snapshot, cx.new_decodes, now) {
            send(cx, c);
        }
        // the control channel the decodes of this frame showed
        if top {
            self.keep_on_control_channel(cx, top, now);
        }
        let _ = self.f.pool.take_events();
    }

    /// The control channel for the follower: the tuned frequency, or with Follow calls above the spectrum the
    /// DMR Tier III control channel heard lately. The main receiver belongs on it: when another follower (or a
    /// click) moved it, it goes back, when the control channel is in the capture and no call is on.
    fn keep_on_control_channel(&mut self, cx: &mut PanelCtx<'_>, top: bool, now: f64) {
        let tuned = cx.requests.offset.map_or(cx.center + cx.offset, |o| cx.center + o);
        let mut control = tuned;
        if top && let Some(cc) = self.f.control_carrier(now, tuned) {
            let inside = (cc - cx.center).abs() < cx.snapshot.sample_rate * 0.45;
            if inside && self.f.away().is_none() && !cx.snapshot.second.active && (cc - tuned).abs() > 2000.0 {
                cx.tune(None, Some(cc - cx.center));
            }
            control = cc;
        }
        self.f.set_control_channel(control);
    }

    fn import(&mut self, access: bool) {
        let Some(p) = crate::filedlg::FileDialog::new().add_filter("CSV", &["csv", "txt"]).pick_file() else { return };
        let text = match std::fs::read_to_string(&p) {
            Ok(t) => t,
            Err(e) => return self.msg = format!("Cannot read {}: {e}", p.display()),
        };
        self.msg = self.take_csv(&text, access);
    }

    /// Read a channel plan (or an access list) and keep its export.
    pub(super) fn take_csv(&mut self, text: &str, access: bool) -> String {
        let r = if access {
            let r = self.f.pool.access.import_csv(text);
            self.s.access_csv = self.f.pool.access.export_csv();
            r
        } else {
            let r = self.f.pool.plan.import_csv(text);
            self.s.plan_csv = self.f.pool.plan.export_csv();
            r
        };
        let mut m = format!("{} rows read, {} skipped", r.taken, r.skipped);
        if let Some(e) = r.errors.first() {
            m += &format!(" ({e})");
        }
        m
    }

    pub(super) fn export_log(&mut self) -> Option<PathBuf> {
        let p = self.dir.join("trunk_calls.csv");
        let _ = std::fs::create_dir_all(&self.dir);
        match std::fs::write(&p, self.f.pool.call_log_csv()) {
            Ok(()) => {
                self.msg = format!("Saved {}", p.display());
                Some(p)
            }
            Err(e) => {
                self.msg = format!("Cannot save: {e}");
                None
            }
        }
    }
}

/// "Follow calls" above the spectrum is on and the mode has a control channel (DMR Tier III): the follower runs
/// without its own switch.
pub(crate) fn by_top(cx: &PanelCtx<'_>) -> bool {
    cx.follow_calls && is_trunk_mode(cx.mode.0)
}

/// A follower command to the engine. A move of the capture goes through the
/// top bar's tuning (the frequency shown follows), never a gain or the amp.
fn send(cx: &mut PanelCtx<'_>, c: Command) {
    match c {
        Command::SetCenter(hz) => cx.tune(Some(hz), None),
        c => {
            cx.send(c);
        }
    }
}

/// The DMR channels learnt while listening (the plan above wins over them).
fn learnt_channels(ui: &mut Ui, f: &Follower) {
    let known = f.learner.known();
    if known.is_empty() {
        ui.weak(
            "DMR channels learnt: none yet. A Tier III grant names a channel number only; its frequency is learnt \
             when the network announces it or when a call on it is heard (Whole span hears the whole capture). \
             Two channels known give the others.",
        );
        return;
    }
    let line = f.learner.line().map_or(String::new(), |(base, spacing)| {
        format!(", the others estimated as {:.5} MHz + number x {:.2} kHz", base / 1e6, spacing / 1e3)
    });
    ui.label(format!("DMR channels learnt: {}{line}", known.len()));
    for (ch, hz, how) in known {
        ui.weak(format!("channel {ch}: {:.5} MHz ({})", hz / 1e6, how.name()));
    }
}

fn call_row(ui: &mut Ui, r: &CallRecord) {
    ui.label(utc_text(r.wall_start as f64, false));
    ui.label(r.proto.name());
    // a TETRA call is keyed on its call identifier: the group address is never shown
    let tg = if r.proto == Proto::Tetra {
        format!("call {}", r.tg)
    } else {
        format!("{}{}", r.tg, if r.group { "" } else { " (unit)" })
    };
    ui.label(if r.emergency { RichText::new(tg).color(egui::Color32::LIGHT_RED) } else { RichText::new(tg) });
    ui.label(if r.src >= 0 { r.src.to_string() } else { "-".into() });
    ui.label(format!("{:.5}", r.freq_hz / 1e6));
    ui.label(format!("{:.1}", r.duration_s()));
    ui.label(r.state.name());
    ui.label(if r.encrypted {
        "encrypted"
    } else if r.followed {
        "followed"
    } else {
        "not followed"
    });
    ui.label(if r.note.is_empty() { &r.end_reason } else { &r.note });
}

impl Panel for TrunkingPanel {
    fn id(&self) -> &'static str {
        "toolbox_trunking"
    }
    fn title(&self) -> &str {
        "Trunking follower"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Scan
    }
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        let now = self.now();
        self.step(cx, now);
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        let now = self.now();
        ui.horizontal(|ui| {
            ui.checkbox(&mut self.s.on, "Follow calls");
            if !is_trunk_mode(cx.mode.0) {
                ui.weak("Select a control channel mode (P25, DMR, NXDN, TETRA, MPT 1327, EDACS, LTR) and tune to the control channel.");
            }
        });
        if by_top(cx) && !self.s.on {
            ui.label("Following calls because Follow calls above the spectrum is on (it also retunes for calls outside the capture).");
        }
        ui.label(RichText::new(self.f.pool.status_line(now)).strong());
        let st = self.f.pool.stats();
        ui.label(format!(
            "Grants {} ({} read here), calls {}, followed {}, busy {}, outside the capture {}, no signal {}, denied {}, encrypted {}",
            st.grants,
            self.f.grants_seen,
            st.calls,
            st.followed,
            st.missed_busy,
            st.missed_outside,
            st.missed_no_signal,
            st.missed_denied,
            st.encrypted
        ));
        ui.horizontal(|ui| {
            let mut c = self.s.cfg.clone();
            let forced = by_top(cx);
            let mut shown = c.leave_control || forced;
            ui.add_enabled(!forced, egui::Checkbox::new(if forced { &mut shown } else { &mut c.leave_control }, "Retune for calls outside the capture"))
                .on_disabled_hover_text("On while Follow calls above the spectrum is on")
                .on_hover_text(
                "One radio alone: for a call outside the capture the radio retunes to the voice channel and \
                 comes back to the control channel when the call ends. No grant is heard meanwhile, so other \
                 calls are missed. Gains and the RF amp are not touched. Not for recordings.",
            );
            if c != self.s.cfg {
                self.f.pool.set_config(c.clone());
                self.s.cfg = c;
            }
        });
        ui.weak(if self.f.pool.config().leave_control {
            "This radio follows one call at a time: inside its capture, or by retuning to it and back. Encrypted calls are logged only."
        } else {
            "This radio follows one call at a time, inside its capture. Encrypted calls are logged only."
        });
        if let Some(a) = self.f.away() {
            ui.label(format!(
                "On the call at {:.5} MHz, back to the control channel at {:.5} MHz when it ends",
                a.voice_hz / 1e6,
                self.f.pool.control_channel_hz() / 1e6
            ));
        }
        if !self.msg.is_empty() {
            ui.label(&self.msg);
        }
        egui::CollapsingHeader::new("Radios").id_salt("trunk-radios").default_open(true).show(ui, |ui| {
            Grid::new("trunk-devs").striped(true).show(ui, |ui| {
                for h in ["Radio", "Role", "State", "TG", "MHz", "Calls"] {
                    ui.strong(h);
                }
                ui.end_row();
                for d in self.f.pool.devices() {
                    ui.label(&d.name);
                    ui.label(d.role.name());
                    ui.label(format!("{:?}", d.rx));
                    ui.label(if d.tg >= 0 { d.tg.to_string() } else { "-".into() });
                    ui.label(if d.freq_hz > 0.0 { format!("{:.5}", d.freq_hz / 1e6) } else { "-".into() });
                    ui.label(d.calls.to_string());
                    ui.end_row();
                }
            });
        });
        let head = ["Start", "Protocol", "TG", "Source", "MHz", "s", "State", "Follow", "Note"];
        ui.label(RichText::new("Now talking").strong());
        Grid::new("trunk-now").striped(true).show(ui, |ui| {
            for h in head {
                ui.strong(h);
            }
            ui.end_row();
            for r in self.f.pool.now_talking() {
                call_row(ui, r);
                ui.end_row();
            }
        });
        ui.horizontal(|ui| {
            ui.label(RichText::new("Call log").strong());
            if ui.button("Save CSV").clicked() {
                self.export_log();
            }
            let p = &self.f.pool;
            // Clear also ends the live calls and forgets the messages and the counts
            let any = !p.calls().is_empty() || !p.messages.is_empty() || p.stats().grants > 0 || p.stats().calls > 0;
            if crate::widgets::act_button(ui, "Clear", any, crate::widgets::NOTHING_YET).clicked() {
                self.f.pool.clear();
            }
        });
        egui::ScrollArea::vertical().id_salt("trunk-log").max_height(220.0).show(ui, |ui| {
            Grid::new("trunk-log-grid").striped(true).show(ui, |ui| {
                for h in head {
                    ui.strong(h);
                }
                ui.end_row();
                for r in self.f.pool.calls().iter().rev().take(SHOWN_CALLS) {
                    call_row(ui, r);
                    ui.end_row();
                }
            });
        });
        egui::CollapsingHeader::new("Channel plan and access list").id_salt("trunk-plan").show(ui, |ui| {
            ui.label(format!(
                "{} identifier rows, {} channels, {} access rules",
                self.f.pool.plan.iden_count(),
                self.f.pool.plan.channel_count(),
                self.f.pool.access.rules.len()
            ));
            learnt_channels(ui, &self.f);
            if !self.f.waiting.is_empty() {
                let w: Vec<String> = self.f.waiting.iter().map(|(c, n)| format!("{c} ({n})")).collect();
                ui.label(format!("Grants waiting for a channel's frequency (not followed yet): {}", w.join(", ")));
            }
            ui.horizontal(|ui| {
                if ui.button("Import channel plan (CSV)").clicked() {
                    self.import(false);
                }
                if ui.button("Import access list (CSV)").clicked() {
                    self.import(true);
                }
            });
        });
        egui::CollapsingHeader::new("Settings").id_salt("trunk-cfg").show(ui, |ui| {
            let mut c = self.s.cfg.clone();
            Grid::new("trunk-cfg-grid").num_columns(2).show(ui, |ui| {
                let num = |ui: &mut Ui, name: &str, v: &mut f64, max: f64| {
                    let name_lbl = ui.label(name);
                    ui.add(DragValue::new(v).range(0.1..=max).speed(0.1)).labelled_by(name_lbl.id);
                    ui.end_row();
                };
                num(ui, "Hang time (s)", &mut c.hang_s, 30.0);
                num(ui, "Longest setup (s)", &mut c.max_setup_s, 30.0);
                num(ui, "Control channel lost after (s)", &mut c.cc_loss_s, 120.0);
                num(ui, "Longest call (s)", &mut c.max_call_s, 7200.0);
                ui.label("Priority calls take the radio");
                crate::widgets::named_checkbox(ui, &mut c.preempt, "Priority calls take the radio");
                ui.end_row();
            });
            if c != self.s.cfg {
                self.f.pool.set_config(c.clone());
                self.s.cfg = c;
            }
        });
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.s).ok()
    }
    fn load(&mut self, saved: &str) {
        let Ok(s) = serde_json::from_str::<Saved>(saved) else { return };
        self.f.pool.set_config(s.cfg.clone());
        self.f.pool.plan.import_csv(&s.plan_csv);
        self.f.pool.access.import_csv(&s.access_csv);
        self.s = s;
    }
}
