// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `ham_operate`: the ham header (mode, band, station, licence, Halt and
//! Arm TX, station setup) and the Operate page (weak-signal operating as in
//! WSJT-X: the decode list of the slot mode, CQ, answer, the auto-sequence,
//! the TX slots, Tx1 .. Tx6, the log of each finished QSO). Port of
//! `app/ham/ham_ui.cpp`.
//!
//! Each frame `tick` takes the new decodes of the mode, gives them to the
//! QSO engine and runs the slot scheduler: the one place where a
//! transmission of this page starts. Nothing is sent unless Arm TX is on
//! (never saved); the TX path then checks the licence, the band and the
//! time limit. The default output is the dummy load.

use super::hub::Hub;
use super::*;
use onair_core::{Decode, ModeId};
use onair_ham::log::WorkedIndex;
use onair_ham::qso::{
    QsoConfig, QsoEngine, QsoEvent, SlotMode, WsprBeacon, WsprBeaconConfig, slot_even, slot_index,
    slot_start,
};
use onair_tx::TxSession;
use onair_tx::safety::AuditLog;
use std::collections::{BTreeMap, VecDeque};

pub(crate) mod burst;
mod header;
mod page;
mod qso_box;
#[cfg(test)]
mod tests;

use burst::{Burst, TxOut};
pub(super) use header::shortcuts_ui;
use onair_tx::safety::Target;

/// The settings of the page.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub(super) struct OperateSaved {
    pub mode: SlotMode,
    pub grid: String,
    pub qso: QsoConfig,
    pub beacon: WsprBeaconConfig,
    pub out: TxOut,
    pub macros: Vec<String>,
    /// The station setup was finished once.
    pub setup_done: bool,
}

impl Default for OperateSaved {
    fn default() -> Self {
        OperateSaved {
            mode: SlotMode::Ft8,
            grid: String::new(),
            qso: QsoConfig::default(),
            beacon: WsprBeaconConfig::default(),
            out: TxOut::default(),
            macros: vec!["TNX 73 GL".into(), "{CALL} {MYCALL} {RST}".into()],
            setup_done: false,
        }
    }
}

/// One decode of the slot mode.
#[derive(Debug, Clone, Default, PartialEq)]
pub(super) struct Row {
    pub slot: f64,
    pub snr: i32,
    pub dt: f32,
    pub hz: f64,
    pub msg: String,
    pub call: String,
    pub grid: String,
    pub cq: bool,
}

fn field<'a>(d: &'a Decode, k: &str) -> &'a str {
    d.fields
        .iter()
        .find(|f| f.0 == k)
        .map_or("", |f| f.1.as_str())
}

/// The start of the slot of a decode: its "hhmmss" on the day of the decode, put on the slot grid.
fn slot_of(hms: &str, time: f64, period: f64) -> f64 {
    let n = |r: std::ops::Range<usize>| hms.get(r).and_then(|s| s.parse::<f64>().ok());
    let (Some(h), Some(m), Some(s)) = (n(0..2), n(2..4), n(4..6)) else {
        return slot_start(slot_index(time, period) - 1, period);
    };
    let mut t = (time / 86_400.0).floor() * 86_400.0 + h * 3600.0 + m * 60.0 + s;
    if t > time + 60.0 {
        t -= 86_400.0;
    }
    // the text has whole seconds: a slot of 7.5 or 3.75 s starts up to 1 s before it
    slot_start(slot_index(t + 0.99, period), period)
}

/// A decode of a WSJT receiver as a row (None for another mode).
pub(super) fn row_of(d: &Decode, mode: SlotMode) -> Option<Row> {
    if d.mode.0 != mode.mode_id() {
        return None;
    }
    let msg = field(d, "message").trim().to_owned();
    if msg.is_empty() {
        return None;
    }
    let time = d
        .time
        .duration_since(std::time::UNIX_EPOCH)
        .map(|t| t.as_secs_f64())
        .unwrap_or(0.0);
    Some(Row {
        slot: slot_of(field(d, "slot_utc"), time, mode.period()),
        snr: field(d, "snr_db")
            .parse::<f64>()
            .map_or(0, |v| v.round() as i32),
        dt: field(d, "dt_s").parse().unwrap_or(0.0),
        hz: field(d, "audio_hz").parse().unwrap_or(0.0),
        call: field(d, "call").to_owned(),
        grid: field(d, "grid").to_owned(),
        cq: field(d, "cq") == "true",
        msg,
    })
}

/// The transmission that runs.
struct Running {
    session: Option<TxSession>,
    starting: Option<Receiver<Result<TxSession, String>>>,
    slot: f64,
    msg: String,
    beacon: bool,
    /// A message the operator chose (the engine does not count it).
    chosen: bool,
}

/// The decodes kept.
const MAX_ROWS: usize = 400;

pub(super) struct OperatePanel {
    s: OperateSaved,
    hub: Hub,
    eng: QsoEngine,
    beacon: WsprBeacon,
    rows: VecDeque<Row>,
    /// Slot index -> 'T' sent, 'F' not sent, 'R' heard.
    slots: BTreeMap<i64, char>,
    /// Never saved: Halt, the watchdog and a mode change clear it.
    armed: bool,
    /// The message the operator chose for the next own slot.
    chosen: String,
    running: Option<Running>,
    last_tx_slot: i64,
    status: String,
    last_tx: String,
    logged: u32,
    last_logged: String,
    sel: Option<Row>,
    free_text: String,
    wizard: Option<usize>,
    worked: WorkedIndex,
    worked_version: u64,
    audit: Arc<AuditLog>,
    call_edit: String,
    /// Contest dupes of the decoded calls (the log is not read each frame).
    dupes: std::cell::RefCell<super::log_cache::DupeCache>,
    /// "Worked before" of the station of the QSO box.
    worked_before: super::log_cache::WorkedBefore,
}

impl OperatePanel {
    pub(super) fn new(hub: Hub) -> Self {
        OperatePanel {
            s: OperateSaved::default(),
            hub,
            eng: QsoEngine::default(),
            beacon: WsprBeacon::default(),
            rows: VecDeque::new(),
            slots: BTreeMap::new(),
            armed: false,
            chosen: String::new(),
            running: None,
            last_tx_slot: i64::MIN,
            status: String::new(),
            last_tx: String::new(),
            logged: 0,
            last_logged: String::new(),
            sel: None,
            free_text: String::new(),
            wizard: None,
            worked: WorkedIndex::default(),
            worked_version: u64::MAX,
            audit: Arc::new(AuditLog::new()),
            call_edit: String::new(),
            dupes: Default::default(),
            worked_before: Default::default(),
        }
    }

    fn period(&self) -> f64 {
        self.s.mode.period()
    }

    fn station_ok(&self) -> bool {
        onair_ham::band::call_valid(&self.eng.cfg.my_call)
            && onair_ham::band::grid_valid(&self.s.grid)
    }

    /// Stop at once: the burst, the QSO, the beacon; disarm.
    pub(super) fn halt(&mut self) {
        self.eng.halt();
        self.beacon.stop();
        self.armed = false;
        self.chosen.clear();
        if let Some(r) = &mut self.running {
            if let Some(s) = &mut r.session {
                s.stop();
            }
            r.starting = None;
        }
        self.status = "Halted".into();
    }

    fn call_it(&mut self, now: f64, r: &Row) {
        if !self.station_ok() || !self.s.mode.has_qso() || r.call.is_empty() {
            return;
        }
        self.eng
            .call_station(now, &r.call, &r.grid, r.snr, r.slot, r.hz);
        self.s.qso.tx_hz = self.eng.cfg.tx_hz;
        self.chosen.clear();
        self.status.clear();
    }

    /// The CQ most worth answering in the newest slot: a new DXCC, new on
    /// the band, a new grid, not worked before, then the strongest.
    fn best_cq(&self) -> Option<Row> {
        let newest = self.rows.iter().map(|r| r.slot).fold(f64::MIN, f64::max);
        let band = onair_ham::band::band_name_for(self.eng.cfg.dial_hz);
        let mode = self.s.mode.name();
        let hub = self.hub.borrow();
        let mut dupes = self.dupes.borrow_mut();
        self.rows
            .iter()
            .filter(|r| {
                r.slot >= newest && r.cq && !r.call.is_empty() && r.call != self.eng.cfg.my_call
            })
            .filter(|r| !hub.contest.on || !dupes.dupe(&hub, &r.call, band, mode))
            .map(|r| {
                let m = self.marks(r, band);
                let s = if m.new_dxcc { 1000 } else { 0 }
                    + if m.new_dxcc_band { 500 } else { 0 }
                    + if m.new_grid { 200 } else { 0 }
                    + if m.new_grid_band { 50 } else { 0 }
                    + if m.worked_call_band { 0 } else { 100 }
                    + r.snr;
                (s, r)
            })
            .max_by_key(|(s, _)| *s)
            .map(|(_, r)| r.clone())
    }

    fn marks(&self, r: &Row, band: &str) -> onair_ham::log::DecodeMarks {
        let key = if r.call.is_empty() {
            String::new()
        } else {
            DxccDb::builtin().lookup(&r.call).key()
        };
        self.worked
            .mark(&r.call, &r.grid, band, self.s.mode.name(), &key)
    }

    fn take_decodes(&mut self, now: f64, decodes: &[Decode]) {
        let per = self.period();
        for d in decodes {
            let Some(r) = row_of(d, self.s.mode) else {
                continue;
            };
            if self.s.mode.has_qso() {
                self.eng.on_decode(now, &r.msg, r.snr, r.slot);
            }
            let k = self
                .slots
                .entry(slot_index(r.slot + 0.01, per))
                .or_insert('R');
            if *k != 'T' && *k != 'F' {
                *k = 'R';
            }
            self.rows.push_back(r);
        }
        while self.rows.len() > MAX_ROWS {
            self.rows.pop_front();
        }
        let cur = slot_index(now, per);
        self.slots.retain(|k, _| *k >= cur - 64);
    }

    fn take_events(&mut self) {
        for e in self.eng.take_events() {
            match e {
                QsoEvent::Logged(q) => {
                    self.logged += 1;
                    self.last_logged = q.call.clone();
                    self.hub.borrow_mut().log_qso(q.to_log());
                }
                QsoEvent::Watchdog => {
                    self.status = "Watchdog: no operator action for too long, TX halted".into();
                    self.armed = false;
                }
                QsoEvent::Retries => {
                    self.status = "No answer: the call was given up".into();
                }
            }
        }
    }

    /// A transmission that ended: only now does the engine move on.
    fn end_of_burst(&mut self) {
        let Some(r) = &mut self.running else { return };
        if let Some(rx) = &r.starting {
            match rx.try_recv() {
                Ok(Ok(s)) => {
                    r.session = Some(s);
                    r.starting = None;
                }
                Ok(Err(e)) => {
                    r.starting = None;
                    let (slot, msg) = (r.slot, r.msg.clone());
                    self.running = None;
                    self.last_tx = format!("Not sent ({e}): {msg}");
                    self.slots
                        .insert(slot_index(slot + 0.01, self.period()), 'F');
                    return;
                }
                Err(_) => return,
            }
        }
        let Some(s) = &r.session else {
            if r.starting.is_none() {
                self.running = None;
            }
            return;
        };
        if s.running() {
            return;
        }
        let st = s.stats();
        let ok = st.error.is_none() && !st.stopped;
        let (slot, msg, beacon, chosen) = (r.slot, r.msg.clone(), r.beacon, r.chosen);
        self.running = None;
        if ok {
            if beacon {
                self.beacon.tx_sent();
            } else if !chosen {
                self.eng.tx_sent(slot);
            }
            self.last_tx = format!("Sent: {msg}");
        } else {
            self.last_tx = format!(
                "Not sent ({}): {msg}",
                st.error.unwrap_or_else(|| "stopped".into())
            );
        }
        self.slots.insert(
            slot_index(slot + 0.01, self.period()),
            if ok { 'T' } else { 'F' },
        );
    }

    /// The slot scheduler: the one place a transmission of this page starts.
    fn schedule(&mut self, now: f64) {
        let per = self.period();
        let beacon = self.s.mode == SlotMode::Wspr;
        let due = if beacon {
            self.beacon.active()
        } else {
            self.eng.active() || !self.chosen.is_empty()
        };
        let idx = slot_index(now, per);
        if !due || idx == self.last_tx_slot || self.running.is_some() {
            return;
        }
        self.last_tx_slot = idx;
        let ss = slot_start(idx, per);
        let mut chosen = false;
        let msg = if beacon {
            self.beacon.message_for_slot(ss)
        } else if !self.chosen.is_empty() {
            if slot_even(ss, per) != self.eng.cfg.tx_even {
                return;
            }
            chosen = true;
            std::mem::take(&mut self.chosen)
        } else {
            self.eng.message_for_slot(ss)
        };
        self.take_events();
        if msg.is_empty() {
            return;
        }
        if !self.armed {
            self.last_tx = format!("Not sent (not armed): {msg}");
            self.slots.insert(idx, 'F');
            return;
        }
        let b = Burst {
            mode: self.s.mode,
            msg: msg.clone(),
            dial_hz: self.eng.cfg.dial_hz,
            audio_hz: if beacon {
                self.beacon.audio_hz()
            } else {
                self.eng.cfg.tx_hz
            },
            slot_start: ss,
            now,
        };
        let out = self.s.out.clone();
        let audit = Some(self.audit.clone());
        let job = Job::start(move || burst::start(&out, &b, audit));
        self.running = Some(Running {
            session: None,
            starting: job.0,
            slot: ss,
            msg,
            beacon,
            chosen,
        });
    }

    /// Everything of one frame but the drawing.
    pub(super) fn step(&mut self, now: f64, cx: &PanelCtx<'_>, decodes: &[Decode]) {
        let c = &mut self.eng.cfg;
        c.my_call = cx.station.callsign.clone();
        c.my_grid = self.s.grid.clone();
        c.mode = self.s.mode;
        c.dial_hz = cx.center + cx.offset;
        let active = self.eng.active();
        let c = &mut self.eng.cfg;
        if !active {
            c.tx_hz = self.s.qso.tx_hz;
        }
        c.auto_seq = self.s.qso.auto_seq;
        c.hold = self.s.qso.hold;
        c.cq_mod = self.s.qso.cq_mod.clone();
        c.contest = self.s.qso.contest;
        c.my_exch = self.s.qso.my_exch.clone();
        self.beacon.cfg = WsprBeaconConfig {
            my_call: cx.station.callsign.clone(),
            my_grid: self.s.grid.clone(),
            ..self.s.beacon.clone()
        };
        self.s.out.safety.callsign = cx.station.callsign.clone();
        {
            let mut h = self.hub.borrow_mut();
            h.my_grid = self.s.grid.clone();
            if h.log_version != self.worked_version {
                self.worked = WorkedIndex::build(&h.log);
                self.worked_version = h.log_version;
            }
        }
        self.take_decodes(now, decodes);
        self.take_events();
        self.end_of_burst();
        if !self.armed
            && let Some(Running {
                session: Some(s), ..
            }) = &mut self.running
            && s.running()
        {
            s.stop();
        }
        self.schedule(now);
        if !self.beacon.stop_reason().is_empty() && !self.beacon.active() {
            self.status = format!("Beacon stopped after {}", self.beacon.stop_reason());
        }
    }
}

impl Panel for OperatePanel {
    fn id(&self) -> &'static str {
        "ham_operate"
    }
    fn title(&self) -> &str {
        "Operate (FT8, FT4 ...)"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Ham
    }
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        let decodes = cx.new_decodes;
        self.step(now_utc(), cx, decodes);
    }
    fn section_ui(&mut self, section: &str, ui: &mut Ui, cx: &mut PanelCtx<'_>) -> bool {
        if section != "header" {
            return false;
        }
        self.header_ui(ui, cx);
        true
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        self.page_ui(ui, cx);
        if self.eng.active()
            || self.running.is_some()
            || self.beacon.active()
            || !self.chosen.is_empty()
        {
            ui.ctx()
                .request_repaint_after(std::time::Duration::from_millis(250));
        }
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.s).ok()
    }
    fn load(&mut self, saved: &str) {
        self.s = load_json(saved);
        self.s.out.safety.radio_output = false;
        self.eng = QsoEngine::new(self.s.qso.clone());
    }
}

/// "hhmmss" of a UTC time.
pub(super) fn hhmmss(utc: f64) -> String {
    let s = utc.rem_euclid(86_400.0) as u32;
    format!("{:02}{:02}{:02}", s / 3600, s / 60 % 60, s % 60)
}

/// "hh:mm:ss" of a UTC time.
pub(super) fn hhmm_of(utc: f64) -> String {
    let s = utc.rem_euclid(86_400.0) as u32;
    format!("{:02}:{:02}:{:02}", s / 3600, s / 60 % 60, s % 60)
}

/// The mode id of a slot mode, for the receiver.
pub(super) fn mode_id(m: SlotMode) -> ModeId {
    onair_modes::registry::lookup(m.mode_id()).map_or(ModeId("ft8"), |d| d.info.id)
}
