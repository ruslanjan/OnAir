// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The QSO auto-sequence (`QsoEngine` of `core/src/ham/ham.cpp`): CQ, the
//! reply with the grid, the reports, RR73 and 73, the retries, the
//! watchdog and the log record of a finished QSO.

use super::*;

/// The configuration of the engine.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct QsoConfig {
    pub my_call: String,
    pub my_grid: String,
    pub mode: SlotMode,
    /// Transmit in the even slots (a station answered is on the other parity).
    pub tx_even: bool,
    pub auto_seq: bool,
    /// Hold the TX frequency: a call to a station does not move it to theirs.
    pub hold: bool,
    /// The TX audio frequency, Hz.
    pub tx_hz: f64,
    /// The dial frequency: written to each logged QSO.
    pub dial_hz: f64,
    /// Transmissions of one message without an answer before the call is given up.
    pub retry_limit: u32,
    /// No operator action for this long, s: halt (0: off).
    pub watchdog_s: f64,
    /// "DX", "POTA", "TEST" ...: "CQ DX K1ABC FN42"; "" the plain CQ.
    pub cq_mod: String,
    /// 0 none, 1 ARRL Field Day ("6A WI"), 2 ARRL RTTY Roundup ("579 MA").
    pub contest: u8,
    /// My exchange in that contest.
    pub my_exch: String,
}

impl Default for QsoConfig {
    fn default() -> Self {
        QsoConfig {
            my_call: String::new(),
            my_grid: String::new(),
            mode: SlotMode::Ft8,
            tx_even: true,
            auto_seq: true,
            hold: false,
            tx_hz: 1500.0,
            dial_hz: 0.0,
            retry_limit: 4,
            watchdog_s: 360.0,
            cq_mod: String::new(),
            contest: 0,
            my_exch: String::new(),
        }
    }
}

/// The step of the sequence.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum QsoState {
    #[default]
    Idle,
    Cq,
    Tx1Grid,
    Tx2Report,
    Tx3RReport,
    Tx4Rr73,
    Tx5Bye,
}

impl QsoState {
    /// The text of the state line.
    pub fn text(self) -> &'static str {
        match self {
            QsoState::Idle => "Idle",
            QsoState::Cq => "Calling CQ",
            QsoState::Tx1Grid => "Calling: sent grid",
            QsoState::Tx2Report => "Sent report",
            QsoState::Tx3RReport => "Sent R-report",
            QsoState::Tx4Rr73 => "Sent RR73",
            QsoState::Tx5Bye => "Sent 73",
        }
    }
    /// 0 idle, 1 CQ, 2 Tx1 .. 6 Tx5 (the lit step of the sequence row).
    pub fn step(self) -> usize {
        self as usize
    }
}

/// A finished QSO, for the log.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct QsoRecord {
    pub call: String,
    pub grid: String,
    pub mode: String,
    pub rst_sent: String,
    pub rst_rcvd: String,
    pub my_call: String,
    pub my_grid: String,
    pub stx: String,
    pub srx: String,
    pub contest_id: String,
    pub freq_hz: f64,
    pub start_utc: f64,
    pub end_utc: f64,
}

impl QsoRecord {
    /// The record as a log entry.
    pub fn to_log(&self) -> crate::adif::LogQso {
        crate::adif::LogQso {
            call: self.call.clone(),
            grid: self.grid.clone(),
            mode: self.mode.clone(),
            band: crate::band::band_name_for(self.freq_hz).to_owned(),
            freq_hz: self.freq_hz,
            start_utc: self.start_utc,
            end_utc: self.end_utc,
            rst_sent: self.rst_sent.clone(),
            rst_rcvd: self.rst_rcvd.clone(),
            my_call: self.my_call.clone(),
            my_grid: self.my_grid.clone(),
            stx: self.stx.clone(),
            srx: self.srx.clone(),
            contest_id: self.contest_id.clone(),
            ..Default::default()
        }
    }
}

/// What the engine tells the app.
#[derive(Debug, Clone, PartialEq)]
pub enum QsoEvent {
    /// A QSO is complete: log it.
    Logged(Box<QsoRecord>),
    /// No operator action for too long: TX halted.
    Watchdog,
    /// No answer after the retries: the call was given up.
    Retries,
}

/// The auto-sequence. Events (logged QSOs, watchdog) collect in a list
/// that the app takes with [`QsoEngine::take_events`].
#[derive(Debug, Clone, Default)]
pub struct QsoEngine {
    pub cfg: QsoConfig,
    s: QsoState,
    dx: String,
    dx_grid: String,
    rst_rcvd: String,
    rcvd_exch: String,
    dx_snr: i32,
    sent_count: u32,
    last_user: f64,
    start_utc: f64,
    now_utc: f64,
    resume_cq: bool,
    wd: bool,
    logged: bool,
    last_dx: String,
    last_dx_until: f64,
    events: Vec<QsoEvent>,
}

impl QsoEngine {
    pub fn new(cfg: QsoConfig) -> Self {
        QsoEngine {
            cfg,
            ..Default::default()
        }
    }
    pub fn state(&self) -> QsoState {
        self.s
    }
    pub fn dx_call(&self) -> &str {
        &self.dx
    }
    pub fn dx_grid(&self) -> &str {
        &self.dx_grid
    }
    pub fn active(&self) -> bool {
        self.s != QsoState::Idle
    }
    pub fn watchdog_hit(&self) -> bool {
        self.wd
    }
    /// The events since the last call.
    pub fn take_events(&mut self) -> Vec<QsoEvent> {
        std::mem::take(&mut self.events)
    }
    /// The operator did something: the watchdog starts again.
    pub fn user_action(&mut self, now: f64) {
        self.last_user = now;
    }

    fn period(&self) -> f64 {
        self.cfg.mode.period()
    }

    pub fn start_cq(&mut self, now: f64) {
        self.s = QsoState::Cq;
        self.resume_cq = true;
        self.dx.clear();
        self.sent_count = 0;
        self.wd = false;
        self.last_user = now;
        self.now_utc = now;
    }

    /// Call a station heard in the slot that starts at `their_slot` on `their_hz`.
    pub fn call_station(
        &mut self,
        now: f64,
        call: &str,
        grid: &str,
        snr: i32,
        their_slot: f64,
        their_hz: f64,
    ) {
        if call.trim().is_empty() || up(call) == up(&self.cfg.my_call) {
            return;
        }
        self.dx = up(call);
        self.dx_grid = up(grid);
        self.dx_snr = snr;
        self.rst_rcvd.clear();
        self.s = QsoState::Tx1Grid;
        self.resume_cq = false;
        self.sent_count = 0;
        self.wd = false;
        self.logged = false;
        self.last_user = now;
        self.now_utc = now;
        self.start_utc = now;
        self.cfg.tx_even = !slot_even(their_slot, self.period());
        if !self.cfg.hold && their_hz > 0.0 {
            self.cfg.tx_hz = their_hz;
        }
    }

    /// Halt TX: back to idle, nothing is sent.
    pub fn halt(&mut self) {
        self.s = QsoState::Idle;
        self.dx.clear();
        self.sent_count = 0;
        self.resume_cq = false;
        self.last_dx.clear();
        self.last_dx_until = 0.0;
    }

    fn finish(&mut self, slot: f64) {
        // remember the station for a few slots: a repeated R-report (our RR73 was not copied) gets the RR73 again
        self.last_dx = std::mem::take(&mut self.dx);
        self.last_dx_until = slot + 4.0 * self.period();
        self.s = if self.resume_cq {
            QsoState::Cq
        } else {
            QsoState::Idle
        };
        self.sent_count = 0;
    }

    fn done(&mut self) {
        self.s = if self.resume_cq {
            QsoState::Cq
        } else {
            QsoState::Idle
        };
        self.dx.clear();
        self.sent_count = 0;
    }

    fn log_qso(&mut self, now: f64) {
        if self.logged {
            return;
        }
        self.logged = true;
        let mut q = QsoRecord {
            call: self.dx.clone(),
            grid: self.dx_grid.clone(),
            mode: self.cfg.mode.name().into(),
            rst_sent: report_text(self.dx_snr),
            rst_rcvd: self.rst_rcvd.clone(),
            my_call: up(&self.cfg.my_call),
            my_grid: up(&self.cfg.my_grid),
            start_utc: if self.start_utc > 0.0 {
                self.start_utc
            } else {
                now
            },
            end_utc: now,
            freq_hz: self.cfg.dial_hz,
            ..Default::default()
        };
        if self.cfg.contest != 0 {
            // Field Day has no RST; RTTY Roundup starts with one
            let rtty = self.cfg.contest == 2;
            let split = |e: &str| -> (String, String) {
                let w: Vec<String> = up(e).split_whitespace().map(str::to_owned).collect();
                if rtty && !w.is_empty() {
                    (w[0].clone(), w[1..].join(" "))
                } else {
                    (String::new(), w.join(" "))
                }
            };
            (q.rst_sent, q.stx) = split(&self.cfg.my_exch);
            (q.rst_rcvd, q.srx) = split(&self.rcvd_exch);
            q.contest_id = if rtty { "ARRL-RTTY" } else { "ARRL-FD" }.into();
        }
        self.events.push(QsoEvent::Logged(Box::new(q)));
    }

    /// The other parity than the slot of `slot`.
    fn answer_parity(&mut self, slot: f64) {
        self.cfg.tx_even = !slot_even(slot, self.period());
    }

    /// A decoded message (any; the engine ignores what is not for it).
    pub fn on_decode(&mut self, now: f64, msg: &str, snr: i32, slot: f64) {
        use MsgKind as K;
        self.now_utc = now;
        if !self.cfg.auto_seq {
            return;
        }
        let m = parse_message(msg);
        if m.to != up(&self.cfg.my_call) || m.from.is_empty() {
            return;
        }
        // the station of the QSO just finished repeats its R-report: it did not copy our RR73
        if matches!(self.s, QsoState::Cq | QsoState::Idle)
            && !self.last_dx.is_empty()
            && m.from == self.last_dx
            && matches!(m.kind, K::RReport | K::RExch)
            && slot <= self.last_dx_until
        {
            self.dx = std::mem::take(&mut self.last_dx);
            self.s = QsoState::Tx4Rr73;
            self.sent_count = 0;
            self.answer_parity(slot);
            return;
        }
        if self.s == QsoState::Idle {
            return;
        }
        if self.s == QsoState::Cq {
            let contest_call = self.cfg.contest != 0 && m.kind == K::Exch;
            if contest_call || matches!(m.kind, K::Grid | K::Report) {
                self.dx = m.from.clone();
                self.dx_grid = m.grid.clone();
                self.dx_snr = snr;
                self.sent_count = 0;
                self.logged = false;
                self.start_utc = now;
                self.rst_rcvd.clear();
                self.last_dx.clear();
                self.answer_parity(slot);
                if contest_call {
                    self.rcvd_exch = m.exch.clone();
                    self.s = QsoState::Tx3RReport;
                } else if m.kind == K::Grid {
                    self.s = QsoState::Tx2Report;
                } else {
                    self.rst_rcvd = report_text(m.report);
                    self.s = QsoState::Tx3RReport;
                }
            }
            return;
        }
        if m.from != self.dx {
            return;
        }
        if self.cfg.contest != 0 {
            match (self.s, m.kind) {
                (QsoState::Tx1Grid, K::RExch | K::Exch) => {
                    self.rcvd_exch = m.exch.clone();
                    self.dx_snr = snr;
                    self.log_qso(now);
                    self.s = QsoState::Tx4Rr73;
                    self.sent_count = 0;
                    return;
                }
                (QsoState::Tx3RReport, K::Rr73 | K::Rrr | K::Bye73) => {
                    self.log_qso(now);
                    self.finish(slot);
                    return;
                }
                (QsoState::Tx3RReport, K::Exch) => {
                    self.rcvd_exch = m.exch.clone();
                    self.sent_count = 0;
                    return;
                }
                _ => {}
            }
        }
        match (self.s, m.kind) {
            (QsoState::Tx1Grid, K::Report) => {
                self.dx_snr = snr;
                self.rst_rcvd = report_text(m.report);
                self.s = QsoState::Tx3RReport;
                self.sent_count = 0;
            }
            (QsoState::Tx1Grid, K::RReport) | (QsoState::Tx2Report, K::RReport) => {
                if self.s == QsoState::Tx1Grid {
                    self.dx_snr = snr;
                }
                self.rst_rcvd = report_text(m.report);
                self.log_qso(now);
                self.s = QsoState::Tx4Rr73;
                self.sent_count = 0;
            }
            (QsoState::Tx1Grid | QsoState::Tx3RReport, K::Rr73 | K::Rrr) => {
                self.log_qso(now);
                self.s = QsoState::Tx5Bye;
                self.sent_count = 0;
            }
            (QsoState::Tx1Grid | QsoState::Tx3RReport, K::Bye73)
            | (QsoState::Tx2Report, K::Rr73 | K::Rrr | K::Bye73) => {
                self.log_qso(now);
                self.done();
            }
            // they call again: our report was not copied
            (QsoState::Tx2Report, K::Grid) => self.sent_count = 0,
            // they repeat their report: our R-report was not copied
            (QsoState::Tx3RReport, K::Report) => {
                self.dx_snr = snr;
                self.rst_rcvd = report_text(m.report);
                self.sent_count = 0;
            }
            (QsoState::Tx4Rr73, K::Bye73) => self.done(),
            (QsoState::Tx4Rr73, K::RReport) => self.sent_count = 0,
            _ => {}
        }
    }

    /// The message to send in the slot that starts at `slot`, or "" when
    /// nothing is due (idle, the other parity, the watchdog, no retries left).
    pub fn message_for_slot(&mut self, slot: f64) -> String {
        if self.s == QsoState::Idle {
            return String::new();
        }
        self.now_utc = self.now_utc.max(slot);
        if self.cfg.watchdog_s > 0.0 && self.now_utc - self.last_user > self.cfg.watchdog_s {
            self.halt();
            self.wd = true;
            self.events.push(QsoEvent::Watchdog);
            return String::new();
        }
        if slot_even(slot, self.period()) != self.cfg.tx_even {
            return String::new();
        }
        let me = self.cfg.my_call.clone();
        if self.s != QsoState::Cq && self.sent_count >= self.cfg.retry_limit {
            self.events.push(QsoEvent::Retries);
            if self.resume_cq {
                self.s = QsoState::Cq;
                self.dx.clear();
                self.sent_count = 0;
                return msg_cq_mod(&self.cfg.cq_mod, &me, &self.cfg.my_grid);
            }
            self.halt();
            return String::new();
        }
        let c = &self.cfg;
        match self.s {
            QsoState::Cq => msg_cq_mod(&c.cq_mod, &me, &c.my_grid),
            QsoState::Tx1Grid if c.contest != 0 => msg_exch(&self.dx, &me, &c.my_exch, false),
            QsoState::Tx1Grid => msg_grid(&self.dx, &me, &c.my_grid),
            QsoState::Tx2Report => msg_report(&self.dx, &me, self.dx_snr, false),
            QsoState::Tx3RReport if c.contest != 0 => msg_exch(&self.dx, &me, &c.my_exch, true),
            QsoState::Tx3RReport => msg_report(&self.dx, &me, self.dx_snr, true),
            QsoState::Tx4Rr73 if c.mode.uses_rrr() => msg_rrr(&self.dx, &me),
            QsoState::Tx4Rr73 => msg_rr73(&self.dx, &me),
            QsoState::Tx5Bye => msg_73(&self.dx, &me),
            QsoState::Idle => String::new(),
        }
    }

    /// The message of the next own slot after `now`, without changing the engine.
    pub fn preview(&self, now: f64) -> (f64, String) {
        let p = self.period();
        let mut nx = slot_index(now, p) + 1;
        if slot_even(slot_start(nx, p), p) != self.cfg.tx_even {
            nx += 1;
        }
        let at = slot_start(nx, p);
        let mut cp = self.clone();
        (at, cp.message_for_slot(at))
    }

    /// The transmission of the slot `slot` was made: counts the retry,
    /// finishes after RR73 (FT modes) or 73.
    pub fn tx_sent(&mut self, slot: f64) {
        if self.s == QsoState::Tx5Bye || (self.s == QsoState::Tx4Rr73 && !self.cfg.mode.uses_rrr())
        {
            self.finish(slot);
            return;
        }
        if self.s != QsoState::Cq {
            self.sent_count += 1;
        }
    }
}
