// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Default for ScanSettings {
    fn default() -> Self {
        ScanSettings {
            squelch_db: 10.0,
            dwell_s: 0.3,
            hang_s: 2.0,
            settle_s: 0.05,
            settle_frames: 1,
            max_hold_s: 0.0,
            bandwidth_hz: 12_500.0,
            priority_every_s: 0.0,
            auto_lockout: true,
            tune_timeout_s: 1.0,
            stop_on_hit: false,
            proof_wait_s: 0.0,
        }
    }
}

impl ScanSettings {
    /// The settings with bad values replaced by the defaults or limits.
    pub fn checked(&self) -> ScanSettings {
        let d = ScanSettings::default();
        let pick = |v: f64, def: f64, lo: f64, hi: f64| {
            if v.is_finite() { v.clamp(lo, hi) } else { def }
        };
        ScanSettings {
            squelch_db: pick(self.squelch_db, d.squelch_db, 0.0, 100.0),
            dwell_s: pick(self.dwell_s, d.dwell_s, 0.01, 60.0),
            hang_s: pick(self.hang_s, d.hang_s, 0.0, 600.0),
            settle_s: pick(self.settle_s, d.settle_s, 0.0, 10.0),
            settle_frames: self.settle_frames.min(50),
            max_hold_s: pick(self.max_hold_s, 0.0, 0.0, 86_400.0),
            bandwidth_hz: pick(self.bandwidth_hz, d.bandwidth_hz, 100.0, 50e6),
            priority_every_s: pick(self.priority_every_s, 0.0, 0.0, 3600.0),
            auto_lockout: self.auto_lockout,
            tune_timeout_s: pick(self.tune_timeout_s, d.tune_timeout_s, 0.05, 30.0),
            stop_on_hit: self.stop_on_hit,
            proof_wait_s: pick(self.proof_wait_s, 0.0, 0.0, 600.0),
        }
    }
}

impl Phase {
    pub fn name(self) -> &'static str {
        match self {
            Phase::Idle => "stopped",
            Phase::Tuning => "tuning",
            Phase::Settling => "settling",
            Phase::Listening => "listening",
            Phase::Open => "signal",
            Phase::AllLocked => "all channels locked out",
        }
    }
}

/// A monotonic clock that starts at 0.
pub fn steady_clock() -> Clock {
    let t0 = std::time::Instant::now();
    Arc::new(move || t0.elapsed().as_secs_f64())
}

impl ScanHandle {
    /// Send a command; false when the queue is full.
    pub fn send(&self, c: ScanCmd) -> bool {
        self.cmd.try_send(c).is_ok()
    }
    /// The latest status (a copy).
    pub fn status(&self) -> ScanStatus {
        self.status.lock().map(|s| s.clone()).unwrap_or_default()
    }
    /// The events since the last call (at most `max`).
    pub fn take_events(&self, max: usize) -> Vec<ScanEvent> {
        self.events.try_iter().take(max).collect()
    }
    /// A copy of the lockout book (to save it).
    pub fn lockouts(&self) -> LockoutBook {
        self.lockouts.lock().map(|b| b.clone()).unwrap_or_default()
    }
}

impl ScannerTap {
    /// The tap and its handle, with the steady clock.
    pub fn new() -> (ScannerTap, ScanHandle) {
        ScannerTap::with_clock(steady_clock())
    }
    pub fn with_clock(clock: Clock) -> (ScannerTap, ScanHandle) {
        let (cmd_tx, cmd_rx) = crossbeam_channel::bounded(CMD_QUEUE);
        let (ev_tx, ev_rx) = crossbeam_channel::bounded(EVENT_QUEUE);
        let shared = Arc::new(Mutex::new(ScanStatus::default()));
        let shared_book = Arc::new(Mutex::new(LockoutBook::default()));
        let t0 = clock();
        let tap = ScannerTap {
            clock,
            cmd_rx,
            ev_tx,
            shared: shared.clone(),
            shared_book: shared_book.clone(),
            settings: ScanSettings::default(),
            channels: Vec::new(),
            idx: 0,
            pos: usize::MAX,
            prio_next: 0,
            state: State::Idle,
            held: false,
            hold: None,
            open_hit: OpenHit::default(),
            book: LockoutBook::default(),
            book_dirty: false,
            prio: PriorityClock::default(),
            tuning: None,
            before: None,
            want_mode: None,
            status: ScanStatus::default(),
            wall0_ms: wall_now() * 1000.0,
            t0,
            dropped_events: 0,
        };
        let h = ScanHandle {
            cmd: cmd_tx,
            events: ev_rx,
            status: shared,
            lockouts: shared_book,
        };
        (tap, h)
    }
    pub(super) fn now_ms(&self, now: f64) -> i64 {
        (self.wall0_ms + (now - self.t0) * 1000.0) as i64
    }
    pub(super) fn emit(&mut self, e: ScanEvent) {
        if self.ev_tx.try_send(e).is_err() {
            self.dropped_events += 1;
        }
    }
    /// The work of `Tap::event`, with the commands put into `out` (the
    /// tests read them there).
    pub fn step(&mut self, ev: &TapEvent<'_>, out: &mut Vec<Command>) {
        let now = (self.clock)();
        for c in self.cmd_rx.try_iter().take(CMD_QUEUE).collect::<Vec<_>>() {
            self.command(c, now, out);
        }
        match ev {
            TapEvent::Tuned(t) => self.on_tuned(t, now, out),
            TapEvent::Spectrum { db, tuning } => self.on_spectrum(db, tuning, now, out),
            TapEvent::Decode(d) => self.on_decode(d),
            TapEvent::Status(s) => self.on_status(s),
            TapEvent::Stopped => {}
            _ => {}
        }
        self.poll(now, out);
        self.publish(now);
    }
    fn command(&mut self, c: ScanCmd, now: f64, out: &mut Vec<Command>) {
        match c {
            ScanCmd::Start { channels, settings } => {
                self.close_hit(now);
                self.settings = settings.checked();
                self.channels = channels
                    .into_iter()
                    .filter(|c| c.freq_hz.is_finite() && c.freq_hz > 0.0)
                    .collect();
                self.status.note.clear();
                if self.channels.is_empty() {
                    self.status.note = "the list has no channels".into();
                    self.state = State::Idle;
                    return;
                }
                if matches!(self.state, State::Idle) {
                    self.before = self.tuning;
                }
                self.status.passes = 0;
                self.prio.configure(self.settings.priority_every_s, now);
                self.held = false;
                self.idx = usize::MAX;
                self.pos = usize::MAX; // the first `advance` gives 0
                self.advance(now, out);
            }
            ScanCmd::Stop => self.stop(now, out),
            ScanCmd::Hold => self.held = true,
            ScanCmd::Resume => {
                self.held = false;
                if self.settings.stop_on_hit && self.hold.is_some() {
                    self.close_hit(now);
                    self.advance(now, out);
                }
            }
            ScanCmd::Skip => {
                if !matches!(self.state, State::Idle) {
                    self.close_hit(now);
                    self.advance(now, out);
                }
            }
            ScanCmd::Lock {
                freq_hz,
                kind,
                seconds,
            } => {
                match kind {
                    LockKind::Timed => self.book.lock_timed(freq_hz, now, seconds),
                    LockKind::None => self.book.unlock(freq_hz),
                    _ => self.book.lock_perm(freq_hz),
                }
                self.book_dirty = true;
                let here = self.current().is_some_and(|c| c.key() == freq_hz);
                if here && kind != LockKind::None && !matches!(self.state, State::Idle) {
                    self.close_hit(now);
                    self.advance(now, out);
                }
            }
            ScanCmd::Unlock(f) => {
                self.book.unlock(f);
                self.book_dirty = true;
            }
            ScanCmd::ClearLockouts => {
                self.book.clear();
                self.book_dirty = true;
            }
            ScanCmd::LoadLockouts(b) => {
                self.book = b;
                self.book_dirty = true;
            }
            ScanCmd::Settings(s) => {
                self.settings = s.checked();
                self.prio.configure(self.settings.priority_every_s, now);
            }
        }
    }
    pub(super) fn current(&self) -> Option<&Channel> {
        self.channels.get(self.idx)
    }
    fn stop(&mut self, now: f64, out: &mut Vec<Command>) {
        if matches!(self.state, State::Idle) {
            return;
        }
        self.close_hit(now);
        self.state = State::Idle;
        self.held = false;
        if let Some(b) = self.before.take() {
            if self.tuning.is_some_and(|t| t.mode != b.mode) {
                out.push(Command::SetMode(b.mode));
            }
            out.push(Command::SetCenter(b.center));
            out.push(Command::SetOffset(b.offset));
        }
    }
    /// Go to the next channel: a due priority channel, else the next one that
    /// is not locked out.
    pub(super) fn advance(&mut self, now: f64, out: &mut Vec<Command>) {
        self.hold = None;
        let n = self.channels.len();
        if n == 0 {
            self.state = State::Idle;
            return;
        }
        if self.prio.due(now) {
            self.prio.visited(now);
            let pr: Vec<usize> = (0..n)
                .filter(|&i| {
                    self.channels[i].priority && !self.book.is_locked(self.channels[i].key(), now)
                })
                .collect();
            if !pr.is_empty() {
                let i = pr[self.prio_next % pr.len()];
                self.prio_next = self.prio_next.wrapping_add(1);
                if i != self.idx {
                    // the normal order goes on after the visit (`pos` stays)
                    self.tune(i, now, out);
                    return;
                }
            }
        }
        let first = self.pos >= n;
        for k in 0..n {
            let i = if first { k } else { (self.pos + 1 + k) % n };
            if !first && i == 0 {
                self.status.passes += 1;
                let p = self.status.passes;
                self.emit(ScanEvent::Pass(p));
            }
            if !self.book.is_locked(self.channels[i].key(), now) {
                self.pos = i;
                self.tune(i, now, out);
                return;
            }
        }
        self.state = State::AllLocked { since: now };
    }
    pub(super) fn tune(&mut self, i: usize, now: f64, out: &mut Vec<Command>) {
        self.idx = i;
        let ch = self.channels[i].clone();
        let mut mode = self.tuning.map(|t| t.mode);
        if !ch.mode.is_empty() {
            let m = ModeId::intern(&ch.mode);
            if mode != Some(m) {
                out.push(Command::SetMode(m));
                mode = Some(m);
            }
        }
        self.want_mode = mode;
        let (center, offset) = self.place(ch.freq_hz);
        if self.tuning.is_none_or(|t| (t.center - center).abs() >= 0.5) {
            out.push(Command::SetCenter(center));
        }
        out.push(Command::SetOffset(offset));
        self.state = State::Tuning {
            since: now,
            center,
            offset,
            retried: false,
        };
    }
    /// The centre and offset for a channel: keep the centre when the
    /// channel fits inside the band (away from the edges and the DC spike).
    pub(super) fn place(&self, f: Hz) -> (Hz, Hz) {
        let bw = self.settings.bandwidth_hz;
        match self.tuning {
            Some(t) if t.source_rate > 0.0 => {
                let d = f - t.center;
                let edge = t.source_rate * 0.4 - bw / 2.0;
                if d.abs() <= edge && d.abs() >= bw.max(t.source_rate * 0.01) {
                    return (t.center, d);
                }
                let shift = t.source_rate * 0.25;
                let c = (f - shift).max(0.0);
                (c, f - c)
            }
            _ => (f, 0.0),
        }
    }
}
