// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The scanner: an engine tap that steps through the channels of a scan
//! list (C++ `scan/`, the retune-and-listen part of `fastscan/hunt.cpp`
//! and the channel loop of `engine/scanner.cpp`).
//!
//! Per channel:
//! 1. **Tune.** A channel inside the source's band moves only the offset
//!    (fast). A channel outside it retunes the centre to a quarter of the
//!    rate below the channel (away from the DC spike). A channel with its own
//!    mode sends `SetMode` first.
//! 2. **Settle.** Wait for the `Tuned` event, then `settle_s` and the first
//!    `settle_frames` spectrum frames of the new frequency.
//! 3. **Listen.** Each spectrum frame gives the channel level: the mean power
//!    of the bins inside the channel width, against the median of the frame
//!    (the floor). The squelch opens when the level is `squelch_db` or more
//!    above the floor. A closed channel is left after `dwell_s`.
//! 4. **Hold.** An open channel is held while the signal stays (3 dB of
//!    hysteresis) and for `hang_s` after it went. A decode or a receiver lock
//!    during the hold is the "proof" of the hit.
//! 5. **Log.** The closed hit goes to the hit log; an open with no proof
//!    counts towards the automatic lockout ([`LockoutBook`]).
//!
//! The tap never blocks: the panel sends [`ScanCmd`]s through a bounded
//! queue and reads [`ScanStatus`] and [`ScanEvent`]s.

use crate::hitlog::{HitRecord, OpenHit};
use crate::lists::{Channel, PriorityClock};
use crate::lockout::{LockKind, LockRow, LockoutBook};
use crate::util::{unix_of, wall_now};
use onair_core::{Decode, Hz, ModeId, RxStatus};
use onair_engine::{Command, Tap, TapCtx, TapEvent, TapMask, Tuning};
use serde::{Deserialize, Serialize};
use std::sync::{Arc, Mutex};

/// The scanner settings.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ScanSettings {
    /// Squelch: dB above the floor of the spectrum frame.
    pub squelch_db: f64,
    /// Time on a closed channel before the next one, seconds.
    pub dwell_s: f64,
    /// Time an open channel is held after the signal went, seconds.
    pub hang_s: f64,
    /// Wait after the tune is confirmed, seconds.
    pub settle_s: f64,
    /// Spectrum frames dropped after the settle time.
    pub settle_frames: u32,
    /// Longest hold of one channel (0: no limit).
    pub max_hold_s: f64,
    /// Width of a channel for the level, Hz.
    pub bandwidth_hz: f64,
    /// Visit a priority channel this often (0: never).
    pub priority_every_s: f64,
    /// Lock a channel that opens three times with no proof.
    pub auto_lockout: bool,
    /// Go on when no `Tuned` event comes in this time.
    pub tune_timeout_s: f64,
    /// Stay on a hit until the user resumes (in place of the hang).
    pub stop_on_hit: bool,
}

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
        }
    }
}

/// What the panel asks of the scanner.
#[derive(Debug, Clone)]
pub enum ScanCmd {
    /// Scan these channels (in this order) from the first.
    Start {
        channels: Vec<Channel>,
        settings: ScanSettings,
    },
    /// Stop, close the open hit, tune back to where the engine was.
    Stop,
    /// Stay on the present channel.
    Hold,
    Resume,
    /// Go to the next channel now.
    Skip,
    /// Lock a frequency (whole Hz). `Timed` needs `seconds`.
    Lock {
        freq_hz: i64,
        kind: LockKind,
        seconds: f64,
    },
    Unlock(i64),
    ClearLockouts,
    /// Change the settings while scanning.
    Settings(ScanSettings),
    /// Replace the lockout book (a saved one).
    LoadLockouts(LockoutBook),
}

/// What the scanner is doing.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Phase {
    #[default]
    Idle,
    Tuning,
    Settling,
    Listening,
    /// The squelch is open (or in its hang time).
    Open,
    /// Every channel is locked out.
    AllLocked,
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

/// The state the panel shows.
#[derive(Debug, Clone, Default)]
pub struct ScanStatus {
    pub running: bool,
    pub held: bool,
    pub phase: Phase,
    pub index: usize,
    pub total: usize,
    pub channel: Option<Channel>,
    /// Channel level, floor and their difference of the last frame, dB.
    pub level_db: f64,
    pub floor_db: f64,
    pub snr_db: f64,
    pub passes: u64,
    pub hits: u64,
    /// Locked frequencies (at most 1000).
    pub locks: Vec<LockRow>,
    /// The tuning before the scan started.
    pub before: Option<Tuning>,
    pub note: String,
}

/// Things that happened, for the panel's log.
#[derive(Debug, Clone, PartialEq)]
pub enum ScanEvent {
    /// The squelch opened on a channel.
    Opened { freq_hz: Hz, snr_db: f64 },
    /// A hit ended (the record has its duration).
    Hit(HitRecord),
    /// A channel was locked out automatically.
    AutoLocked(i64),
    /// One pass over the list ended.
    Pass(u64),
}

/// A clock in seconds (monotonic in normal use; a fake one in the tests).
pub type Clock = Arc<dyn Fn() -> f64 + Send + Sync>;

/// A monotonic clock that starts at 0.
pub fn steady_clock() -> Clock {
    let t0 = std::time::Instant::now();
    Arc::new(move || t0.elapsed().as_secs_f64())
}

/// The panel's side of the scanner.
#[derive(Clone)]
pub struct ScanHandle {
    cmd: crossbeam_channel::Sender<ScanCmd>,
    events: crossbeam_channel::Receiver<ScanEvent>,
    status: Arc<Mutex<ScanStatus>>,
    lockouts: Arc<Mutex<LockoutBook>>,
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

const CMD_QUEUE: usize = 64;
const EVENT_QUEUE: usize = 4096;
/// Hysteresis of the squelch, dB.
const HYSTERESIS_DB: f64 = 3.0;

#[derive(Debug, Clone, Copy)]
enum State {
    Idle,
    Tuning {
        since: f64,
        center: Hz,
        offset: Hz,
        retried: bool,
    },
    Settling {
        since: f64,
    },
    Listening {
        since: f64,
        frames: u32,
        last_frame: f64,
    },
    AllLocked {
        since: f64,
    },
}

#[derive(Debug, Clone)]
struct Hold {
    opened_at: f64,
    last_above: f64,
    proven: bool,
    peak_snr: f64,
}

/// The scanner tap (see the module text).
pub struct ScannerTap {
    clock: Clock,
    cmd_rx: crossbeam_channel::Receiver<ScanCmd>,
    ev_tx: crossbeam_channel::Sender<ScanEvent>,
    shared: Arc<Mutex<ScanStatus>>,
    shared_book: Arc<Mutex<LockoutBook>>,
    settings: ScanSettings,
    channels: Vec<Channel>,
    /// The channel tuned now.
    idx: usize,
    /// The position in the normal order (a priority visit leaves it).
    pos: usize,
    prio_next: usize,
    state: State,
    held: bool,
    hold: Option<Hold>,
    open_hit: OpenHit,
    book: LockoutBook,
    book_dirty: bool,
    prio: PriorityClock,
    tuning: Option<Tuning>,
    before: Option<Tuning>,
    want_mode: Option<ModeId>,
    status: ScanStatus,
    /// Wall time (ms) at clock time 0, for the hit times.
    wall0_ms: f64,
    t0: f64,
    dropped_events: u64,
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

    fn now_ms(&self, now: f64) -> i64 {
        (self.wall0_ms + (now - self.t0) * 1000.0) as i64
    }

    fn emit(&mut self, e: ScanEvent) {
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

    fn current(&self) -> Option<&Channel> {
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
    fn advance(&mut self, now: f64, out: &mut Vec<Command>) {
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

    fn tune(&mut self, i: usize, now: f64, out: &mut Vec<Command>) {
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
    fn place(&self, f: Hz) -> (Hz, Hz) {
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

    fn on_tuned(&mut self, t: &Tuning, now: f64, out: &mut Vec<Command>) {
        self.tuning = Some(*t);
        if let State::Tuning {
            center,
            offset,
            retried,
            ..
        } = self.state
        {
            let ok = (t.center - center).abs() < 1.0 && (t.offset - offset).abs() < 1.0;
            // a mode change may reopen the source at another rate: place again
            if ok && t.source_rate > 0.0 && offset.abs() > t.source_rate * 0.45 && !retried {
                let i = self.idx;
                self.tune(i, now, out);
                if let State::Tuning { retried, .. } = &mut self.state {
                    *retried = true;
                }
                return;
            }
            if ok && self.want_mode.is_none_or(|m| m == t.mode) {
                self.state = State::Settling { since: now };
            }
        }
    }

    fn on_spectrum(&mut self, db: &[f32], t: &Tuning, now: f64, out: &mut Vec<Command>) {
        let State::Listening { since, frames, .. } = self.state else {
            return;
        };
        let Some(ch) = self.current().cloned() else {
            return;
        };
        let Some(m) = channel_level(db, t, ch.freq_hz, self.settings.bandwidth_hz) else {
            return;
        };
        if frames < self.settings.settle_frames {
            self.state = State::Listening {
                since,
                frames: frames + 1,
                last_frame: now,
            };
            return;
        }
        self.state = State::Listening {
            since,
            frames: frames + 1,
            last_frame: now,
        };
        self.status.level_db = m.level_db;
        self.status.floor_db = m.floor_db;
        self.status.snr_db = m.snr_db;
        let thr = ch.squelch_db.unwrap_or(self.settings.squelch_db);
        match &mut self.hold {
            Some(h) => {
                if m.snr_db >= thr - HYSTERESIS_DB {
                    h.last_above = now;
                    h.peak_snr = h.peak_snr.max(m.snr_db);
                }
            }
            None => {
                if m.snr_db >= thr {
                    self.hold = Some(Hold {
                        opened_at: now,
                        last_above: now,
                        proven: false,
                        peak_snr: m.snr_db,
                    });
                    let mode = if ch.mode.is_empty() {
                        t.mode.as_str().to_owned()
                    } else {
                        ch.mode.clone()
                    };
                    self.open_hit.start(HitRecord {
                        at_ms: self.now_ms(now),
                        freq_hz: ch.freq_hz,
                        mode,
                        radio: 0,
                        tags: if ch.name.is_empty() {
                            Vec::new()
                        } else {
                            vec![ch.name.clone()]
                        },
                        ..HitRecord::default()
                    });
                    self.status.hits += 1;
                    self.emit(ScanEvent::Opened {
                        freq_hz: ch.freq_hz,
                        snr_db: m.snr_db,
                    });
                }
            }
        }
        let _ = out;
    }

    fn on_decode(&mut self, d: &Decode) {
        if let Some(h) = self.hold.as_mut() {
            if !h.proven {
                h.proven = true;
                if let Some(r) = self.open_hit.record_mut() {
                    r.proof = crate::util::cut(&d.summary, 300).to_owned();
                    let _ = unix_of(d.time);
                }
            }
        }
    }

    fn on_status(&mut self, s: &RxStatus) {
        if let Some(h) = self.hold.as_mut()
            && s.locked
            && !h.proven
        {
            h.proven = true;
            if let Some(r) = self.open_hit.record_mut()
                && r.proof.is_empty()
            {
                r.proof = if s.text.is_empty() {
                    "receiver lock".into()
                } else {
                    format!("receiver lock: {}", crate::util::cut(&s.text, 200))
                };
            }
        }
    }

    /// The time-driven part: settle, dwell, hang, timeouts.
    fn poll(&mut self, now: f64, out: &mut Vec<Command>) {
        let s = self.settings.clone();
        match self.state {
            State::Idle => {}
            State::Tuning { since, .. } => {
                if now - since >= s.tune_timeout_s {
                    self.status.note = "the engine did not confirm the tune".into();
                    self.state = State::Settling { since: now };
                }
            }
            State::Settling { since } => {
                if now - since >= s.settle_s {
                    self.state = State::Listening {
                        since: now,
                        frames: 0,
                        last_frame: now,
                    };
                }
            }
            State::Listening {
                since, last_frame, ..
            } => match &self.hold {
                Some(h) => {
                    let hang_over = now - h.last_above >= s.hang_s;
                    let too_long = s.max_hold_s > 0.0 && now - h.opened_at >= s.max_hold_s;
                    // no frames for a long time: the hold ends as well
                    let silent = now - last_frame >= s.hang_s + s.tune_timeout_s;
                    if (hang_over && !s.stop_on_hit) || too_long || silent {
                        self.close_hit(now);
                        if !self.held {
                            self.advance(now, out);
                        } else {
                            self.state = State::Listening {
                                since: now,
                                frames: 0,
                                last_frame: now,
                            };
                        }
                    }
                }
                None => {
                    let dwell = now - since >= s.dwell_s;
                    // without spectrum frames the channel is left after the
                    // dwell and the tune timeout
                    let no_frames = now - last_frame >= s.dwell_s + s.tune_timeout_s;
                    if (dwell || no_frames) && !self.held {
                        self.advance(now, out);
                    }
                }
            },
            State::AllLocked { since } => {
                if now - since >= 1.0 {
                    self.advance(now, out);
                }
            }
        }
    }

    fn close_hit(&mut self, now: f64) {
        let Some(h) = self.hold.take() else {
            return;
        };
        let end_ms = self.now_ms(now);
        if let Some(mut r) = self.open_hit.finish(end_ms) {
            r.level_db = (h.peak_snr * 10.0).round() / 10.0;
            let key = r.freq_hz.round() as i64;
            self.emit(ScanEvent::Hit(r));
            if self.settings.auto_lockout {
                if self.book.report_open(key, h.proven, now) {
                    self.emit(ScanEvent::AutoLocked(key));
                }
                self.book_dirty = true;
            }
        }
    }

    fn publish(&mut self, now: f64) {
        self.status.running = !matches!(self.state, State::Idle);
        self.status.held = self.held;
        self.status.phase = match self.state {
            State::Idle => Phase::Idle,
            State::Tuning { .. } => Phase::Tuning,
            State::Settling { .. } => Phase::Settling,
            State::Listening { .. } if self.hold.is_some() => Phase::Open,
            State::Listening { .. } => Phase::Listening,
            State::AllLocked { .. } => Phase::AllLocked,
        };
        self.status.index = self.idx.min(self.channels.len());
        self.status.total = self.channels.len();
        self.status.channel = self.current().cloned();
        self.status.before = self.before;
        if self.book_dirty || self.status.locks.iter().any(|l| l.seconds_left.is_finite()) {
            let mut rows = self.book.rows(now);
            rows.truncate(1000);
            self.status.locks = rows;
        }
        if let Ok(mut g) = self.shared.try_lock() {
            *g = self.status.clone();
        }
        if self.book_dirty
            && let Ok(mut g) = self.shared_book.try_lock()
        {
            *g = self.book.clone();
            self.book_dirty = false;
        }
    }

    /// Events lost because the panel was slow.
    pub fn dropped_events(&self) -> u64 {
        self.dropped_events
    }
}

impl Tap for ScannerTap {
    fn name(&self) -> &str {
        "scanner"
    }
    fn wants(&self) -> TapMask {
        TapMask::SPECTRUM | TapMask::STATUS | TapMask::STATE | TapMask::DECODES
    }
    fn event(&mut self, ev: &TapEvent<'_>, ctx: &mut TapCtx) {
        let mut out = Vec::new();
        self.step(ev, &mut out);
        for c in out {
            ctx.send(c);
        }
    }
}

/// The level of a channel in one spectrum frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ChannelLevel {
    /// Mean power of the bins in the channel, dBFS.
    pub level_db: f64,
    /// Median of the frame, dBFS.
    pub floor_db: f64,
    pub snr_db: f64,
}

/// The level of the channel at `freq_hz`, `bw_hz` wide, in a frame (DC in
/// the middle, bin 0 = centre - rate / 2). None when the channel is outside
/// the frame or the frame is empty.
pub fn channel_level(db: &[f32], t: &Tuning, freq_hz: Hz, bw_hz: Hz) -> Option<ChannelLevel> {
    let n = db.len();
    if n < 4 || !(t.source_rate > 0.0) || !freq_hz.is_finite() {
        return None;
    }
    let bin_hz = t.source_rate / n as f64;
    let start = t.center - t.source_rate / 2.0;
    let pos = |f: f64| (f - start) / bin_hz;
    let lo = pos(freq_hz - bw_hz / 2.0).ceil().max(0.0);
    let hi = pos(freq_hz + bw_hz / 2.0).floor().min(n as f64 - 1.0);
    let (a, b) = if hi >= lo {
        (lo as usize, hi as usize)
    } else {
        let c = pos(freq_hz).round();
        if c < 0.0 || c > n as f64 - 1.0 {
            return None;
        }
        (c as usize, c as usize)
    };
    let mut sum = 0.0f64;
    let mut cnt = 0usize;
    for &v in &db[a..=b] {
        if v.is_finite() {
            sum += 10f64.powf(f64::from(v) / 10.0);
            cnt += 1;
        }
    }
    if cnt == 0 {
        return None;
    }
    let level_db = 10.0 * (sum / cnt as f64).max(1e-30).log10();
    let mut v: Vec<f32> = db.iter().copied().filter(|x| x.is_finite()).collect();
    let mid = v.len() / 2;
    let (_, m, _) = v.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
    let floor_db = f64::from(*m);
    Some(ChannelLevel {
        level_db,
        floor_db,
        snr_db: level_db - floor_db,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicU64, Ordering};

    /// A fake engine: it keeps the tuning, applies the tap's commands and
    /// makes spectrum frames with signals at given frequencies.
    struct Fake {
        tap: ScannerTap,
        h: ScanHandle,
        time: Arc<AtomicU64>,
        tuning: Tuning,
        /// Frequencies with a carrier now.
        signals: Vec<Hz>,
        log: Vec<Command>,
    }

    const RATE: f64 = 2.4e6;
    const BINS: usize = 1024;

    impl Fake {
        fn new() -> Fake {
            let time = Arc::new(AtomicU64::new(0f64.to_bits()));
            let t2 = time.clone();
            let clock: Clock = Arc::new(move || f64::from_bits(t2.load(Ordering::Relaxed)));
            let (tap, h) = ScannerTap::with_clock(clock);
            let tuning = Tuning {
                mode: ModeId("fm"),
                center: 100e6,
                offset: 0.0,
                source_rate: RATE,
                channel_rate: 48e3,
            };
            let mut f = Fake {
                tap,
                h,
                time,
                tuning,
                signals: Vec::new(),
                log: Vec::new(),
            };
            let t = f.tuning;
            f.event(&TapEvent::Tuned(&t));
            f
        }

        fn now(&self) -> f64 {
            f64::from_bits(self.time.load(Ordering::Relaxed))
        }

        fn event(&mut self, ev: &TapEvent<'_>) {
            let mut out = Vec::new();
            self.tap.step(ev, &mut out);
            let before = self.tuning;
            for c in &out {
                match c {
                    Command::SetCenter(f) => self.tuning.center = *f,
                    Command::SetOffset(o) => self.tuning.offset = *o,
                    Command::SetMode(m) => self.tuning.mode = *m,
                    _ => {}
                }
            }
            self.log.extend(out);
            if self.tuning != before {
                let t = self.tuning;
                self.event(&TapEvent::Tuned(&t));
            }
        }

        /// Run for `secs` with a frame every 40 ms.
        fn run(&mut self, secs: f64) {
            let end = self.now() + secs;
            while self.now() < end {
                let t = self.now() + 0.04;
                self.time.store(t.to_bits(), Ordering::Relaxed);
                let mut db = vec![-90.0f32; BINS];
                let bin = RATE / BINS as f64;
                for (i, v) in db.iter_mut().enumerate() {
                    // a little ripple so the median is a real floor
                    *v += ((i * 7919) % 13) as f32 * 0.1;
                }
                for &s in &self.signals {
                    let p = (s - (self.tuning.center - RATE / 2.0)) / bin;
                    if p >= 0.0 && (p as usize) < BINS {
                        for k in p as usize..(p as usize + 4).min(BINS) {
                            db[k] = -60.0;
                        }
                    }
                }
                let tn = self.tuning;
                self.event(&TapEvent::Spectrum {
                    db: &db,
                    tuning: &tn,
                });
            }
        }

        fn freq(&self) -> Hz {
            self.tuning.center + self.tuning.offset
        }
    }

    fn chans(fs: &[f64]) -> Vec<Channel> {
        fs.iter()
            .map(|&f| Channel {
                freq_hz: f,
                mode: String::new(),
                name: String::new(),
                priority: false,
                squelch_db: None,
            })
            .collect()
    }

    fn start(f: &mut Fake, ch: Vec<Channel>, s: ScanSettings) {
        f.h.send(ScanCmd::Start {
            channels: ch,
            settings: s,
        });
        f.run(0.0001);
    }

    #[test]
    fn steps_through_empty_channels_with_the_dwell() {
        let mut f = Fake::new();
        let s = ScanSettings {
            dwell_s: 0.2,
            ..ScanSettings::default()
        };
        start(&mut f, chans(&[100.1e6, 100.2e6, 100.3e6]), s);
        assert_eq!(f.freq(), 100.1e6);
        // inside the band: only the offset moves
        assert!(f.log.iter().all(|c| !matches!(c, Command::SetCenter(_))));
        let mut seen = vec![f.freq()];
        for _ in 0..60 {
            f.run(0.04);
            if *seen.last().unwrap() != f.freq() {
                seen.push(f.freq());
            }
        }
        assert_eq!(&seen[..4], &[100.1e6, 100.2e6, 100.3e6, 100.1e6]);
        // each channel: settle (0.05) + 1 frame + dwell (0.2) ≈ 0.3 s
        assert!(f.h.status().passes >= 1);
    }

    #[test]
    fn far_channel_retunes_the_centre_off_dc() {
        let mut f = Fake::new();
        start(&mut f, chans(&[433.92e6]), ScanSettings::default());
        assert_eq!(f.tuning.center, 433.92e6 - RATE * 0.25);
        assert_eq!(f.tuning.offset, RATE * 0.25);
    }

    #[test]
    fn holds_an_open_channel_for_the_hang_then_logs_and_auto_locks() {
        let mut f = Fake::new();
        let s = ScanSettings {
            dwell_s: 0.2,
            hang_s: 1.0,
            ..ScanSettings::default()
        };
        f.signals = vec![100.2e6];
        start(&mut f, chans(&[100.1e6, 100.2e6, 100.3e6]), s);
        f.run(0.6);
        assert_eq!(f.freq(), 100.2e6);
        assert_eq!(f.h.status().phase, Phase::Open);
        f.run(3.0);
        assert_eq!(f.freq(), 100.2e6, "held while the signal stays");
        f.signals.clear();
        f.run(0.5);
        assert_eq!(f.freq(), 100.2e6, "the hang");
        f.run(0.7);
        assert_ne!(f.freq(), 100.2e6, "left after the hang");
        let ev = f.h.take_events(100);
        let hit = ev
            .iter()
            .find_map(|e| match e {
                ScanEvent::Hit(h) => Some(h.clone()),
                _ => None,
            })
            .unwrap();
        assert_eq!(hit.freq_hz, 100.2e6);
        assert!(
            (3400..=4500).contains(&hit.duration_ms),
            "{}",
            hit.duration_ms
        );
        assert!(hit.level_db > 20.0);
        assert_eq!(hit.mode, "fm");
        // three empty opens lock it
        for _ in 0..2 {
            f.signals = vec![100.2e6];
            while f.freq() != 100.2e6 {
                f.run(0.04);
            }
            f.run(0.3);
            f.signals.clear();
            f.run(1.5);
        }
        let ev = f.h.take_events(100);
        assert!(ev.contains(&ScanEvent::AutoLocked(100_200_000)));
        let st = f.h.status();
        assert_eq!(st.locks.len(), 1);
        assert_eq!(st.locks[0].kind, LockKind::Auto);
        // locked: skipped
        f.signals = vec![100.2e6];
        for _ in 0..40 {
            f.run(0.04);
            assert_ne!(f.freq(), 100.2e6);
        }
    }

    #[test]
    fn a_decode_proves_the_hit() {
        let mut f = Fake::new();
        f.signals = vec![100.1e6];
        start(&mut f, chans(&[100.1e6, 100.3e6]), ScanSettings::default());
        f.run(0.4);
        let d = Decode::new(ModeId("fm"), "RDS PS=TEST");
        f.event(&TapEvent::Decode(&d));
        f.signals.clear();
        f.run(3.0);
        let hit =
            f.h.take_events(100)
                .into_iter()
                .find_map(|e| match e {
                    ScanEvent::Hit(h) => Some(h),
                    _ => None,
                })
                .unwrap();
        assert_eq!(hit.proof, "RDS PS=TEST");
        let b = f.h.lockouts();
        assert_eq!(b.record(100_100_000).unwrap().proven_hits, 1);
    }

    #[test]
    fn hold_skip_lock_and_stop_restore() {
        let mut f = Fake::new();
        let s = ScanSettings {
            dwell_s: 0.1,
            ..ScanSettings::default()
        };
        start(&mut f, chans(&[100.1e6, 100.2e6, 300e6]), s);
        f.h.send(ScanCmd::Hold);
        f.run(2.0);
        assert_eq!(f.freq(), 100.1e6);
        assert!(f.h.status().held);
        f.h.send(ScanCmd::Skip);
        f.run(0.01);
        assert_eq!(f.freq(), 100.2e6);
        f.h.send(ScanCmd::Lock {
            freq_hz: 100_200_000,
            kind: LockKind::Perm,
            seconds: 0.0,
        });
        f.run(0.01);
        assert_eq!(f.freq(), 300e6);
        f.h.send(ScanCmd::Resume);
        f.run(2.0);
        f.h.send(ScanCmd::Stop);
        f.run(0.01);
        assert_eq!(f.tuning.center, 100e6);
        assert_eq!(f.tuning.offset, 0.0);
        assert_eq!(f.h.status().phase, Phase::Idle);
    }

    #[test]
    fn priority_channel_is_visited_and_modes_are_set() {
        let mut f = Fake::new();
        let mut ch = chans(&[100.1e6, 100.2e6, 100.3e6, 100.4e6]);
        ch[3].priority = true;
        ch[1].mode = "am".into();
        let s = ScanSettings {
            dwell_s: 0.1,
            priority_every_s: 0.3,
            ..ScanSettings::default()
        };
        start(&mut f, ch, s);
        let mut seq = vec![f.freq()];
        for _ in 0..30 {
            f.run(0.04);
            if *seq.last().unwrap() != f.freq() {
                seq.push(f.freq());
            }
        }
        // the priority channel comes between the others
        let p = seq.iter().filter(|&&x| x == 100.4e6).count();
        assert!(p >= 2, "{seq:?}");
        assert!(
            f.log
                .iter()
                .any(|c| matches!(c, Command::SetMode(m) if *m == ModeId::intern("am")))
        );
    }

    #[test]
    fn all_locked_waits() {
        let mut f = Fake::new();
        f.h.send(ScanCmd::Lock {
            freq_hz: 100_100_000,
            kind: LockKind::Timed,
            seconds: 1.0,
        });
        start(&mut f, chans(&[100.1e6]), ScanSettings::default());
        assert_eq!(f.h.status().phase, Phase::AllLocked);
        f.run(1.5);
        assert_ne!(f.h.status().phase, Phase::AllLocked);
    }

    #[test]
    fn levels() {
        let t = Tuning {
            mode: ModeId("fm"),
            center: 100e6,
            offset: 0.0,
            source_rate: 1.024e6,
            channel_rate: 0.0,
        };
        let mut db = vec![-80.0f32; 1024];
        db[612] = -50.0; // 100.1 MHz
        let l = channel_level(&db, &t, 100.1e6, 500.0).unwrap();
        assert!((l.snr_db - 30.0).abs() < 1e-6);
        assert!(channel_level(&db, &t, 200e6, 500.0).is_none());
        assert!(channel_level(&[], &t, 100e6, 500.0).is_none());
        let nan = vec![f32::NAN; 64];
        assert!(channel_level(&nan, &t, 100e6, 1e4).is_none());
    }

    #[test]
    fn no_spectrum_still_moves_on() {
        let mut f = Fake::new();
        start(&mut f, chans(&[100.1e6, 100.2e6]), ScanSettings::default());
        for _ in 0..100 {
            let t = f.now() + 0.05;
            f.time.store(t.to_bits(), Ordering::Relaxed);
            f.event(&TapEvent::Status(&RxStatus::default()));
        }
        assert!(f.h.status().passes >= 1);
    }
}
