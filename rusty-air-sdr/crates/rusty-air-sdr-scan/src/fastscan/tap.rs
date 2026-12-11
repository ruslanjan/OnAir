// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The engine tap of the scan: it steps the centre of the source over the
//! plan, drops the samples of the settle time after each retune, gives the
//! samples of the dwell to [`FastScanner`] and publishes the snapshot. On
//! stop it tunes back to the centre and offset from before the scan.
//!
//! A source that does not follow `SetCenter` (a file, the test signal) is
//! found by the tune timeout; the scan then never retunes and looks only
//! at the steps that are in the capture.

use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_engine::{Command, TapEvent, Tuning};
use std::sync::{Arc, Mutex};

use super::api::*;
use super::core::FastScanner;
use super::hits::HitEvent;
use super::park::{Capture, Park};
use super::profile::to_config;
use super::radio::auto_scan;
use super::ranges::{parse_ranges, span_of};
use crate::scanner::Clock;
use crate::util::wall_now;

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum St {
    Idle,
    NeedRate,
    Tuning { since: f64, from: f64 },
    Settling { left: usize },
    Measuring,
}

/// Seconds between two snapshots with new traces.
pub(super) const PUBLISH_S: f64 = 0.1;

/// See the module text.
pub struct FastScanTap {
    clock: Clock,
    cmd_rx: crossbeam_channel::Receiver<FastScanCmd>,
    ev_tx: crossbeam_channel::Sender<FastScanEvent>,
    pub(super) shared: Arc<Mutex<FastScanSnapshot>>,
    pub(super) start: Option<FastScanStart>,
    pub(super) sc: Option<FastScanner>,
    pub(super) st: St,
    pub(super) pos: usize,
    pub(super) centre: f64,
    tuning: Option<Tuning>,
    before: Option<Tuning>,
    pub(super) fixed: bool,
    buf: Vec<Complex32>,
    pub(super) locked: Vec<f64>,
    pub(super) prio: Vec<f64>,
    pass_started: f64,
    pub(super) snap: FastScanSnapshot,
    pub(super) last_pub: f64,
    park: Park,
}

impl FastScanTap {
    /// A tap with the wall clock (Unix seconds: the first and last seen
    /// times of the channels are clock times).
    pub fn new() -> (FastScanTap, FastScanHandle) {
        FastScanTap::with_clock(Arc::new(wall_now))
    }

    pub fn with_clock(clock: Clock) -> (FastScanTap, FastScanHandle) {
        let (cmd_tx, cmd_rx) = crossbeam_channel::bounded(64);
        let (ev_tx, ev_rx) = crossbeam_channel::bounded(4096);
        let shared = Arc::new(Mutex::new(FastScanSnapshot::default()));
        let tap = FastScanTap {
            clock,
            cmd_rx,
            ev_tx,
            shared: shared.clone(),
            start: None,
            sc: None,
            st: St::Idle,
            pos: 0,
            centre: 0.0,
            tuning: None,
            before: None,
            fixed: false,
            buf: Vec::new(),
            locked: Vec::new(),
            prio: Vec::new(),
            pass_started: 0.0,
            snap: FastScanSnapshot::default(),
            last_pub: f64::MIN,
            park: Park::default(),
        };
        let h = FastScanHandle {
            cmd: cmd_tx,
            events: ev_rx,
            snap: shared,
        };
        (tap, h)
    }

    /// The work of `Tap::event`, with the commands put into `out`.
    pub fn step(&mut self, ev: &TapEvent<'_>, out: &mut Vec<Command>) {
        let now = (self.clock)();
        let mut force = false;
        for c in self.cmd_rx.try_iter().take(64).collect::<Vec<_>>() {
            force = true;
            self.command(c, out);
        }
        match ev {
            TapEvent::Tuned(t) => {
                self.tuning = Some(**t);
                if let St::Tuning { .. } = self.st
                    && (t.center - self.centre).abs() <= self.tol()
                {
                    self.centre = t.center;
                    self.st = St::Settling {
                        left: self.settle_samples(),
                    };
                }
            }
            TapEvent::Iq { samples, tuning } => {
                self.tuning = Some(**tuning);
                self.on_iq(samples, tuning, now, out);
            }
            _ => {}
        }
        self.poll(now, out);
        self.publish(now, force);
    }

    fn tol(&self) -> f64 {
        self.sc
            .as_ref()
            .map_or(1.0, |s| (s.plan().bin_hz * 0.5).max(1.0))
    }

    fn settle_samples(&self) -> usize {
        self.sc.as_ref().map_or(0, |s| {
            (s.plan().settle_s * s.plan().rate_hz).round() as usize
        })
    }

    fn command(&mut self, c: FastScanCmd, out: &mut Vec<Command>) {
        match c {
            FastScanCmd::Start(s) => self.begin_start(*s),
            FastScanCmd::Stop => self.stop(out),
            FastScanCmd::Lock(id) => {
                if let Some(f) = self.hit_freq(id) {
                    self.locked.push(f);
                    self.remove(id);
                }
            }
            FastScanCmd::LockFreq(f) => self.locked.push(f),
            FastScanCmd::Unlock(f) => self.locked.retain(|x| (x - f).abs() > 1.0),
            FastScanCmd::ClearLocks => self.locked.clear(),
            FastScanCmd::Prio(id) => {
                if let Some(f) = self.hit_freq(id) {
                    self.prio.push(f);
                }
            }
            FastScanCmd::PrioFreq(f) => self.prio.push(f),
            FastScanCmd::Unprio(f) => self.prio.retain(|x| (x - f).abs() > 1.0),
            FastScanCmd::Remove(id) => self.remove(id),
            FastScanCmd::ResetTraces => {
                if let Some(s) = self.sc.as_mut() {
                    s.reset_traces();
                }
            }
            FastScanCmd::ClearChannels => {
                if let Some(s) = self.sc.as_mut() {
                    s.tracker_mut().clear();
                }
            }
        }
        self.push_filters();
    }

    fn hit_freq(&self, id: u64) -> Option<f64> {
        let s = self.sc.as_ref()?;
        s.tracker()
            .hits()
            .iter()
            .find(|h| h.id == id)
            .map(|h| h.freq_hz)
    }

    fn remove(&mut self, id: u64) {
        if let Some(s) = self.sc.as_mut() {
            s.remove_hit(id);
        }
    }

    fn push_filters(&mut self) {
        let excl = self
            .start
            .as_ref()
            .map(|s| parse_ranges(&s.profile.exclusions, 6.25))
            .unwrap_or_default();
        let (l, p) = (self.locked.clone(), self.prio.clone());
        if let Some(s) = self.sc.as_mut() {
            s.tracker_mut().set_filters(excl, l, p);
        }
    }

    fn begin_start(&mut self, mut s: FastScanStart) {
        if s.auto_params
            && let Some(sp) = span_of(&parse_ranges(&s.profile.bands, 6.25))
            && sp.width() > 150e6
        {
            let a = auto_scan(&s.radio, sp.width());
            s.profile.step_khz = a.step_khz;
            s.profile.dwell_ms = a.dwell_ms;
            s.profile.threshold_db = s.profile.threshold_db.max(a.threshold_db);
        }
        if matches!(self.st, St::Idle) {
            self.before = self.tuning;
        }
        self.snap.note.clear();
        self.snap.restored_center = None;
        self.park = Park::new(s.park);
        self.start = Some(s);
        self.fixed = false;
        self.st = St::NeedRate;
    }

    fn begin(&mut self, now: f64, out: &mut Vec<Command>) {
        let (Some(s), Some(t)) = (self.start.clone(), self.tuning) else {
            return;
        };
        let mut radio = s.radio.clone();
        radio.rate_hz = t.source_rate;
        let mut cfg = to_config(&s.profile, s.speed == ScanSpeed::Fast);
        cfg.max_passes = s.max_passes;
        if let Some(st) = s.settle_s {
            cfg.settle_s = st.max(0.0);
        }
        if let Some(tt) = s.tune_timeout_s {
            cfg.tune_timeout_s = tt.max(0.0);
        }
        match FastScanner::new(&cfg, &radio) {
            Ok(mut sc) => {
                sc.begin_pass();
                self.sc = Some(sc);
                self.push_filters();
                self.before = self.before.or(Some(t));
                self.pos = 0;
                self.pass_started = now;
                self.snap.stats = ScanStats::default();
                self.enter_hop(now, out);
            }
            Err(e) => {
                self.snap.note = e;
                self.st = St::Idle;
            }
        }
    }

    /// Go to the step at `pos`: retune, or (fixed source) skip the steps
    /// that are not in the capture.
    fn enter_hop(&mut self, now: f64, out: &mut Vec<Command>) {
        let Some(n) = self.sc.as_ref().map(|s| s.plan().order.len()) else {
            return;
        };
        self.buf.clear();
        if !self.fixed {
            let Some(c) = self.hop_centre() else { return };
            self.centre = c;
            out.push(Command::SetCenter(c));
            let from = self.tuning.map_or(f64::NAN, |t| t.center);
            self.st = if (from - c).abs() <= self.tol() {
                St::Settling {
                    left: self.settle_samples(),
                }
            } else {
                St::Tuning { since: now, from }
            };
            return;
        }
        for _ in 0..n {
            let fits = self.sc.as_ref().is_some_and(|sc| {
                sc.hop_window(sc.plan().order[self.pos], self.centre)
                    .is_some()
            });
            if fits {
                self.st = St::Measuring;
                return;
            }
            if self.next_pos(now) && !self.new_pass() {
                self.stop(out);
                return;
            }
        }
        self.snap.note = "nothing of the range is in the capture of this source".into();
        self.stop(out);
    }

    fn hop_centre(&self) -> Option<f64> {
        let p = self.sc.as_ref()?.plan();
        Some(p.hops[p.order[self.pos]].center_hz)
    }

    fn passes_done(&self) -> bool {
        let max = self.start.as_ref().map_or(0, |s| s.max_passes);
        max > 0 && self.sc.as_ref().is_some_and(|s| s.pass() >= max)
    }

    /// Begin the next pass; false when the scan has done its passes.
    fn new_pass(&mut self) -> bool {
        if self.passes_done() {
            return false;
        }
        if let Some(s) = self.sc.as_mut() {
            s.begin_pass();
        }
        true
    }

    /// Move to the next position; true when a pass ended.
    fn next_pos(&mut self, now: f64) -> bool {
        let Some(sc) = self.sc.as_mut() else {
            return false;
        };
        self.pos += 1;
        if self.pos < sc.plan().order.len() {
            return false;
        }
        self.pos = 0;
        let secs = now - self.pass_started;
        self.pass_started = now;
        let pass = sc.pass();
        self.snap.stats.pass_s = secs;
        self.snap.stats.mhz_per_s = if secs > 0.0 {
            sc.plan().covered_hz / 1e6 / secs
        } else {
            0.0
        };
        let _ = self.ev_tx.try_send(FastScanEvent::PassDone {
            pass,
            seconds: secs,
        });
        true
    }

    fn on_iq(&mut self, x: &[Complex32], t: &Tuning, now: f64, out: &mut Vec<Command>) {
        let on_centre = self.fixed || (t.center - self.centre).abs() <= self.tol();
        let mut x = x;
        if let St::Settling { left } = self.st {
            if !on_centre {
                return;
            }
            let k = left.min(x.len());
            x = &x[k..];
            self.st = if left > k {
                St::Settling { left: left - k }
            } else {
                St::Measuring
            };
        }
        if self.st != St::Measuring || !on_centre || x.is_empty() {
            return;
        }
        let Some(sc) = self.sc.as_mut() else { return };
        let need = sc.plan().samples_per_hop;
        let k = (need - self.buf.len()).min(x.len());
        self.buf.extend_from_slice(&x[..k]);
        if self.buf.len() < need {
            return;
        }
        let hop = sc.plan().order[self.pos];
        let rate = sc.plan().rate_hz;
        let ev = sc.process_hop(hop, &self.buf, self.centre, now);
        let (caps, stay) = self.park.after_step(&ev, &self.buf, self.centre, rate, now);
        self.send_captures(caps);
        self.snap.stats.steps += 1;
        self.send_hits(ev);
        if stay {
            self.buf.clear(); // the scan stays on this step
            return;
        }
        if self.next_pos(now) && !self.new_pass() {
            self.stop(out);
            return;
        }
        self.enter_hop(now, out);
    }

    fn send_captures(&self, caps: Vec<Capture>) {
        for c in caps {
            let _ = self.ev_tx.try_send(FastScanEvent::Capture(Box::new(c)));
        }
    }

    fn send_hits(&self, ev: Vec<HitEvent>) {
        for e in ev {
            let _ = self.ev_tx.try_send(match e {
                HitEvent::Start(h) => FastScanEvent::HitStart(h),
                HitEvent::End(h) => FastScanEvent::HitEnd(h),
            });
        }
    }

    fn poll(&mut self, now: f64, out: &mut Vec<Command>) {
        match self.st {
            St::NeedRate => {
                if self.tuning.is_some_and(|t| t.source_rate > 0.0) {
                    self.begin(now, out);
                }
            }
            St::Tuning { since, from } => {
                let timeout = self.sc.as_ref().map_or(0.5, |s| s.config().tune_timeout_s);
                if now - since < timeout {
                    return;
                }
                let at = self.tuning.map_or(from, |t| t.center);
                if (at - from).abs() < 1.0 || !at.is_finite() {
                    self.fixed = true;
                    self.centre = at;
                    self.snap.note = "the source does not retune: only the part of the range \
                                      in its capture is scanned"
                        .into();
                    self.enter_hop(now, out);
                } else {
                    // the radio tuned somewhere near (a limit): measure there
                    self.centre = at;
                    self.st = St::Settling {
                        left: self.settle_samples(),
                    };
                }
            }
            _ => {}
        }
    }

    /// Stop, end the active hits and tune back.
    pub(super) fn stop(&mut self, out: &mut Vec<Command>) {
        if self.st == St::Idle {
            return;
        }
        self.st = St::Idle;
        if let Some(sc) = self.sc.as_mut() {
            let ev = sc.end_all();
            self.send_hits(ev);
        }
        let caps = self.park.stop();
        self.send_captures(caps);
        if let Some(b) = self.before.take() {
            if !self.fixed {
                out.push(Command::SetCenter(b.center));
                out.push(Command::SetOffset(b.offset));
            }
            self.snap.restored_center = Some(b.center);
        }
        let _ = self.ev_tx.try_send(FastScanEvent::Stopped);
        self.last_pub = f64::MIN;
    }
}
