// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl ScannerTap {
    pub(super) fn on_tuned(&mut self, t: &Tuning, now: f64, out: &mut Vec<Command>) {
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
    pub(super) fn on_spectrum(&mut self, db: &[f32], t: &Tuning, now: f64, out: &mut Vec<Command>) {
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
    pub(super) fn on_decode(&mut self, d: &Decode) {
        if let Some(h) = self.hold.as_mut()
            && !h.proven
        {
            h.proven = true;
            if let Some(r) = self.open_hit.record_mut() {
                r.proof = crate::util::cut(&d.summary, 300).to_owned();
            }
        }
    }
    pub(super) fn on_status(&mut self, s: &RxStatus) {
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
    pub(super) fn poll(&mut self, now: f64, out: &mut Vec<Command>) {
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
                    let no_proof = s.proof_wait_s > 0.0 && !h.proven && !self.held && now - h.opened_at >= s.proof_wait_s;
                    if (hang_over && !s.stop_on_hit) || too_long || silent || no_proof {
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
    pub(super) fn close_hit(&mut self, now: f64) {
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
    pub(super) fn publish(&mut self, now: f64) {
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
