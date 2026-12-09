// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Scan lockouts and the noise guard (C++ `scan/lockout.cpp`). Pure logic:
//! times are seconds on a steady clock that the caller selects.
//!
//! [`LockoutBook`]: a frequency that opens the squelch again and again with
//! no real signal stops costing the scanner time. An open that ends with no
//! proof (no lock, no decode) is "empty". Three empty opens in sequence lock
//! the frequency automatically. The lock is checked again on an ageing
//! schedule (3 s, 6 s, 12 s, 30 s, 1 min, 2 min, 5 min; the last step
//! repeats). One proven open clears the record. The user can lock a
//! frequency permanently ([`LockKind::Perm`]) or for a time
//! ([`LockKind::Timed`]).
//!
//! [`NoiseGuard`]: per band, it keeps the noise floor over a rolling window.
//! When the floor rises (a broadband burst), the threshold of that band
//! rises by the same amount, up to a cap.

use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap, VecDeque};

/// The kind of a lock.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum LockKind {
    #[default]
    None,
    Perm,
    Timed,
    Auto,
}

impl LockKind {
    pub fn name(self) -> &'static str {
        match self {
            LockKind::None => "none",
            LockKind::Perm => "permanent",
            LockKind::Timed => "timed",
            LockKind::Auto => "auto",
        }
    }
}

/// What the book knows about one frequency.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Default)]
pub struct LockRecord {
    /// Empty opens in sequence.
    pub empty_opens: u32,
    /// Proven opens (kept when the empty count resets).
    pub proven_hits: u32,
    /// Seconds; [`PERM_UNTIL`] for `Perm` (JSON has no infinity).
    pub locked_until: f64,
    pub kind: LockKind,
    /// The next index into the ageing schedule.
    pub aging_step: usize,
}

/// Empty opens in sequence that lock a frequency.
pub const LOCK_EMPTY_LIMIT: u32 = 3;
const SCHEDULE: [f64; 7] = [3.0, 6.0, 12.0, 30.0, 60.0, 120.0, 300.0];
/// The `locked_until` of a permanent lock.
pub const PERM_UNTIL: f64 = f64::MAX;
/// Most records kept; the oldest unlocked records go first.
pub const MAX_RECORDS: usize = 20_000;

/// The delay before an automatic lock is checked again (step 0 = 3 s).
pub fn recheck_delay_s(step: usize) -> f64 {
    SCHEDULE[step.min(SCHEDULE.len() - 1)]
}

/// The lockouts, keyed by frequency in whole Hz.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct LockoutBook {
    rec: BTreeMap<i64, LockRecord>,
}

/// One locked frequency, for the list in the panel.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LockRow {
    pub freq_hz: i64,
    pub kind: LockKind,
    /// Time to the end of a `Timed` or `Auto` lock; infinity for `Perm`.
    pub seconds_left: f64,
}

impl LockoutBook {
    /// An open on `f` ended. `proven`: a lock or a decode was seen. True when
    /// this call put the frequency under an automatic lock.
    pub fn report_open(&mut self, f: i64, proven: bool, now: f64) -> bool {
        self.trim();
        let r = self.rec.entry(f).or_default();
        if proven {
            r.proven_hits = r.proven_hits.saturating_add(1);
            r.empty_opens = 0;
            r.aging_step = 0;
            if r.kind == LockKind::Auto {
                r.kind = LockKind::None;
                r.locked_until = 0.0;
            }
            return false;
        }
        if r.kind == LockKind::Perm {
            return false;
        }
        r.empty_opens = r.empty_opens.saturating_add(1);
        if r.empty_opens >= LOCK_EMPTY_LIMIT && !(r.kind == LockKind::Timed && now < r.locked_until)
        {
            r.locked_until = now + recheck_delay_s(r.aging_step);
            if r.aging_step < SCHEDULE.len() - 1 {
                r.aging_step += 1;
            }
            r.kind = LockKind::Auto;
            return true;
        }
        false
    }

    pub fn lock_perm(&mut self, f: i64) {
        self.trim();
        let r = self.rec.entry(f).or_default();
        r.kind = LockKind::Perm;
        r.locked_until = PERM_UNTIL;
    }

    pub fn lock_timed(&mut self, f: i64, now: f64, duration_s: f64) {
        self.trim();
        let r = self.rec.entry(f).or_default();
        r.kind = LockKind::Timed;
        r.locked_until = now + duration_s.max(0.0);
    }

    /// Clear any lock and the record.
    pub fn unlock(&mut self, f: i64) {
        self.rec.remove(&f);
    }

    pub fn clear(&mut self) {
        self.rec.clear();
    }

    pub fn is_locked(&self, f: i64, now: f64) -> bool {
        self.rec
            .get(&f)
            .is_some_and(|r| r.kind != LockKind::None && now < r.locked_until)
    }

    /// Any locked frequency within `tol_hz` of `f`.
    pub fn is_locked_near(&self, f: i64, tol_hz: f64, now: f64) -> bool {
        let tol = if tol_hz.is_finite() {
            tol_hz.max(0.0).round() as i64
        } else {
            0
        };
        self.rec
            .range(f.saturating_sub(tol)..=f.saturating_add(tol))
            .any(|(_, r)| r.kind != LockKind::None && now < r.locked_until)
    }

    /// The time the lock ends; None when not locked, infinity for `Perm`.
    pub fn next_recheck(&self, f: i64, now: f64) -> Option<f64> {
        self.is_locked(f, now).then(|| {
            let u = self.rec[&f].locked_until;
            if u >= PERM_UNTIL { f64::INFINITY } else { u }
        })
    }

    pub fn kind(&self, f: i64, now: f64) -> LockKind {
        if self.is_locked(f, now) {
            self.rec[&f].kind
        } else {
            LockKind::None
        }
    }

    pub fn record(&self, f: i64) -> Option<&LockRecord> {
        self.rec.get(&f)
    }

    /// Each frequency that is locked now, in frequency order.
    pub fn rows(&self, now: f64) -> Vec<LockRow> {
        self.rec
            .iter()
            .filter(|(f, _)| self.is_locked(**f, now))
            .map(|(f, r)| LockRow {
                freq_hz: *f,
                kind: r.kind,
                seconds_left: if r.locked_until >= PERM_UNTIL {
                    f64::INFINITY
                } else {
                    r.locked_until - now
                },
            })
            .collect()
    }

    /// Keep the book bounded: drop records with no lock first.
    fn trim(&mut self) {
        if self.rec.len() < MAX_RECORDS {
            return;
        }
        let drop: Vec<i64> = self
            .rec
            .iter()
            .filter(|(_, r)| r.kind == LockKind::None)
            .map(|(f, _)| *f)
            .take(self.rec.len() + 1 - MAX_RECORDS)
            .collect();
        for f in drop {
            self.rec.remove(&f);
        }
        while self.rec.len() >= MAX_RECORDS {
            self.rec.pop_first();
        }
    }
}

/// Per band, the rise of the noise floor over a rolling window.
#[derive(Debug, Clone)]
pub struct NoiseGuard {
    cap_db: f64,
    window_s: f64,
    samples: HashMap<i32, VecDeque<(f64, f64)>>,
}

impl Default for NoiseGuard {
    fn default() -> Self {
        NoiseGuard::new(12.0, 120.0)
    }
}

/// Most floor readings kept per band.
const GUARD_MAX: usize = 4096;

impl NoiseGuard {
    pub fn new(cap_db: f64, window_s: f64) -> NoiseGuard {
        NoiseGuard {
            cap_db,
            window_s,
            samples: HashMap::new(),
        }
    }

    /// One floor reading of a band.
    pub fn update(&mut self, band: i32, floor_db: f64, now: f64) {
        if !floor_db.is_finite() || !now.is_finite() {
            return;
        }
        if self.samples.len() >= 256 && !self.samples.contains_key(&band) {
            return;
        }
        let q = self.samples.entry(band).or_default();
        q.push_back((now, floor_db));
        while q
            .front()
            .is_some_and(|s| s.0 < now - self.window_s || q.len() > GUARD_MAX)
        {
            q.pop_front();
        }
    }

    /// The present rise of the band, 0..=cap.
    pub fn raise_db(&self, band: i32) -> f64 {
        let Some(q) = self.samples.get(&band) else {
            return 0.0;
        };
        let Some(last) = q.back() else { return 0.0 };
        let lo = q.iter().map(|s| s.1).fold(f64::INFINITY, f64::min);
        (last.1 - lo).clamp(0.0, self.cap_db)
    }

    pub fn threshold(&self, band: i32, base_db: f64) -> f64 {
        base_db + self.raise_db(band)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn three_empty_opens_lock_with_ageing() {
        let mut b = LockoutBook::default();
        assert!(!b.report_open(100, false, 0.0));
        assert!(!b.report_open(100, false, 1.0));
        assert!(b.report_open(100, false, 2.0));
        assert!(b.is_locked(100, 4.9));
        assert!(!b.is_locked(100, 5.0)); // 3 s
        assert!(b.report_open(100, false, 10.0));
        assert_eq!(b.next_recheck(100, 10.0), Some(16.0)); // 6 s
        assert_eq!(b.kind(100, 10.0), LockKind::Auto);
        // a proven open clears the automatic lock and the count
        assert!(!b.report_open(100, true, 11.0));
        assert!(!b.is_locked(100, 11.0));
        assert_eq!(b.record(100).unwrap().empty_opens, 0);
        assert_eq!(b.record(100).unwrap().proven_hits, 1);
    }

    #[test]
    fn schedule_ends_at_five_minutes() {
        assert_eq!(recheck_delay_s(0), 3.0);
        assert_eq!(recheck_delay_s(6), 300.0);
        assert_eq!(recheck_delay_s(99), 300.0);
    }

    #[test]
    fn perm_and_timed() {
        let mut b = LockoutBook::default();
        b.lock_perm(5);
        assert!(b.is_locked(5, 1e12));
        assert_eq!(b.next_recheck(5, 0.0), Some(f64::INFINITY));
        let j = serde_json::to_string(&b).unwrap();
        let b2: LockoutBook = serde_json::from_str(&j).unwrap();
        assert!(b2.is_locked(5, 1e12));
        assert!(!b.report_open(5, false, 0.0));
        assert_eq!(b.kind(5, 0.0), LockKind::Perm);
        b.lock_timed(7, 10.0, 60.0);
        assert!(b.is_locked(7, 69.0));
        assert!(!b.is_locked(7, 70.0));
        assert!(b.is_locked_near(8, 1.0, 20.0));
        assert!(!b.is_locked_near(9, 1.0, 20.0));
        let rows = b.rows(20.0);
        assert_eq!(rows.len(), 2);
        assert!(rows[0].seconds_left.is_infinite());
        assert_eq!(rows[1].seconds_left, 50.0);
        b.unlock(5);
        assert!(!b.is_locked(5, 0.0));
    }

    #[test]
    fn noise_guard_raises_and_recovers() {
        let mut g = NoiseGuard::new(12.0, 10.0);
        g.update(1, -100.0, 0.0);
        g.update(1, -95.0, 1.0);
        assert_eq!(g.raise_db(1), 5.0);
        assert_eq!(g.raise_db(2), 0.0);
        g.update(1, -70.0, 2.0);
        assert_eq!(g.raise_db(1), 12.0);
        g.update(1, -100.0, 20.0);
        assert_eq!(g.raise_db(1), 0.0);
        assert_eq!(g.threshold(1, 10.0), 10.0);
    }

    #[test]
    fn book_is_bounded() {
        let mut b = LockoutBook::default();
        for f in 0..(MAX_RECORDS as i64 + 100) {
            b.report_open(f, false, 0.0);
        }
        assert!(b.rec.len() <= MAX_RECORDS);
    }
}
