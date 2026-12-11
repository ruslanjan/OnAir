// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The frame tracker: sync search, then frame by frame with the timing kept.

use super::*;

/// A frame whose sync was found (or flown over): the position of its last sync symbol, the level fit, the pattern.
#[derive(Clone, Copy, Debug)]
pub struct FrameAt {
    pub fs: f64,
    pub cal: Cal,
    pub pat: usize,
    /// The sync was not found where expected: the frame position was carried over.
    pub fly: bool,
    /// The first frame after a search.
    pub first: bool,
}

/// Finds a frame sync and then follows frames of a fixed period: each frame is handed out once the samples `after`
/// symbols past its sync are in the ring.
pub struct Tracker {
    pub sps: f64,
    pub(super) pats: Vec<Vec<f32>>,
    pub(super) search: SyncSearch,
    pub(super) hits: Vec<SyncHit>,
    /// Negative correlations count (the polarity is found).
    pub both: bool,
    /// Sync symbols that may differ from the pattern at the first find.
    pub max_bad: usize,
    pub period: f64,
    pub after: f64,
    pub max_miss: u32,
    pub locked: bool,
    pub(super) fs: f64,
    pub(super) cal: Cal,
    pub(super) sign: f32,
    pub(super) pat: usize,
    pub(super) emitted: bool,
    pub(super) fly: bool,
    pub(super) first: bool,
    pub(super) miss: u32,
}

impl Tracker {
    pub fn new(
        pats: Vec<Vec<f32>>,
        sps: f64,
        threshold: f32,
        period_syms: f64,
        after_syms: f64,
    ) -> Tracker {
        Tracker {
            sps,
            search: SyncSearch::new(&pats, sps, threshold),
            pats,
            hits: Vec::new(),
            both: true,
            max_bad: 0,
            period: period_syms,
            after: after_syms,
            max_miss: 2,
            locked: false,
            fs: 0.0,
            cal: Cal { a: 1.0, b: 0.0 },
            sign: 1.0,
            pat: 0,
            emitted: false,
            fly: false,
            first: false,
            miss: 0,
        }
    }
    pub fn reset(&mut self) {
        self.search.reset();
        self.locked = false;
        self.miss = 0;
    }
    pub fn unlock(&mut self) {
        self.locked = false;
        self.search.reset();
    }
    /// The sign of the signal (+1 or -1) once locked.
    pub fn sign(&self) -> f32 {
        self.sign
    }
    /// Run after each push to `ring`.
    pub fn step(&mut self, ring: &Ring) -> Option<FrameAt> {
        let now = ring.n as f64 - 1.0;
        if !self.locked {
            self.hits.clear();
            self.search.step(ring, self.both, &mut self.hits);
            let mut best: Option<(SyncHit, Cal)> = None;
            for h in &self.hits {
                let sign = if h.positive { 1.0 } else { -1.0 };
                let (cal, bad) = fit_sync(ring, h.pos, self.sps, &self.pats[h.pat], sign);
                if bad <= self.max_bad
                    && cal.a > 0.0
                    && best.as_ref().is_none_or(|b| h.rho.abs() > b.0.rho.abs())
                {
                    best = Some((*h, cal));
                }
            }
            if let Some((h, cal)) = best {
                self.locked = true;
                self.fs = h.pos;
                self.cal = cal;
                self.sign = if h.positive { 1.0 } else { -1.0 };
                self.pat = h.pat;
                self.emitted = false;
                self.fly = false;
                self.first = true;
                self.miss = 0;
            } else {
                return None;
            }
        }
        if !self.emitted {
            if now >= self.fs + self.after * self.sps + 3.0 {
                self.emitted = true;
                let f = FrameAt {
                    fs: self.fs,
                    cal: self.cal,
                    pat: self.pat,
                    fly: self.fly,
                    first: self.first,
                };
                self.first = false;
                return Some(f);
            }
            return None;
        }
        // the next sync
        let nominal = self.fs + self.period * self.sps;
        let w = (self.sps * 0.5).max(1.0);
        if now < nominal + w + 3.0 {
            return None;
        }
        let (mut best, mut bp, mut bpat) = (-2f32, nominal, self.pat);
        let steps = (2.0 * w * 4.0).ceil() as i32;
        for p in 0..self.pats.len() {
            for k in 0..=steps {
                let e = nominal - w + k as f64 * 0.25;
                let r = self.search.rho_at(ring, p, e) * self.sign;
                if r > best {
                    best = r;
                    bp = e;
                    bpat = p;
                }
            }
        }
        let (cal, _) = fit_sync(ring, bp, self.sps, &self.pats[bpat], self.sign);
        let lr = (cal.a / self.cal.a).abs();
        if best > 0.6 && cal.a > 0.0 && lr > 0.5 && lr < 2.0 {
            self.fs = bp;
            self.cal = Cal {
                a: 0.5 * (self.cal.a + cal.a),
                b: 0.5 * (self.cal.b + cal.b),
            };
            self.pat = bpat;
            self.miss = 0;
            self.fly = false;
        } else {
            self.miss += 1;
            if self.miss > self.max_miss {
                self.unlock();
                return None;
            }
            self.fs = nominal;
            self.fly = true;
        }
        self.emitted = false;
        None
    }
    /// Updates the level fit (a decision-directed fit over a frame).
    pub fn set_cal(&mut self, cal: Cal) {
        if cal.a > 0.0 && cal.a.is_finite() && cal.b.is_finite() {
            self.cal = cal;
        }
    }
}
