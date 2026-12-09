// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The level fit, the frame sync correlator and the fit at a sync hit.

use super::*;

/// Level calibration of a burst: received value = `a` * level + `b` (level +-1, +-3).
#[derive(Clone, Copy, Debug)]
pub struct Cal {
    pub a: f32,
    pub b: f32,
}

impl Cal {
    /// The level of a received value (about -3 .. +3).
    pub fn level(&self, y: f32) -> f32 {
        if self.a.abs() < 1e-6 {
            0.0
        } else {
            (y - self.b) / self.a
        }
    }
}

/// Nearest 4FSK level of a normalised value.
pub fn hard_level(v: f32) -> i32 {
    if v >= 2.0 {
        3
    } else if v >= 0.0 {
        1
    } else if v >= -2.0 {
        -1
    } else {
        -3
    }
}

/// A sync found by [`SyncSearch`]: pattern index, sign of the correlation and the position of the last sync symbol.
#[derive(Clone, Copy, Debug)]
pub struct SyncHit {
    pub pat: usize,
    pub positive: bool,
    pub pos: f64,
    pub rho: f32,
}

/// Normalised correlation of the ring against sync patterns at every sample, with a peak search over five samples.
pub struct SyncSearch {
    pub(super) tmpl: Vec<Vec<f32>>,
    pub(super) tsum: Vec<f32>,
    pub(super) tden: Vec<f32>,
    pub(super) hist: Vec<[f32; 5]>,
    pub(super) threshold: f32,
    pub(super) win: Vec<f32>,
}

impl SyncSearch {
    /// Patterns as levels (+-1, +-3); all of the same length.
    pub fn new(patterns: &[Vec<i8>], threshold: f32) -> SyncSearch {
        let tmpl: Vec<Vec<f32>> = patterns
            .iter()
            .map(|p| p.iter().map(|&v| f32::from(v)).collect())
            .collect();
        let tsum: Vec<f32> = tmpl.iter().map(|t| t.iter().sum()).collect();
        let tden: Vec<f32> = tmpl
            .iter()
            .zip(&tsum)
            .map(|(t, &s)| {
                let l = t.len() as f32;
                t.iter().map(|v| v * v).sum::<f32>() - s * s / l
            })
            .collect();
        let n = tmpl.len();
        SyncSearch {
            tmpl,
            tsum,
            tden,
            hist: vec![[0.0; 5]; n],
            threshold,
            win: Vec::new(),
        }
    }
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
    pub fn len(&self) -> usize {
        self.tmpl.first().map_or(0, |t| t.len())
    }
    pub fn reset(&mut self) {
        self.hist.iter_mut().for_each(|h| *h = [0.0; 5]);
    }
    /// Run after each new sample of `ring`; hits go to `out`. `both`: negative correlations are hits too.
    pub fn step(&mut self, ring: &Ring, both: bool, out: &mut Vec<SyncHit>) {
        let l = self.len();
        if l == 0 || ring.n < (l * SPS + 4) as u64 {
            return;
        }
        let e = ring.n as i64 - 1;
        self.win.clear();
        let mut sum = 0.0;
        for j in 0..l {
            let v = ring.at(e - (SPS * (l - 1 - j)) as i64);
            sum += v;
            self.win.push(v);
        }
        let m = sum / l as f32;
        let q: f32 = self.win.iter().map(|v| (v - m) * (v - m)).sum();
        for p in 0..self.tmpl.len() {
            let mut rho = 0.0;
            if q > 1e-3 && self.tden[p] > 0.0 {
                let c: f32 = self.tmpl[p].iter().zip(&self.win).map(|(t, w)| t * w).sum();
                rho = (c - m * self.tsum[p]) / (q * self.tden[p]).sqrt();
            }
            let h = &mut self.hist[p];
            h.copy_within(1.., 0);
            h[4] = rho;
            let (prev, mid, next) = (h[1].abs(), h[2].abs(), h[3].abs());
            if mid >= self.threshold && mid >= prev && mid > next && (both || h[2] > 0.0) {
                let den = prev - 2.0 * mid + next;
                let delta = if den < -1e-6 {
                    (0.5 * (prev - next) / den).clamp(-0.5, 0.5)
                } else {
                    0.0
                };
                out.push(SyncHit {
                    pat: p,
                    positive: h[2] > 0.0,
                    pos: (e - 2) as f64 + f64::from(delta),
                    rho: h[2],
                });
            }
        }
    }
}

/// Least-squares fit of `y = a * level + b` over the sync symbols ending at `last` (sample position of the last symbol).
/// Returns the calibration and the count of symbols whose nearest level is not the pattern's.
pub fn fit_sync(ring: &Ring, last: f64, pattern: &[i8], sign: f32) -> (Cal, usize) {
    let l = pattern.len();
    let (mut sy, mut st, mut stt, mut sty) = (0f32, 0f32, 0f32, 0f32);
    let mut ys = [0f32; 64];
    for (j, &p) in pattern.iter().enumerate().take(64) {
        let y = ring.interp(last - (SPS * (l - 1 - j)) as f64);
        let t = f32::from(p) * sign;
        ys[j] = y;
        sy += y;
        st += t;
        stt += t * t;
        sty += t * y;
    }
    let n = l as f32;
    let den = n * stt - st * st;
    let a = if den.abs() > 1e-9 {
        (n * sty - st * sy) / den
    } else {
        0.0
    };
    let b = (sy - a * st) / n;
    let cal = Cal { a, b };
    let mut bad = 0;
    for (j, &p) in pattern.iter().enumerate().take(64) {
        if hard_level(cal.level(ys[j])) != i32::from(p) * sign as i32 {
            bad += 1;
        }
    }
    (cal, bad)
}
