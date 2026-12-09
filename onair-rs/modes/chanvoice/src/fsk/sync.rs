// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The frame sync correlator and the level fit at a sync hit.

use super::*;

/// A sync found: pattern index, sign, position of the last sync symbol (samples), correlation.
#[derive(Clone, Copy, Debug)]
pub struct SyncHit {
    pub pat: usize,
    pub positive: bool,
    pub pos: f64,
    pub rho: f32,
}

/// Normalised correlation of the ring against sync patterns at every sample, with a local peak search.
pub struct SyncSearch {
    pub(super) sps: f64,
    pub(super) tmpl: Vec<Vec<f32>>,
    pub(super) tsum: Vec<f32>,
    pub(super) tden: Vec<f32>,
    pub(super) hist: Vec<[f32; 5]>,
    pub threshold: f32,
    pub(super) win: Vec<f32>,
}

impl SyncSearch {
    pub fn new(patterns: &[Vec<f32>], sps: f64, threshold: f32) -> SyncSearch {
        let tmpl: Vec<Vec<f32>> = patterns.to_vec();
        let tsum: Vec<f32> = tmpl.iter().map(|t| t.iter().sum()).collect();
        let tden: Vec<f32> = tmpl
            .iter()
            .zip(&tsum)
            .map(|(t, &s)| t.iter().map(|v| v * v).sum::<f32>() - s * s / t.len().max(1) as f32)
            .collect();
        let n = tmpl.len();
        SyncSearch {
            sps,
            tmpl,
            tsum,
            tden,
            hist: vec![[0.0; 5]; n],
            threshold,
            win: Vec::new(),
        }
    }
    pub fn len(&self) -> usize {
        self.tmpl.first().map_or(0, |t| t.len())
    }
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
    pub fn reset(&mut self) {
        self.hist.iter_mut().for_each(|h| *h = [0.0; 5]);
    }
    /// Correlation of pattern `p` with the sync ending at `e` (samples).
    pub fn rho_at(&mut self, ring: &Ring, p: usize, e: f64) -> f32 {
        let l = self.len();
        self.win.clear();
        let mut sum = 0.0;
        for j in 0..l {
            let v = ring.interp(e - self.sps * (l - 1 - j) as f64);
            sum += v;
            self.win.push(v);
        }
        let m = sum / l.max(1) as f32;
        let q: f32 = self.win.iter().map(|v| (v - m) * (v - m)).sum();
        if q > 1e-6 && self.tden[p] > 0.0 {
            let c: f32 = self.tmpl[p].iter().zip(&self.win).map(|(t, w)| t * w).sum();
            (c - m * self.tsum[p]) / (q * self.tden[p]).sqrt()
        } else {
            0.0
        }
    }
    /// Run after each new sample of `ring`. `both`: negative correlations are hits too.
    pub fn step(&mut self, ring: &Ring, both: bool, out: &mut Vec<SyncHit>) {
        let l = self.len();
        if l == 0 || (ring.n as f64) < l as f64 * self.sps + 4.0 {
            return;
        }
        let e = ring.n as i64 - 1;
        for p in 0..self.tmpl.len() {
            let rho = self.rho_at(ring, p, e as f64);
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

/// Least-squares fit of `y = a * level + b` over the sync symbols ending at `last`; returns the fit and the count of
/// symbols whose nearest level (`levels`: the alphabet) is not the pattern's.
pub fn fit_sync(ring: &Ring, last: f64, sps: f64, pattern: &[f32], sign: f32) -> (Cal, usize) {
    let l = pattern.len();
    let (mut sy, mut st, mut stt, mut sty) = (0f32, 0f32, 0f32, 0f32);
    let mut ys = Vec::with_capacity(l);
    for (j, &p) in pattern.iter().enumerate() {
        let y = ring.interp(last - sps * (l - 1 - j) as f64);
        let t = p * sign;
        ys.push(y);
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
    let b = (sy - a * st) / n.max(1.0);
    let cal = Cal { a, b };
    let four = pattern.iter().any(|v| v.abs() > 2.0);
    let mut bad = 0;
    for (j, &p) in pattern.iter().enumerate() {
        let lv = cal.level(ys[j]);
        let got = if four { hard4(lv) as f32 } else { lv.signum() };
        if (got - p * sign).abs() > 0.5 {
            bad += 1;
        }
    }
    (cal, bad)
}
