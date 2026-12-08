// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Peak tracks of a wide capture (port of `core/src/x40/x40_tracks.h`), shared by the intermodulation, spur and birdie
//! finders: Hann spectra of 16384 points averaged into snapshots, the peaks of every snapshot, and tracks that follow a peak
//! from snapshot to snapshot (level in dB over the noise, NaN when it is not there; at most 240 snapshots of history).

use crate::common::*;

pub const FFT: usize = 16384;
const HIST: usize = 240;
const MAX_TRACKS: usize = 2000;

#[derive(Clone, Debug, Default)]
pub struct Track {
    pub hz: f64,
    /// Snapshot index of lv[0].
    pub first: i64,
    /// dB over the noise per snapshot; NaN: no peak there.
    pub lv: Vec<f32>,
    /// The peak's frequency per snapshot (NaN when absent).
    pub fq: Vec<f32>,
    /// Share of the power within +-8 bins that lies within +-2 bins (a carrier is near 1).
    pub narrow: f32,
    pub last_seen: i64,
}

impl Track {
    pub fn at(&self, snap: i64) -> f32 {
        let i = snap - self.first;
        if i >= 0 && (i as usize) < self.lv.len() {
            self.lv[i as usize]
        } else {
            f32::NAN
        }
    }
    pub fn mean(&self) -> f32 {
        let (mut s, mut n) = (0.0f64, 0);
        for &v in &self.lv {
            if !v.is_nan() {
                s += v as f64;
                n += 1;
            }
        }
        if n > 0 { (s / n as f64) as f32 } else { -99.0 }
    }
    pub fn count(&self) -> usize {
        self.lv.iter().filter(|v| !v.is_nan()).count()
    }
}

/// y against x over the snapshots where both exist.
#[derive(Clone, Copy, Debug, Default)]
pub struct Fit {
    pub n: usize,
    pub slope: f64,
    pub corr: f64,
    pub sdx: f64,
}

pub fn fit_levels(x: impl Fn(i64) -> f32, y: impl Fn(i64) -> f32, from: i64, to: i64) -> Fit {
    let (mut sx, mut sy, mut sxx, mut syy, mut sxy, mut n) = (0.0, 0.0, 0.0, 0.0, 0.0, 0usize);
    for s in from..to {
        let (a, b) = (x(s), y(s));
        if a.is_nan() || b.is_nan() {
            continue;
        }
        let (a, b) = (a as f64, b as f64);
        sx += a;
        sy += b;
        sxx += a * a;
        syy += b * b;
        sxy += a * b;
        n += 1;
    }
    let mut f = Fit {
        n,
        ..Fit::default()
    };
    if n < 3 {
        return f;
    }
    let nf = n as f64;
    let vx = sxx / nf - (sx / nf).powi(2);
    let vy = syy / nf - (sy / nf).powi(2);
    let cv = sxy / nf - (sx / nf) * (sy / nf);
    f.sdx = vx.max(0.0).sqrt();
    if vx > 1e-9 {
        f.slope = cv / vx;
    }
    if vx > 1e-9 && vy > 1e-9 {
        f.corr = cv / (vx * vy).sqrt();
    }
    f
}

/// What a fit says: 1 follows the law (slope near 1, high correlation), 0 independent, 2 unclear, 3 the inputs did not
/// change enough to tell.
pub fn judge(f: &Fit) -> i32 {
    if f.n < 12 || f.sdx < 1.0 {
        return 3;
    }
    if f.slope > 0.7 && f.slope < 1.35 && f.corr > 0.8 {
        return 1;
    }
    if f.slope.abs() < 0.3 || f.corr < 0.4 {
        return 0;
    }
    2
}

#[derive(Default)]
pub struct PeakTracker {
    fs: f64,
    thr_db: f64,
    frames: usize,
    fill: usize,
    snap: i64,
    noise: f64,
    win: Vec<f32>,
    acc: Vec<f32>,
    last: Vec<f32>,
    buf: Vec<C32>,
    tracks: Vec<Track>,
}

impl PeakTracker {
    /// thr_db: a peak must stand this far over the noise; snap_sec: snapshot length.
    pub fn configure(&mut self, fs: f64, snap_sec: f64, thr_db: f64) -> bool {
        if !(fs > 0.0) {
            return false;
        }
        self.fs = fs;
        self.thr_db = thr_db;
        self.frames = ((snap_sec * fs / FFT as f64).round() as usize).max(1);
        self.win = hann(FFT);
        self.reset();
        true
    }
    pub fn reset(&mut self) {
        self.buf.clear();
        self.acc = vec![0.0; FFT];
        self.last = vec![0.0; FFT];
        self.fill = 0;
        self.snap = 0;
        self.tracks.clear();
        self.noise = 1.0;
    }
    pub fn bin_hz(&self) -> f64 {
        self.fs / FFT as f64
    }
    pub fn snapshots(&self) -> i64 {
        self.snap
    }
    pub fn tracks(&self) -> &[Track] {
        &self.tracks
    }
    fn bin(&self, hz: f64) -> usize {
        ((hz / self.bin_hz()).round() as i64).rem_euclid(FFT as i64) as usize
    }
    /// The strongest level (dB over the noise) of the last snapshot within tol bins of hz.
    pub fn last_peak_db_at(&self, hz: f64, tol_bins: f64) -> f64 {
        let k0 = self.bin(hz) as i64;
        let tb = tol_bins.ceil() as i64;
        let mut best = -99.0f64;
        for d in -tb..=tb {
            let k = (k0 + d).rem_euclid(FFT as i64) as usize;
            best = best.max(10.0 * (self.last[k] as f64 / self.noise).max(1e-30).log10());
        }
        best
    }
    /// Feed samples; returns the number of snapshots completed in this call.
    pub fn feed(&mut self, x: C32) -> bool {
        self.buf.push(x);
        if self.buf.len() < FFT {
            return false;
        }
        let mut a: Vec<C32> = self.buf.iter().zip(&self.win).map(|(v, w)| v * w).collect();
        self.buf.clear();
        fftx(&mut a);
        for (acc, v) in self.acc.iter_mut().zip(&a) {
            *acc += v.norm_sqr();
        }
        self.fill += 1;
        if self.fill < self.frames {
            return false;
        }
        for k in 0..FFT {
            self.last[k] = self.acc[k] / self.fill as f32;
            self.acc[k] = 0.0;
        }
        self.fill = 0;
        self.snapshot();
        true
    }

    fn snapshot(&mut self) {
        let mut s = self.last.clone();
        let med = rank_f32(&mut s, FFT / 2) as f64;
        self.noise = (med / (1.0 - 1.0 / (3.0 * self.frames as f64))).max(1e-20);
        let thr = self.noise * 10f64.powf(self.thr_db / 10.0);
        let l = &self.last;
        let at = |k: i64| l[k.rem_euclid(FFT as i64) as usize] as f64;
        // (hz, db, narrow)
        let mut pk: Vec<(f64, f32, f32)> = Vec::new();
        for k in 0..FFT as i64 {
            let j = if k < (FFT / 2) as i64 {
                k
            } else {
                k - FFT as i64
            };
            if j.abs() <= 3 || at(k) < thr {
                continue;
            }
            if (-4..=4).any(|d| d != 0 && at(k + d) > at(k)) {
                continue;
            }
            let dl = parabola(at(k - 1), at(k), at(k + 1));
            let pw: f64 = (-2..=2).map(|d| at(k + d)).sum();
            let pw17: f64 = (-8..=8).map(|d| at(k + d)).sum();
            pk.push((
                (j as f64 + dl) * self.bin_hz(),
                (10.0 * (pw / self.noise).log10()) as f32,
                (pw / pw17.max(1e-30)) as f32,
            ));
        }
        pk.sort_by(|a, b| b.1.total_cmp(&a.1));
        pk.truncate(200);
        for t in self.tracks.iter_mut() {
            t.lv.push(f32::NAN);
            t.fq.push(f32::NAN);
        }
        let snap = self.snap;
        let bh = self.bin_hz();
        for p in pk {
            let mut best: Option<usize> = None;
            let mut bd = 2.5 * bh;
            for (i, t) in self.tracks.iter().enumerate() {
                let d = (t.hz - p.0).abs();
                if d < bd && t.lv.last().is_some_and(|v| v.is_nan()) {
                    bd = d;
                    best = Some(i);
                }
            }
            let i = match best {
                Some(i) => i,
                None => {
                    if self.tracks.len() >= MAX_TRACKS {
                        continue;
                    }
                    self.tracks.push(Track {
                        hz: p.0,
                        first: snap,
                        lv: vec![f32::NAN],
                        fq: vec![f32::NAN],
                        narrow: p.2,
                        last_seen: snap,
                    });
                    self.tracks.len() - 1
                }
            };
            let t = &mut self.tracks[i];
            *t.lv.last_mut().unwrap() = p.1;
            *t.fq.last_mut().unwrap() = p.0 as f32;
            t.narrow = 0.9 * t.narrow + 0.1 * p.2;
            t.hz = 0.8 * t.hz + 0.2 * p.0;
            t.last_seen = snap;
        }
        for t in self.tracks.iter_mut() {
            if t.lv.len() > HIST {
                t.lv.remove(0);
                t.fq.remove(0);
                t.first += 1;
            }
        }
        self.tracks.retain(|t| snap - t.last_seen <= 60);
        self.snap += 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fit_and_judge() {
        let x = |s: i64| (s % 7) as f32 * 1.5;
        let f = fit_levels(x, |s| 2.0 + x(s), 0, 40);
        assert!((f.slope - 1.0).abs() < 1e-6 && f.corr > 0.99);
        assert_eq!(judge(&f), 1);
        let f = fit_levels(x, |s| ((s * 13) % 5) as f32, 0, 40);
        assert_eq!(judge(&f), 0);
        let f = fit_levels(|_| 3.0, |s| s as f32, 0, 40);
        assert_eq!(judge(&f), 3);
    }
}
