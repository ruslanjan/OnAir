// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Stage 3a: the symbol rate. Four estimators and a vote:
//! * cyclostationary: the line at the symbol rate in the spectrum of |x|^2,
//! * spectral line: the line in the spectrum of the squared derivative of the
//!   symbol signal (transitions),
//! * zero crossing: the period that best fits all crossing instants,
//! * autocorrelation: the spacing of the peaks in the autocorrelation of the
//!   transition indicator.

use super::classify::{Mod, inst_freq, kmeans1d};
use crate::util::{Cf, fft, next_pow2};
use num_complex::Complex64;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum RateMethod {
    Cyclostationary,
    SpectralLine,
    ZeroCrossing,
    Autocorrelation,
}

impl RateMethod {
    pub fn name(self) -> &'static str {
        match self {
            RateMethod::Cyclostationary => "cyclostationary",
            RateMethod::SpectralLine => "spectral line",
            RateMethod::ZeroCrossing => "zero crossing",
            RateMethod::Autocorrelation => "autocorrelation",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct RateEstimate {
    pub method: RateMethod,
    pub baud: f64,
    pub strength: f64,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct RateResult {
    pub baud: f64,
    pub confidence: f64,
    pub methods: Vec<RateEstimate>,
}

fn zero() -> Complex64 {
    Complex64::new(0.0, 0.0)
}

/// Accumulated power spectrum of real segments (mean removed), zero-padded
/// x4; the strongest whitened line.
fn line_in(segs: &[Vec<f64>], fs: f64, m: RateMethod, min_baud: f64) -> RateEstimate {
    let mut r = RateEstimate {
        method: m,
        baud: 0.0,
        strength: 0.0,
    };
    let mx = segs.iter().map(|s| s.len()).max().unwrap_or(0);
    if mx < 32 {
        return r;
    }
    let blk = next_pow2(mx).min(65536);
    let n = blk * 4;
    let mut acc = vec![0f64; n / 2];
    let mut b = vec![zero(); n];
    let mut used = 0usize;
    for s in segs {
        let mut st = 0;
        while st < s.len() && used < (1 << 21) {
            let e = s.len().min(st + blk);
            if e - st < 32 {
                break;
            }
            let mean = s[st..e].iter().sum::<f64>() / (e - st) as f64;
            b.iter_mut().for_each(|v| *v = zero());
            for i in st..e {
                b[i - st] = Complex64::new(s[i] - mean, 0.0);
            }
            fft(&mut b, false);
            for i in 0..n / 2 {
                acc[i] += b[i].norm_sqr();
            }
            used += e - st;
            st += blk;
        }
    }
    let lo = (n / blk * 3)
        .max(8)
        .max((min_baud * n as f64 / fs) as usize);
    let hi = (n as f64 / 2.2) as usize;
    if hi <= lo + 4 {
        return r;
    }
    // whiten: divide by a wide running mean so a sloping continuum does not win
    let w = (n / 256).max(16);
    let mut cs = vec![0f64; acc.len() + 1];
    for i in 0..acc.len() {
        cs[i + 1] = cs[i] + acc[i];
    }
    let base: Vec<f64> = (0..acc.len())
        .map(|i| {
            let a = i.saturating_sub(w);
            let e = acc.len().min(i + w + 1);
            (cs[e] - cs[a]) / (e - a) as f64
        })
        .collect();
    let mut pk = lo;
    let mut best = 0.0;
    for i in lo..hi {
        let v = if base[i] > 0.0 { acc[i] / base[i] } else { 0.0 };
        if v > best {
            best = v;
            pk = i;
        }
    }
    let mut d = 0.0;
    if pk > 0 && pk + 1 < acc.len() {
        let (a, c0, c) = (acc[pk - 1], acc[pk], acc[pk + 1]);
        let den = a - 2.0 * c0 + c;
        if den != 0.0 {
            d = (0.5 * (a - c) / den).clamp(-0.5, 0.5);
        }
    }
    r.baud = (pk as f64 + d) * fs / n as f64;
    r.strength = ((best - 3.0) / 30.0).clamp(0.0, 1.0);
    r
}

fn centre_level(s: &[f32]) -> Vec<f64> {
    if s.is_empty() {
        return Vec::new();
    }
    let c = kmeans1d(s, 2, 25);
    let mid = 0.5 * (c[0] as f64 + c[1] as f64);
    s.iter().map(|v| *v as f64 - mid).collect()
}

/// `min_baud` (all the estimators): the lowest rate looked for. A frame or
/// slot period (the 30 ms of DMR) makes stronger lines than the symbols do,
/// and the bandwidth gives a lower limit to the symbol rate.
pub fn rate_cyclo(segs: &[Vec<Cf>], fs: f64, min_baud: f64) -> RateEstimate {
    let p: Vec<Vec<f64>> = segs
        .iter()
        .map(|s| s.iter().map(|v| v.norm_sqr() as f64).collect())
        .collect();
    line_in(&p, fs, RateMethod::Cyclostationary, min_baud)
}

pub fn rate_spectral_line(segs: &[Vec<f32>], fs: f64, min_baud: f64) -> RateEstimate {
    let p: Vec<Vec<f64>> = segs
        .iter()
        .map(|s| {
            let mut q = vec![0f64; s.len()];
            for i in 1..s.len() {
                let d = s[i] as f64 - s[i - 1] as f64;
                q[i] = d * d;
            }
            q
        })
        .collect();
    line_in(&p, fs, RateMethod::SpectralLine, min_baud)
}

pub fn rate_zero_crossing(segs: &[Vec<f32>], fs: f64) -> RateEstimate {
    let mut r = RateEstimate {
        method: RateMethod::ZeroCrossing,
        baud: 0.0,
        strength: 0.0,
    };
    let mut times: Vec<Vec<f64>> = Vec::new();
    let mut iv: Vec<f64> = Vec::new();
    let mut total = 0usize;
    for s0 in segs {
        let s = centre_level(s0);
        if s.len() < 16 {
            continue;
        }
        let sd = (s.iter().map(|v| v * v).sum::<f64>() / s.len() as f64).sqrt();
        let h = 0.25 * sd;
        let mut t = Vec::new();
        let mut state = 0i32;
        for i in 1..s.len() {
            let ns = if s[i] > h {
                1
            } else if s[i] < -h {
                -1
            } else {
                state
            };
            if state != 0 && ns != state {
                // the real zero crossing just before the trigger
                let mut j = i;
                while j > 1 && (s[j] > 0.0) == (s[i] > 0.0) {
                    j -= 1;
                }
                let (a, b) = (s[j], s[j + 1]);
                t.push(j as f64 + if a != b { a / (a - b) } else { 0.5 });
            }
            state = ns;
        }
        for w in t.windows(2) {
            iv.push(w[1] - w[0]);
        }
        total += t.len();
        times.push(t);
        if total > 40000 {
            break;
        }
    }
    if iv.len() < 8 {
        return r;
    }
    iv.sort_by(|a, b| a.total_cmp(b));
    // single-symbol runs are the commonest interval: the median of the
    // shortest fifth (ignoring noise glitches)
    let a = iv.len() / 50;
    let e = (a + 1).max(iv.len() / 5);
    let t0 = iv[(a + e) / 2].max(1.5);
    let score = |tp: f64| -> f64 {
        let mut num = 0.0;
        let mut cnt = 0usize;
        for t in &times {
            if t.len() < 2 {
                continue;
            }
            let (mut c, mut s) = (0.0f64, 0.0f64);
            for v in t {
                let ph = 2.0 * PI * (v - t[0]) / tp;
                c += ph.cos();
                s += ph.sin();
            }
            num += (c * c + s * s).sqrt();
            cnt += t.len();
        }
        if cnt > 0 { num / cnt as f64 } else { 0.0 }
    };
    let span = times
        .iter()
        .filter(|t| !t.is_empty())
        .map(|t| t[t.len() - 1] - t[0])
        .fold(0.0, f64::max);
    let mut best = t0;
    let mut bs = -1.0;
    for i in -150..=150 {
        let tp = t0 * (1.0 + 0.25 * i as f64 / 150.0);
        if tp < 1.2 {
            continue;
        }
        let v = score(tp);
        if v > bs {
            bs = v;
            best = tp;
        }
    }
    let mut step = t0 * 0.25 / 150.0;
    let min_step = best * best / span.max(best) * 0.01;
    while step > min_step {
        step /= 4.0;
        let mut b2 = best;
        for i in -4..=4 {
            let tp = best + i as f64 * step;
            let v = score(tp);
            if v > bs {
                bs = v;
                b2 = tp;
            }
        }
        best = b2;
    }
    // a sub-multiple of the true period fits equally well; take the largest
    // that still fits
    for k in [3.0, 2.0] {
        let v = score(best * k);
        if v > 0.92 * bs.clamp(0.0, 1.0) && best * k < t0 * 1.6 {
            best *= k;
            bs = v;
            break;
        }
    }
    // the shortest interval need not be one symbol (Miller): half the period
    // fitting clearly better wins
    if score(best / 2.0) > bs + 0.1 && best / 2.0 >= 1.5 {
        best /= 2.0;
        bs = score(best);
    }
    r.baud = fs / best;
    r.strength = bs.clamp(0.0, 1.0);
    r
}

pub fn rate_autocorr(segs: &[Vec<f32>], fs: f64, min_baud: f64) -> RateEstimate {
    let mut r = RateEstimate {
        method: RateMethod::Autocorrelation,
        baud: 0.0,
        strength: 0.0,
    };
    let mx = segs.iter().map(|s| s.len()).max().unwrap_or(0);
    if mx < 64 {
        return r;
    }
    let blk = next_pow2(mx).min(32768);
    let n = blk * 2;
    let mut rr = vec![0f64; n];
    let mut b = vec![zero(); n];
    for s0 in segs {
        let s = centre_level(s0);
        let mut st = 0;
        while st + 32 < s.len() {
            let e = s.len().min(st + blk);
            b.iter_mut().for_each(|v| *v = zero());
            let tr = |i: usize| {
                if (s[i] > 0.0) != (s[i - 1] > 0.0) {
                    1.0
                } else {
                    0.0
                }
            };
            let mut mean = 0.0;
            for i in st + 1..e {
                mean += tr(i);
            }
            mean /= (e - st) as f64;
            for i in st + 1..e {
                b[i - st] = Complex64::new(tr(i) - mean, 0.0);
            }
            fft(&mut b, false);
            for v in b.iter_mut() {
                *v = Complex64::new(v.norm_sqr(), 0.0);
            }
            fft(&mut b, true);
            for i in 0..n {
                rr[i] += b[i].re;
            }
            st += blk;
        }
    }
    let mut max_lag = (blk / 4).min(4096);
    if min_baud > 0.0 {
        max_lag = max_lag.min((fs / min_baud) as usize + 2);
    }
    if max_lag < 8 {
        return r;
    }
    let mut s = vec![0f64; max_lag];
    for l in 1..max_lag - 1 {
        s[l] = rr[l - 1] * 0.25 + rr[l] * 0.5 + rr[l + 1] * 0.25;
    }
    let mut mxv = 0.0f64;
    for v in &s[2..max_lag - 1] {
        mxv = mxv.max(*v);
    }
    if mxv <= 0.0 {
        return r;
    }
    let mut t1 = 0;
    for l in 2..max_lag - 1 {
        if s[l] >= s[l - 1] && s[l] >= s[l + 1] && s[l] > 0.6 * mxv {
            t1 = l;
            break;
        }
    }
    if t1 == 0 {
        return r;
    }
    let (mut sxy, mut sxx) = (0.0f64, 0.0f64);
    for k in 1..=12 {
        let kf = k as f64;
        let c = kf
            * t1 as f64
            * if sxx > 0.0 {
                (sxy / sxx) / t1 as f64
            } else {
                1.0
            };
        let a = (c - t1 as f64 * 0.3).max(2.0) as usize;
        let e = (max_lag - 2).min((c + t1 as f64 * 0.3).max(0.0) as usize);
        if e <= a {
            break;
        }
        let mut p = a;
        for l in a..=e {
            if s[l] > s[p] {
                p = l;
            }
        }
        if s[p] < 0.4 * mxv {
            break;
        }
        let (y0, y1, y2) = (s[p - 1], s[p], s[p + 1]);
        let den = y0 - 2.0 * y1 + y2;
        let pos = p as f64
            + if den != 0.0 {
                (0.5 * (y0 - y2) / den).clamp(-0.5, 0.5)
            } else {
                0.0
            };
        sxy += kf * pos;
        sxx += kf * kf;
    }
    let t = if sxx > 0.0 { sxy / sxx } else { t1 as f64 };
    let half = (max_lag - 1).min((t * 1.5).round() as usize);
    let trough = s[half].max(0.0);
    r.baud = fs / t;
    r.strength = ((s[t1] - trough) / s[t1].max(1e-30)).clamp(0.0, 1.0);
    r
}

/// Combine: rates that agree within 2 % vote; 2x and 3x of a candidate
/// lend support.
pub fn combine_rates(m: &[RateEstimate]) -> RateResult {
    let mut rr = RateResult {
        methods: m.to_vec(),
        ..Default::default()
    };
    let total: f64 = m.iter().filter(|e| e.baud > 0.0).map(|e| e.strength).sum();
    if total <= 0.0 {
        return rr;
    }
    let mut best_w = -1.0;
    let mut best_rate = 0.0;
    for c in m {
        if c.baud <= 0.0 || c.strength <= 0.0 {
            continue;
        }
        let (mut w, mut sw, mut swr) = (0.0, 0.0, 0.0);
        for e in m {
            if e.baud <= 0.0 {
                continue;
            }
            if (e.baud / c.baud - 1.0).abs() < 0.02 {
                let vw = e.strength
                    * if e.method == RateMethod::ZeroCrossing {
                        4.0
                    } else {
                        1.0
                    };
                w += e.strength;
                sw += vw;
                swr += vw * e.baud;
            } else {
                for k in [2.0, 3.0] {
                    if (e.baud / (k * c.baud) - 1.0).abs() < 0.02 {
                        w += 0.7 * e.strength;
                    }
                }
            }
        }
        if c.method == RateMethod::ZeroCrossing {
            w += 0.25 * c.strength;
        }
        if w > best_w && sw > 0.0 {
            best_w = w;
            best_rate = swr / sw;
        }
    }
    if best_rate <= 0.0 {
        return rr;
    }
    rr.baud = best_rate;
    let mx = m
        .iter()
        .filter(|e| e.baud > 0.0 && (e.baud / best_rate - 1.0).abs() < 0.02)
        .map(|e| e.strength)
        .fold(0.0, f64::max);
    rr.confidence = ((best_w / total).min(1.0) * (0.5 + 0.5 * mx)).clamp(0.0, 1.0);
    rr
}

/// The real signal that the rate estimators and the real slicer use: the
/// frequency for FSK, else the envelope.
pub fn symbol_signal(x: &[Cf], fs: f64, m: Mod) -> Vec<f32> {
    if m.is_fsk() {
        return inst_freq(x, fs);
    }
    x.iter().map(|v| v.norm()).collect()
}
