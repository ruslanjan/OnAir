// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DTMB demodulator pieces on symbol-rate samples: channel estimate from a PN header, removal of the header's leakage into the
//! frame body (TDS-OFDM), the 3780 point FFT and the equaliser, the single carrier equaliser, and the system information scores.

use crate::defs::*;
use crate::fft::Fft;
use rusty_air_sdr_core::Complex32;
use std::collections::HashMap;

type C64 = num_complex::Complex<f64>;

/// A channel impulse response: taps at lags m = -pre .. post-1 symbols from the nominal position of the header.
#[derive(Clone, Debug, Default)]
pub struct Taps {
    pub pre: usize,
    pub post: usize,
    pub v: Vec<Complex32>,
    /// Noise power per received sample, from the fit residual.
    pub noise: f32,
    /// Variance of the estimate of one tap (noise only).
    pub tap_var: f32,
    pub peak_power: f32,
    pub peak_index: i32,
    /// Fractional lag of the peak (-0.5 .. 0.5).
    pub peak_frac: f32,
    pub energy: f32,
}

impl Taps {
    pub fn at(&self, m: i32) -> Complex32 {
        let i = m + self.pre as i32;
        if i >= 0 && (i as usize) < self.v.len() {
            self.v[i as usize]
        } else {
            Complex32::new(0.0, 0.0)
        }
    }

    /// Zero the taps that do not stand out of the estimation noise and fill in the peak data.
    pub fn clean(&mut self, sigma_tap: f32, threshold: f32) {
        let lim = threshold * sigma_tap;
        self.energy = 0.0;
        self.peak_power = 0.0;
        self.peak_index = 0;
        self.peak_frac = 0.0;
        let l = self.v.len();
        for i in 0..l {
            let mut p = self.v[i].norm_sqr();
            if !(p >= lim) {
                self.v[i] = Complex32::new(0.0, 0.0);
                p = 0.0;
            }
            self.energy += p;
            if p > self.peak_power {
                self.peak_power = p;
                self.peak_index = i as i32 - self.pre as i32;
            }
        }
        let ip = self.peak_index + self.pre as i32;
        if self.peak_power > 0.0 && ip > 0 && (ip as usize) + 1 < l {
            let ip = ip as usize;
            let a = self.v[ip - 1].norm();
            let b = self.peak_power.sqrt();
            let c = self.v[ip + 1].norm();
            let den = a - 2.0 * b + c;
            if den.abs() > 1e-12 {
                self.peak_frac = (0.5 * (a - c) / den).clamp(-0.5, 0.5);
            }
        }
    }
}

/// Least squares estimate of the channel from the PN header.
pub struct HeaderEstimator {
    h: Header,
    pre: usize,
    post: usize,
    t0: usize,
    rows: usize,
    amp: f64,
    minv: Vec<f64>,
    cache: HashMap<(usize, usize), Vec<f64>>,
    chipf: Vec<f32>,
}

impl HeaderEstimator {
    pub fn new(h: Header) -> Self {
        let mut e = HeaderEstimator {
            h,
            pre: 0,
            post: 0,
            t0: 0,
            rows: 0,
            amp: (h.info().power_ratio / 2.0).sqrt(),
            minv: Vec::new(),
            cache: HashMap::new(),
            chipf: Vec::new(),
        };
        e.set_window(16, 64);
        e
    }

    pub fn pre(&self) -> usize {
        self.pre
    }

    pub fn post(&self) -> usize {
        self.post
    }

    pub fn set_window(&mut self, pre: usize, post: usize) {
        let hi = self.h.info();
        let max_total = if hi.cyclic() {
            hi.prefix + hi.suffix
        } else {
            (hi.length + 1) * 10 / 26
        };
        let mut pre = pre;
        let mut post = post.max(1);
        if pre + post > max_total {
            let f = max_total as f64 / (pre + post) as f64;
            pre = (pre as f64 * f) as usize;
            post = ((post as f64 * f) as usize).max(1);
        }
        self.pre = pre;
        self.post = post;
        let l = pre + post;
        if hi.cyclic() {
            self.rows = hi.core;
            let lo = post - 1;
            let hit = hi.length - hi.core - pre;
            self.t0 = (lo + hit) / 2;
        } else {
            self.t0 = post - 1;
            self.rows = hi.length - pre - self.t0;
            if let Some(m) = self.cache.get(&(pre, post)) {
                self.minv = m.clone();
                return;
            }
            let c = pn_chips(self.h);
            let mut a = vec![0f64; l * l];
            for m in 0..l {
                for k in m..l {
                    let mut s = 0.0;
                    for t in self.t0..self.t0 + self.rows {
                        s += c[t + pre - m] as f64 * c[t + pre - k] as f64;
                    }
                    a[m * l + k] = s;
                    a[k * l + m] = s;
                }
            }
            for i in 0..l {
                a[i * l + i] += 1e-3;
            }
            let mut inv = vec![0f64; l * l];
            for i in 0..l {
                inv[i * l + i] = 1.0;
            }
            for col in 0..l {
                let d = a[col * l + col];
                for j in 0..l {
                    a[col * l + j] /= d;
                    inv[col * l + j] /= d;
                }
                for r in 0..l {
                    if r == col {
                        continue;
                    }
                    let f = a[r * l + col];
                    if f == 0.0 {
                        continue;
                    }
                    for j in 0..l {
                        a[r * l + j] -= f * a[col * l + j];
                        inv[r * l + j] -= f * inv[col * l + j];
                    }
                }
            }
            if self.cache.len() >= 24 {
                self.cache.clear();
            }
            self.cache.insert((pre, post), inv.clone());
            self.minv = inv;
        }
    }

    /// r: the header's first sample and what follows (at least the header length); phase: PN phase of the frame.
    pub fn estimate(&mut self, r: &[Complex32], phase: usize, out: &mut Taps) {
        let hi = self.h.info();
        let l = self.pre + self.post;
        let mut c = [0i8; 945];
        pn_header(self.h, phase, &mut c);
        self.chipf.clear();
        self.chipf.extend(c[..hi.length].iter().map(|&v| v as f32));
        let rows = self.rows;
        let t0 = self.t0;
        let x = &r[t0..t0 + rows];
        let energy: f64 = x.iter().map(|v| v.norm_sqr() as f64).sum();
        let mut b = vec![C64::new(0.0, 0.0); l];
        for (mi, bm) in b.iter_mut().enumerate() {
            // b[m] = sum_t r[t] chip[t - m], m = mi - pre
            let start = t0 + self.pre - mi;
            let ch = &self.chipf[start..start + rows];
            let mut ar = [0f32; 8];
            let mut ai = [0f32; 8];
            let full = rows / 8 * 8;
            for (xs, cs) in x[..full].chunks_exact(8).zip(ch[..full].chunks_exact(8)) {
                for k in 0..8 {
                    ar[k] += xs[k].re * cs[k];
                    ai[k] += xs[k].im * cs[k];
                }
            }
            let mut sr: f32 = ar.iter().sum();
            let mut si: f32 = ai.iter().sum();
            for k in full..rows {
                sr += x[k].re * ch[k];
                si += x[k].im * ch[k];
            }
            *bm = C64::new(sr as f64, si as f64);
        }
        let mut g = vec![C64::new(0.0, 0.0); l];
        if hi.cyclic() {
            let sum: C64 = b.iter().sum();
            let p = hi.core as f64;
            for i in 0..l {
                g[i] = (b[i] + sum / (p + 1.0 - l as f64)) / (p + 1.0);
            }
        } else {
            for i in 0..l {
                let row = &self.minv[i * l..(i + 1) * l];
                g[i] = row.iter().zip(b.iter()).map(|(&m, &bv)| bv * m).sum();
            }
        }
        let fit: f64 = g
            .iter()
            .zip(b.iter())
            .map(|(gi, bi)| (gi.conj() * bi).re)
            .sum();
        let resid = (energy - fit).max(0.0);
        out.pre = self.pre;
        out.post = self.post;
        out.noise = (resid / (rows as f64 - l as f64).max(1.0)) as f32;
        out.tap_var = out.noise / (rows as f64 * hi.power_ratio) as f32;
        let inv = C64::new(1.0, 0.0) / (C64::new(1.0, 1.0) * self.amp);
        out.v.clear();
        out.v.extend(g.iter().map(|gi| {
            let v = gi * inv;
            Complex32::new(v.re as f32, v.im as f32)
        }));
        out.energy = 0.0;
        out.peak_power = 0.0;
        out.peak_index = 0;
        out.peak_frac = 0.0;
        for i in 0..l {
            let p = out.v[i].norm_sqr();
            out.energy += p;
            if p > out.peak_power {
                out.peak_power = p;
                out.peak_index = i as i32 - self.pre as i32;
            }
        }
    }
}

/// z[t' + pre] for t' = -pre .. n + post - 1: the received samples of the body (r[pre] is t' = 0) with the leakage of the
/// header before it and of the header after it taken out.
fn remove_leakage(
    r: &[Complex32],
    ha: &Taps,
    chips_a: &[i8],
    hb: &Taps,
    chips_b: &[i8],
    lh: usize,
    amp: f64,
    n: usize,
    z: &mut Vec<Complex32>,
) {
    let pre = ha.pre as i64;
    let post = ha.post as i64;
    let span = n + ha.post + ha.pre;
    z.clear();
    z.extend_from_slice(&r[..span]);
    let pa = Complex32::new(amp as f32, amp as f32);
    let lh = lh as i64;
    let n = n as i64;
    for (mi, &h) in ha.v.iter().enumerate() {
        if h == Complex32::new(0.0, 0.0) {
            continue;
        }
        let m = mi as i64 - ha.pre as i64;
        let hv = h * pa;
        for tp in -pre..post {
            let c = tp + lh - m;
            if c < 0 || c >= lh {
                continue;
            }
            z[(tp + pre) as usize] -= hv * chips_a[c as usize] as f32;
        }
    }
    for (mi, &h) in hb.v.iter().enumerate() {
        if h == Complex32::new(0.0, 0.0) {
            continue;
        }
        let m = mi as i64 - hb.pre as i64;
        let hv = h * pa;
        for tp in n - pre..n + post {
            let c = tp - n - m;
            if c < 0 || c >= lh {
                continue;
            }
            z[(tp + pre) as usize] -= hv * chips_b[c as usize] as f32;
        }
    }
}

fn header_difference(ha: &Taps, hb: &Taps) -> f32 {
    let lo = -(ha.pre.max(hb.pre) as i32);
    let hi = ha.post.max(hb.post) as i32;
    (lo..hi).map(|m| (ha.at(m) - hb.at(m)).norm_sqr()).sum()
}

/// Removes the header leakage, folds the body and takes the FFT; gives the equalised carriers.
pub struct BodyEqualizer {
    fft: Fft,
    z: Vec<Complex32>,
    y: Vec<Complex32>,
    hh: Vec<Complex32>,
}

impl Default for BodyEqualizer {
    fn default() -> Self {
        BodyEqualizer {
            fft: Fft::new(BODY),
            z: Vec::new(),
            y: vec![Complex32::new(0.0, 0.0); BODY],
            hh: vec![Complex32::new(0.0, 0.0); BODY],
        }
    }
}

impl BodyEqualizer {
    /// The frequency response of the last run.
    pub fn response(&self) -> &[Complex32] {
        &self.hh
    }

    /// r: starts `ha.pre` symbols before the first symbol of the body and holds at least BODY + pre + post symbols. ha / hb:
    /// cleaned taps of the header before / after (the same window), chips_a / chips_b their chips. bins: the 3780 equalised
    /// carriers (FFT bin order), var: noise variance of each.
    pub fn run(
        &mut self,
        r: &[Complex32],
        ha: &Taps,
        chips_a: &[i8],
        hb: &Taps,
        chips_b: &[i8],
        lh: usize,
        amp: f64,
        bins: &mut [Complex32],
        var: &mut [f32],
    ) {
        let n = BODY;
        let pre = ha.pre;
        let post = ha.post;
        remove_leakage(r, ha, chips_a, hb, chips_b, lh, amp, n, &mut self.z);
        for t in 0..n {
            self.y[t] = self.z[t + pre];
        }
        for t in 0..post {
            self.y[t] += self.z[n + t + pre];
        }
        for t in n - pre..n {
            self.y[t] += self.z[t + pre - n];
        }
        self.fft.forward(&mut self.y);
        let norm = 1.0 / (n as f32).sqrt();
        self.hh
            .iter_mut()
            .for_each(|v| *v = Complex32::new(0.0, 0.0));
        for (mi, &v) in ha.v.iter().enumerate() {
            let m = (mi as i64 - ha.pre as i64).rem_euclid(n as i64) as usize;
            self.hh[m] += v * 0.5;
        }
        for (mi, &v) in hb.v.iter().enumerate() {
            let m = (mi as i64 - hb.pre as i64).rem_euclid(n as i64) as usize;
            self.hh[m] += v * 0.5;
        }
        self.fft.forward(&mut self.hh);
        // the channel moving between the headers is an error of the carriers that no noise estimate sees
        let noise = 0.5 * (ha.noise + hb.noise) + 0.25 * header_difference(ha, hb);
        for k in 0..n {
            let h = self.hh[k];
            let den = h.norm_sqr().max(1e-9);
            bins[k] = self.y[k] * norm * h.conj() / den;
            var[k] = noise / den;
        }
    }
}

/// Body of a single carrier frame (C=1): the 3780 symbols in transmit order, after the leakage of the headers is removed and the
/// channel is undone by a 4096 point frequency domain minimum mean square error filter.
pub struct SingleCarrierEqualizer {
    fft: Fft,
    z: Vec<Complex32>,
    y: Vec<Complex32>,
    hh: Vec<Complex32>,
}

pub const SC_FFT: usize = 4096;

impl Default for SingleCarrierEqualizer {
    fn default() -> Self {
        SingleCarrierEqualizer {
            fft: Fft::new(SC_FFT),
            z: Vec::new(),
            y: vec![Complex32::new(0.0, 0.0); SC_FFT],
            hh: vec![Complex32::new(0.0, 0.0); SC_FFT],
        }
    }
}

impl SingleCarrierEqualizer {
    pub fn run(
        &mut self,
        r: &[Complex32],
        ha: &Taps,
        chips_a: &[i8],
        hb: &Taps,
        chips_b: &[i8],
        lh: usize,
        amp: f64,
        sym: &mut [Complex32],
        var: &mut [f32],
    ) {
        let n = BODY;
        let p = SC_FFT;
        let pre = ha.pre;
        let post = ha.post;
        remove_leakage(r, ha, chips_a, hb, chips_b, lh, amp, n, &mut self.z);
        let span = (n + pre + post - 1).min(self.z.len());
        self.y
            .iter_mut()
            .for_each(|v| *v = Complex32::new(0.0, 0.0));
        for i in 0..span {
            self.y[(i as i64 - pre as i64).rem_euclid(p as i64) as usize] = self.z[i];
        }
        self.fft.forward(&mut self.y);
        self.hh
            .iter_mut()
            .for_each(|v| *v = Complex32::new(0.0, 0.0));
        for (mi, &v) in ha.v.iter().enumerate() {
            self.hh[(mi as i64 - ha.pre as i64).rem_euclid(p as i64) as usize] += v * 0.5;
        }
        for (mi, &v) in hb.v.iter().enumerate() {
            self.hh[(mi as i64 - hb.pre as i64).rem_euclid(p as i64) as usize] += v * 0.5;
        }
        self.fft.forward(&mut self.hh);
        let noise = 0.5 * (ha.noise + hb.noise) + 0.25 * header_difference(ha, hb);
        let lambda = (noise * span as f32 / n as f32).max(1e-9);
        let mut gsum = 0f64;
        for k in 0..p {
            let h = self.hh[k];
            let pw = h.norm_sqr();
            gsum += (pw / (pw + lambda)) as f64;
            self.y[k] *= h.conj() / (pw + lambda);
        }
        let g = ((gsum / p as f64) as f32).max(1e-3);
        self.fft.inverse(&mut self.y);
        let scale = 1.0 / (p as f32 * g);
        let v = ((1.0 - g) / g).max(1e-9);
        for t in 0..n {
            sym[t] = self.y[t] * scale;
            var[t] = v;
        }
    }
}

/// Correlation of the 36 equalised system information symbols with the 22 words (index 3 .. 24), weighted by w (1 / noise
/// variance). scores[i] in -1 .. 1 for index i + 3.
pub fn si_scores(si: &[Complex32], w: &[f32]) -> [f32; 22] {
    let r2 = std::f32::consts::FRAC_1_SQRT_2;
    let v: Vec<f32> = si.iter().map(|s| (s.re + s.im) * r2).collect();
    let sw: f32 = w.iter().sum();
    let mut out = [0f32; 22];
    for (i, o) in out.iter_mut().enumerate() {
        let chips = si_chips(i + 3);
        let acc: f32 = (0..SI_SYMBOLS)
            .map(|s| w[s] * v[s] * if chips[s] != 0 { 1.0 } else { -1.0 })
            .sum();
        *o = if sw > 0.0 && acc.is_finite() {
            acc / sw
        } else {
            0.0
        };
    }
    out
}
