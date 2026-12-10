// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Measurements on transmit samples (port of `core/src/tx/tx_measure.cpp` and the level helpers of `tx.cpp`):
//! power spectrum, occupied bandwidth (99 % and -26 dB), PAPR, adjacent-channel power ratio, a check against a
//! spectral mask, the soft limiter of the output stage, and the impairments of a loopback check.

use rusty_air_sdr_core::Complex32;
use rustfft::FftPlanner;
use rustfft::num_complex::Complex64;
use std::f64::consts::PI;

/// An averaged power spectrum (Hann window, 50 % overlap). Bins are in frequency order: bin 0 is -rate/2,
/// bin n/2 is DC. `pw` is linear power per bin; the sum of `pw` is the mean power of the samples.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Psd {
    pub pw: Vec<f64>,
    pub rate_hz: f64,
    pub bin_hz: f64,
}

impl Psd {
    pub fn freq_of(&self, bin: usize) -> f64 {
        (bin as f64 - self.pw.len() as f64 / 2.0) * self.bin_hz
    }
    /// 10 log10 of a bin (-200 for zero).
    pub fn db(&self, bin: usize) -> f64 {
        match self.pw.get(bin) {
            Some(&p) if p > 1e-20 => 10.0 * p.log10(),
            _ => -200.0,
        }
    }
    pub fn is_empty(&self) -> bool {
        self.pw.is_empty()
    }
}

/// Welch power spectrum of `x` with an FFT of `nfft` (a power of two from 8) and at most `max_seg` segments.
pub fn welch_psd(x: &[Complex32], rate_hz: f64, nfft: usize, max_seg: usize) -> Psd {
    if x.len() < 8 || !(rate_hz.is_finite() && rate_hz > 0.0) {
        return Psd::default();
    }
    let nf = nfft.clamp(8, 1 << 20).next_power_of_two();
    let l = x.len().min(nf);
    let w: Vec<f64> = (0..l)
        .map(|i| 0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / l as f64).cos())
        .collect();
    let sw2: f64 = w.iter().map(|v| v * v).sum();
    let (nseg, step) = if x.len() > l {
        let hop = (l / 2).max(1);
        let avail = (x.len() - l) / hop + 1;
        let nseg = avail.min(max_seg.max(1));
        (
            nseg,
            if nseg > 1 {
                (x.len() - l) / (nseg - 1)
            } else {
                1
            },
        )
    } else {
        (1, 1)
    };
    let fft = FftPlanner::<f64>::new().plan_fft_forward(nf);
    let mut a = vec![Complex64::default(); nf];
    let mut pw = vec![0.0; nf];
    for s in 0..nseg {
        let seg = &x[s * step..];
        for (i, v) in a.iter_mut().enumerate() {
            *v = if i < l {
                let c = seg[i];
                let (re, im) = if c.re.is_finite() && c.im.is_finite() {
                    (c.re, c.im)
                } else {
                    (0.0, 0.0)
                };
                Complex64::new(f64::from(re) * w[i], f64::from(im) * w[i])
            } else {
                Complex64::default()
            };
        }
        fft.process(&mut a);
        for (k, v) in a.iter().enumerate() {
            pw[(k + nf / 2) % nf] += v.norm_sqr();
        }
    }
    let norm = 1.0 / (nseg as f64 * nf as f64 * sw2);
    pw.iter_mut().for_each(|v| *v *= norm);
    Psd {
        pw,
        rate_hz,
        bin_hz: rate_hz / nf as f64,
    }
}

/// The bandwidth that holds `fraction` (0.99) of the power, the same share cut from each side. 0 when empty.
pub fn obw_hz(p: &Psd, fraction: f64) -> f64 {
    if p.is_empty() {
        return 0.0;
    }
    let tot: f64 = p.pw.iter().sum();
    if tot <= 0.0 {
        return 0.0;
    }
    let cut = tot * (1.0 - fraction.clamp(0.0, 1.0)) / 2.0;
    let (mut a, mut b) = (0, p.pw.len() - 1);
    let (mut lo, mut hi) = (0.0, 0.0);
    while a < b && lo + p.pw[a] <= cut {
        lo += p.pw[a];
        a += 1;
    }
    while b > a && hi + p.pw[b] <= cut {
        hi += p.pw[b];
        b -= 1;
    }
    (b - a + 1) as f64 * p.bin_hz
}

/// The distance between the outermost bins within `db_below_peak` of the highest bin of the spectrum smoothed
/// over `smooth_hz` (0: 8 bins).
pub fn obw_below_peak_hz(p: &Psd, db_below_peak: f64, smooth_hz: f64) -> f64 {
    if p.is_empty() {
        return 0.0;
    }
    let n = p.pw.len();
    let m = if smooth_hz > 0.0 {
        (smooth_hz / p.bin_hz).round().max(1.0) as usize
    } else {
        8
    }
    .min(n);
    let mut pre = vec![0.0; n + 1];
    for i in 0..n {
        pre[i + 1] = pre[i] + p.pw[i];
    }
    let s: Vec<f64> = (0..n)
        .map(|i| {
            let lo = i.saturating_sub(m / 2);
            let hi = (lo + m).min(n);
            (pre[hi] - pre[lo]) / (hi - lo) as f64
        })
        .collect();
    let pk = s.iter().fold(0.0f64, |a, &b| a.max(b));
    if pk <= 0.0 {
        return 0.0;
    }
    let thr = pk * 10f64.powf(-db_below_peak / 10.0);
    let a = s.iter().position(|&v| v >= thr);
    let b = s.iter().rposition(|&v| v >= thr);
    match (a, b) {
        (Some(a), Some(b)) => (b - a + 1) as f64 * p.bin_hz,
        _ => 0.0,
    }
}

/// The power-weighted centre of the spectrum, Hz from the middle.
pub fn centroid_hz(p: &Psd) -> f64 {
    let tot: f64 = p.pw.iter().sum();
    if tot <= 0.0 {
        return 0.0;
    }
    p.pw.iter()
        .enumerate()
        .map(|(i, &v)| v * p.freq_of(i))
        .sum::<f64>()
        / tot
}

/// Peak and RMS of the magnitude (dB re full scale 1.0) and their ratio.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Papr {
    pub peak_db: f64,
    pub rms_db: f64,
    pub papr_db: f64,
    pub peak: f64,
}

pub fn papr(x: &[Complex32]) -> Papr {
    let mut r = Papr {
        peak_db: -200.0,
        rms_db: -200.0,
        papr_db: 0.0,
        peak: 0.0,
    };
    if x.len() < 2 {
        return r;
    }
    let (mut pk, mut sum) = (0.0f64, 0.0f64);
    for c in x.iter().filter(|c| c.re.is_finite() && c.im.is_finite()) {
        let p = f64::from(c.norm_sqr());
        pk = pk.max(p);
        sum += p;
    }
    if sum <= 0.0 {
        return r;
    }
    r.peak = pk.sqrt();
    r.peak_db = 10.0 * pk.log10();
    r.rms_db = 10.0 * (sum / x.len() as f64).log10();
    r.papr_db = r.peak_db - r.rms_db;
    r
}

/// The PAPR that only `prob` (0.001) of the samples exceed, dB.
pub fn papr_at_probability_db(x: &[Complex32], prob: f64) -> f64 {
    if x.len() < 2 {
        return 0.0;
    }
    let mut pw: Vec<f64> = x
        .iter()
        .map(|c| {
            if c.re.is_finite() && c.im.is_finite() {
                f64::from(c.norm_sqr())
            } else {
                0.0
            }
        })
        .collect();
    let sum: f64 = pw.iter().sum();
    if sum <= 0.0 {
        return 0.0;
    }
    let n = pw.len();
    let k = (((1.0 - prob.clamp(0.0, 1.0)) * n as f64).floor() as usize).min(n - 1);
    pw.select_nth_unstable_by(k, |a, b| a.total_cmp(b));
    10.0 * (pw[k].max(1e-30) / (sum / n as f64)).log10()
}

/// Adjacent-channel power ratio: dB of a channel `chan_hz` wide at `offset_hz` either side against the own
/// channel. A side outside the sampled span is None.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Acpr {
    pub lower_db: Option<f64>,
    pub upper_db: Option<f64>,
}

fn band_power(p: &Psd, c: f64, w: f64) -> Option<f64> {
    let half = p.rate_hz / 2.0;
    if c - w / 2.0 < -half || c + w / 2.0 > half {
        return None;
    }
    Some(
        (0..p.pw.len())
            .filter(|&i| (p.freq_of(i) - c).abs() <= w / 2.0)
            .map(|i| p.pw[i])
            .sum(),
    )
}

pub fn acpr(p: &Psd, chan_hz: f64, offset_hz: f64, center_hz: f64) -> Acpr {
    let mut r = Acpr::default();
    if p.is_empty() || chan_hz <= 0.0 {
        return r;
    }
    let Some(own) = band_power(p, center_hz, chan_hz).filter(|&v| v > 0.0) else {
        return r;
    };
    let db = |v: f64| 10.0 * (v.max(1e-30) / own).log10();
    r.lower_db = band_power(p, center_hz - offset_hz, chan_hz).map(db);
    r.upper_db = band_power(p, center_hz + offset_hz, chan_hz).map(db);
    r
}

/// A spectral mask: the limit in dB relative to the mean power density in the occupied band, by distance from
/// the centre (linear in dB between points).
#[derive(Debug, Clone, PartialEq)]
pub struct Mask {
    pub name: String,
    /// False: a generic shape, not the mode's own standard.
    pub regulatory: bool,
    pub pts: Vec<(f64, f64)>,
}

impl Mask {
    pub fn limit_at(&self, offset_hz: f64) -> f64 {
        let o = offset_hz.abs();
        let Some(first) = self.pts.first() else {
            return 0.0;
        };
        if o <= first.0 {
            return first.1;
        }
        for w in self.pts.windows(2) {
            if o <= w[1].0 {
                let t = (o - w[0].0) / (w[1].0 - w[0].0).max(1e-9);
                return w[0].1 + t * (w[1].1 - w[0].1);
            }
        }
        self.pts.last().map_or(0.0, |p| p.1)
    }
}

/// 0 dB to the band edge, -30 dB at 0.75 x the width from the centre, -50 dB from 1.5 x the width.
pub fn generic_mask(bw: f64) -> Mask {
    Mask {
        name: "generic shoulder (not a standard's mask)".into(),
        regulatory: false,
        pts: vec![
            (0.0, 0.0),
            (0.5 * bw, 0.0),
            (0.75 * bw, -30.0),
            (1.5 * bw, -50.0),
        ],
    }
}

/// The result of a mask check. `worst_excess_db` > 0 is a violation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MaskResult {
    pub valid: bool,
    pub pass: bool,
    pub worst_excess_db: f64,
    pub at_hz: f64,
    pub ref_db: f64,
}

pub fn check_mask(p: &Psd, m: &Mask, bw: f64, center_hz: f64) -> MaskResult {
    let mut r = MaskResult {
        valid: false,
        pass: true,
        worst_excess_db: -200.0,
        at_hz: 0.0,
        ref_db: 0.0,
    };
    if p.is_empty() || bw <= 0.0 {
        return r;
    }
    let inside: Vec<usize> = (0..p.pw.len())
        .filter(|&i| (p.freq_of(i) - center_hz).abs() <= bw / 2.0)
        .collect();
    let sum: f64 = inside.iter().map(|&i| p.pw[i]).sum();
    if inside.is_empty() || sum <= 0.0 {
        return r;
    }
    r.ref_db = 10.0 * (sum / inside.len() as f64).log10();
    let half = p.rate_hz / 2.0;
    if (half - center_hz).max(half + center_hz) < 0.75 * bw {
        return r; // the span does not reach past the band
    }
    r.valid = true;
    for i in 0..p.pw.len() {
        let off = p.freq_of(i) - center_hz;
        if off.abs() <= bw / 2.0 {
            continue;
        }
        let ex = p.db(i) - r.ref_db - m.limit_at(off);
        if ex > r.worst_excess_db {
            r.worst_excess_db = ex;
            r.at_hz = off;
        }
    }
    r.pass = r.worst_excess_db <= 0.0;
    r
}

// ---- the output stage -----------------------------------------------------------------------------------------

/// The soft limiter on every block before it reaches the sink: magnitudes up to 0.9 pass untouched, above that
/// the magnitude is rounded smoothly towards 1.0 (never above), the phase is kept; NaN and infinity become 0.
/// Returns (the largest input magnitude, the count of samples limited).
pub fn soft_limit(x: &mut [Complex32]) -> (f32, usize) {
    const KNEE: f32 = 0.9;
    const ROOM: f32 = 1.0 - KNEE;
    let mut peak2 = 0f32;
    let mut lim = 0;
    for v in x.iter_mut() {
        if !(v.re.is_finite() && v.im.is_finite()) {
            *v = Complex32::default();
            continue;
        }
        let m2 = v.norm_sqr();
        peak2 = peak2.max(m2);
        if m2 <= KNEE * KNEE {
            continue;
        }
        let m = m2.sqrt();
        let k = (KNEE + ROOM * ((m - KNEE) / ROOM).tanh()) / m;
        *v *= k;
        lim += 1;
    }
    (peak2.sqrt(), lim)
}

/// Peak and RMS of the magnitude (full scale 1.0).
pub fn level(x: &[Complex32]) -> (f32, f32) {
    if x.is_empty() {
        return (0.0, 0.0);
    }
    let mut pk = 0f32;
    let mut acc = 0f64;
    for v in x {
        let m2 = v.norm_sqr();
        if m2.is_finite() {
            pk = pk.max(m2);
            acc += f64::from(m2);
        }
    }
    (pk.sqrt(), (acc / x.len() as f64).sqrt() as f32)
}

/// dBm of a power in watts.
pub fn watts_to_dbm(w: f64) -> f64 {
    10.0 * (w.max(1e-15) * 1000.0).log10()
}

// ---- impairments of a loopback check ----------------------------------------------------------------------------

/// A small deterministic random generator (xorshift64*).
#[derive(Debug, Clone)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Rng {
        Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }
    /// Uniform in (0, 1).
    pub fn uniform(&mut self) -> f64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        let v = self.0.wrapping_mul(0x2545_F491_4F6C_DD1D);
        ((v >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }
    pub fn gauss(&mut self) -> f64 {
        (-2.0 * self.uniform().ln()).sqrt() * (2.0 * PI * self.uniform()).cos()
    }
}

/// Add white noise for an SNR (signal power to noise power over the whole sample-rate band) and a frequency
/// offset. Deterministic for a seed.
pub fn impair(x: &mut [Complex32], rate_hz: f64, snr_db: f64, cfo_hz: f64, seed: u64) {
    if x.is_empty() || rate_hz.is_nan() || rate_hz <= 0.0 {
        return;
    }
    let p0 = x.iter().map(|c| f64::from(c.norm_sqr())).sum::<f64>() / x.len() as f64;
    if cfo_hz != 0.0 && cfo_hz.is_finite() {
        let w = 2.0 * PI * cfo_hz / rate_hz;
        for (i, v) in x.iter_mut().enumerate() {
            let a = w * i as f64;
            *v *= Complex32::new(a.cos() as f32, a.sin() as f32);
        }
    }
    if snr_db.is_finite() && snr_db < 99.0 {
        let sigma = (p0.max(1e-30) / 10f64.powf(snr_db / 10.0) / 2.0).sqrt();
        let mut g = Rng::new(seed);
        for v in x.iter_mut() {
            *v += Complex32::new((sigma * g.gauss()) as f32, (sigma * g.gauss()) as f32);
        }
    }
}

#[cfg(test)]
mod tests;
