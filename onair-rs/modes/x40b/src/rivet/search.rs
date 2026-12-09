// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The protocol tables and message logic of the HF modes are ported from Rivet (Java):
//   Rivet Copyright (C) 2011 Ian Wraith, GNU General Public License v3 or later, <https://github.com/priyom/Rivet>
//   This program comes with ABSOLUTELY NO WARRANTY.

//! The channel front end, the averaged spectrum and the tone-comb fit.

use super::*;

/// The channel brought down to about 8 ksps (±3.4 kHz).
pub fn front(dec: &mut Decimator, fs: f64) -> Option<f64> {
    let d = ((fs / WORK).floor() as usize).max(1);
    if !dec.configure(fs, d, CUT.min(0.45 * fs / d as f64)) {
        return None;
    }
    Some(dec.out_rate())
}

/// Averaged power spectrum of about 1 Hz resolution (Hann, half overlap, exponential forgetting).
#[derive(Clone, Default)]
pub struct Psd {
    pub(super) rate: f64,
    pub(super) a: f64,
    pub(super) norm: f64,
    pub(super) n: usize,
    pub(super) segs: u64,
    pub(super) w: Vec<f32>,
    pub(super) p: Vec<f64>,
    pub(super) cum: Vec<f64>,
    pub(super) buf: Vec<C32>,
}

impl Psd {
    pub fn configure(&mut self, rate: f64, alpha: f64, seconds: f64) {
        self.rate = rate;
        self.a = alpha;
        self.n = 256;
        while (self.n as f64) < rate * seconds && self.n < 65536 {
            self.n *= 2;
        }
        let n = self.n;
        self.w = (0..n)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / n as f64).cos()) as f32)
            .collect();
        let s2: f64 = self.w.iter().map(|v| (*v as f64).powi(2)).sum();
        self.norm = 1.0 / (n as f64 * s2);
        self.reset();
    }
    pub fn reset(&mut self) {
        self.p = vec![0.0; self.n];
        self.cum = vec![0.0; self.n + 1];
        self.buf.clear();
        self.segs = 0;
    }
    /// True when a segment was added.
    pub fn push(&mut self, x: C32) -> bool {
        if self.n == 0 {
            return false;
        }
        self.buf.push(x);
        if self.buf.len() < self.n {
            return false;
        }
        self.segment();
        self.buf.drain(..self.n / 2);
        true
    }
    pub fn segments(&self) -> u64 {
        self.segs
    }
    pub fn bin_hz(&self) -> f64 {
        self.rate / self.n as f64
    }
    pub fn rate(&self) -> f64 {
        self.rate
    }
    pub fn eff_averages(&self) -> f64 {
        0.7 * (self.segs as f64).min((2.0 - self.a) / self.a)
    }
    /// Power between f0 and f1 Hz (bins whose centre lies inside) and the number of bins.
    pub fn band(&self, f0: f64, f1: f64) -> (f64, usize) {
        let bh = self.bin_hz();
        let h = (self.n / 2) as i64;
        let i0 = ((f0 / bh).ceil() as i64 + h).max(0);
        let i1 = ((f1 / bh).floor() as i64 + h).min(self.n as i64 - 1);
        if i1 < i0 {
            return (0.0, 0);
        }
        (
            self.cum[i1 as usize + 1] - self.cum[i0 as usize],
            (i1 - i0 + 1) as usize,
        )
    }
    /// The mean noise power of one bin: the median of the bins inside ±edge Hz, corrected for the skew of a few averages.
    pub fn noise_bin(&self, edge: f64) -> f64 {
        let bh = self.bin_hz();
        let mut v: Vec<f64> = (0..self.n)
            .filter(|&i| ((i as f64 - (self.n / 2) as f64) * bh).abs() <= edge)
            .map(|i| self.cum[i + 1] - self.cum[i])
            .collect();
        if v.is_empty() {
            return 1e-30;
        }
        let m = v.len() / 2;
        v.select_nth_unstable_by(m, |a, b| a.total_cmp(b));
        let k = (self.eff_averages() / 0.7).max(1.0);
        let c = (1.0 - 1.0 / (9.0 * k)).powi(3);
        (v[m] / c.max(0.5)).max(1e-30)
    }
    pub(super) fn segment(&mut self) {
        let n = self.n;
        let mut a: Vec<C32> = self.buf[..n]
            .iter()
            .zip(&self.w)
            .map(|(v, w)| v * w)
            .collect();
        fftx(&mut a);
        self.segs += 1;
        let al = self.a.max(1.0 / self.segs as f64);
        for k in 0..n {
            let q = a[k].norm_sqr() as f64 * self.norm;
            self.p[k] = (1.0 - al) * self.p[k] + al * q;
        }
        self.cum[0] = 0.0;
        for i in 0..n {
            let k = (i + n - n / 2) % n;
            self.cum[i + 1] = self.cum[i] + self.p[k];
        }
    }
}

/// Where the tone set is: offset, power ratio over the expected noise, its z score and the SNR in 3 kHz.
#[derive(Clone, Copy, Default, Debug)]
pub struct Fit {
    pub found: bool,
    pub df: f64,
    pub ratio: f64,
    pub z: f64,
    pub snr3k: f64,
}

/// Every offset between lo and hi (one bin steps) is tried: the score is the power around the tones minus the power
/// around the guard tones (the comb continued by `guard_step` beyond both ends).
pub fn fit_comb(
    p: &Psd,
    tones: &[f64],
    half_w: f64,
    guard_step: f64,
    guards: usize,
    min_z: f64,
    lo: f64,
    hi: f64,
    min_segs: u64,
) -> Fit {
    let mut best = Fit::default();
    if p.segments() < min_segs || tones.is_empty() {
        return best;
    }
    let bh = p.bin_hz();
    let edge = 0.44 * p.rate();
    let nb = p.noise_bin(0.40 * p.rate());
    let fmin = tones.iter().copied().fold(f64::MAX, f64::min);
    let fmax = tones.iter().copied().fold(f64::MIN, f64::max);
    let (mut best_score, mut best_in, mut bins_in) = (f64::MIN, 0.0, 0usize);
    let mut df = lo;
    while df <= hi {
        if !(fmin + df - half_w < -edge || fmax + df + half_w > edge) {
            let (mut inp, mut n_in) = (0.0, 0);
            for f in tones {
                let (v, c) = p.band(f + df - half_w, f + df + half_w);
                inp += v;
                n_in += c;
            }
            let mut gout = 0.0;
            for g in 1..=guards {
                let a = fmin + df - g as f64 * guard_step;
                let b = fmax + df + g as f64 * guard_step;
                if a - half_w >= -edge {
                    gout += p.band(a - half_w, a + half_w).0;
                }
                if b + half_w <= edge {
                    gout += p.band(b - half_w, b + half_w).0;
                }
            }
            let score = inp - gout;
            if score > best_score {
                best_score = score;
                best.df = df;
                best_in = inp;
                bins_in = n_in;
            }
        }
        df += bh;
    }
    if bins_in == 0 {
        return best;
    }
    let expected = nb * bins_in as f64;
    best.ratio = best_in / expected;
    let sigma = 1.0 / (p.eff_averages() * bins_in as f64 / 1.5).max(1.0).sqrt();
    best.z = (best.ratio - 1.0) / sigma;
    best.snr3k = ((best_in - expected) / (nb * 3000.0 / bh)).max(1e-6);
    best.found = best.z >= min_z;
    best
}
