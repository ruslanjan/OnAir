// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The power spectrum of the input and what it says about the carriers (centre, symbol rate, roll-off), and the
//! symbol rate from the cyclic line of the squared envelope. Port of `core/src/dvbs/dvbs_spec.cpp` and `cyclicRate`
//! of `dvbs_rx.cpp`.

use rusty_air_sdr_core::Complex32;
use rustfft::{Fft, FftPlanner, num_complex::Complex};
use std::sync::Arc;

/// A carrier found in the spectrum.
#[derive(Clone, Copy, Debug, Default)]
pub struct SpectrumResult {
    pub valid: bool,
    /// Centre relative to the centre of the input, Hz.
    pub center_hz: f64,
    /// Symbol rate: the -3 dB width of a root raised cosine pair.
    pub rate_hz: f64,
    pub roll_off: f64,
    pub plateau_db: f32,
    pub floor_db: f32,
    pub snr_db: f32,
    /// How far the carrier stands out of the noise (standard deviations of the averaged spectrum).
    pub zscore: f32,
    /// Misfit of the raised cosine model (about 0.1 for a good average).
    pub fit_rms: f32,
}

/// Averaged power spectrum of the input.
pub struct SpectrumEstimator {
    fs: f64,
    n: usize,
    acc: Vec<f64>,
    win: Vec<f32>,
    part: Vec<Complex<f32>>,
    segs: usize,
    fft: Arc<dyn Fft<f32>>,
}

impl SpectrumEstimator {
    pub fn new(fs: f64, n: usize) -> Self {
        let n = n.next_power_of_two().clamp(256, 1 << 16);
        let win: Vec<f32> = (0..n)
            .map(|i| (0.5 - 0.5 * (2.0 * std::f64::consts::PI * i as f64 / n as f64).cos()) as f32)
            .collect();
        let e: f32 = win.iter().map(|w| w * w).sum::<f32>() / n as f32;
        let win = win.iter().map(|w| w / e.sqrt()).collect();
        SpectrumEstimator {
            fs,
            n,
            acc: vec![0.0; n],
            win,
            part: Vec::with_capacity(n),
            segs: 0,
            fft: FftPlanner::new().plan_fft_forward(n),
        }
    }

    pub fn reset(&mut self) {
        self.acc.fill(0.0);
        self.part.clear();
        self.segs = 0;
    }

    pub fn segments(&self) -> usize {
        self.segs
    }

    pub fn fs(&self) -> f64 {
        self.fs
    }

    pub fn push(&mut self, x: &[Complex32]) {
        for &v in x {
            let v = if v.re.is_finite() && v.im.is_finite() {
                v
            } else {
                Complex32::new(0.0, 0.0)
            };
            let w = self.win[self.part.len()];
            self.part.push(Complex::new(v.re * w, v.im * w));
            if self.part.len() == self.n {
                self.fft.process(&mut self.part);
                let n = self.n;
                for j in 0..n {
                    let sh = (j + n / 2) % n;
                    self.acc[sh] += self.part[j].norm_sqr() as f64 / n as f64;
                }
                self.segs += 1;
                self.part.clear();
            }
        }
    }

    /// Linear power per bin, fft shifted (index n/2 = 0 Hz).
    pub fn averaged(&self) -> Vec<f64> {
        let s = self.segs.max(1) as f64;
        self.acc.iter().map(|v| v / s).collect()
    }

    /// The carrier nearest the centre among the strong ones (or nearest `pick` Hz).
    pub fn analyse(&self, pick: Option<f64>) -> SpectrumResult {
        analyse_psd(&self.averaged(), self.fs, self.segs.max(1), pick)
    }

    /// Every carrier found, by frequency.
    pub fn analyse_all(&self, max: usize) -> Vec<SpectrumResult> {
        let mut v = collect(
            &self.averaged(),
            self.fs,
            self.segs.max(1),
            max.clamp(1, 32),
        );
        v.sort_by(|a, b| a.center_hz.total_cmp(&b.center_hz));
        v
    }
}

fn boxcar(x: &[f64], w: usize) -> Vec<f64> {
    let n = x.len();
    let mut cs = vec![0f64; n + 1];
    for i in 0..n {
        cs[i + 1] = cs[i] + x[i];
    }
    (0..n)
        .map(|i| {
            let a = i.saturating_sub(w);
            let b = (i + w).min(n - 1);
            (cs[b + 1] - cs[a]) / (b - a + 1) as f64
        })
        .collect()
}

fn median5(x: &[f64]) -> Vec<f64> {
    let n = x.len();
    let mut y = x.to_vec();
    for i in 2..n.saturating_sub(2) {
        let mut v = [x[i - 2], x[i - 1], x[i], x[i + 1], x[i + 2]];
        v.sort_by(|a, b| a.total_cmp(b));
        y[i] = v[2];
    }
    y
}

fn collect(psd: &[f64], fs: f64, segments: usize, max: usize) -> Vec<SpectrumResult> {
    let mut p = psd.to_vec();
    let n = p.len();
    let mut found = Vec::new();
    for it in 0..max {
        let mut reg = (0usize, 0usize);
        let r = analyse_one(&p, fs, segments, &mut reg);
        if !r.valid {
            if reg.1 < reg.0 || r.zscore < 8.0 || it == max - 1 {
                break;
            }
            let mut s = p.clone();
            s.sort_by(|a, b| a.total_cmp(b));
            let fl = s[(n as f64 * 0.15) as usize];
            let m = ((reg.1 - reg.0) / 3).max(8);
            for k in reg.0.saturating_sub(m)..=(reg.1 + m).min(n - 1) {
                p[k] = fl;
            }
            continue;
        }
        if r.zscore < 8.0 {
            break;
        }
        found.push(r);
        let bin = fs / n as f64;
        let w = r.rate_hz;
        let lo = r.center_hz - 0.5 * w;
        let hi = r.center_hz + 0.5 * w;
        let a = (((lo - 0.35 * w) / bin + n as f64 / 2.0).floor().max(0.0)) as usize;
        let b = (((hi + 0.35 * w) / bin + n as f64 / 2.0)
            .ceil()
            .min(n as f64 - 1.0))
        .max(0.0) as usize;
        let fl = 10f64.powf(r.floor_db as f64 / 10.0);
        for k in a..=b.max(a) {
            if k < n {
                p[k] = fl;
            }
        }
    }
    found
}

/// The carrier of an averaged spectrum (shifted, linear): the one nearest the centre among those within 12 dB of the
/// strongest, or the one nearest `pick` Hz.
pub fn analyse_psd(psd: &[f64], fs: f64, segments: usize, pick: Option<f64>) -> SpectrumResult {
    let found = collect(psd, fs, segments, if pick.is_some() { 16 } else { 4 });
    if let Some(ph) = pick
        && let Some(b) = found.iter().min_by(|a, b| {
            (a.center_hz - ph)
                .abs()
                .total_cmp(&(b.center_hz - ph).abs())
        })
    {
        return *b;
    }
    if found.is_empty() {
        let mut reg = (0, 0);
        return analyse_one(psd, fs, segments, &mut reg);
    }
    let top = found.iter().map(|r| r.plateau_db).fold(f32::MIN, f32::max);
    *found
        .iter()
        .filter(|r| r.plateau_db >= top - 12.0)
        .min_by(|a, b| a.center_hz.abs().total_cmp(&b.center_hz.abs()))
        .unwrap_or(&found[0])
}

/// The symbol rate from the spectral line that the squared envelope of a linearly modulated carrier has at the
/// symbol rate. `x`: at least `nfft` samples at `fs`; `centre`: the carrier; looks between `lo_f` and 1.25 times
/// `rs0`. 0 when no clear line stands out.
pub fn cyclic_rate(
    x: &[Complex32],
    fs: f64,
    centre: f64,
    rs0: f64,
    nfft: usize,
    min_ratio: f32,
    lo_f: f64,
) -> f64 {
    if x.len() < nfft || nfft < 1024 || !(rs0 > 0.0) {
        return 0.0;
    }
    let mut planner = FftPlanner::<f32>::new();
    let fwd = planner.plan_fft_forward(nfft);
    let inv = planner.plan_fft_inverse(nfft);
    let mut v: Vec<Complex<f32>> = x[x.len() - nfft..]
        .iter()
        .map(|c| {
            if c.re.is_finite() && c.im.is_finite() {
                Complex::new(c.re, c.im)
            } else {
                Complex::new(0.0, 0.0)
            }
        })
        .collect();
    fwd.process(&mut v);
    let half = 0.5 * 1.25 * rs0 * 1.35;
    for (k, c) in v.iter_mut().enumerate() {
        let mut df = ((k as f64 * fs / nfft as f64) - centre).abs() % fs;
        df = df.min(fs - df);
        if df > half {
            *c = Complex::new(0.0, 0.0);
        }
    }
    inv.process(&mut v);
    let mean = v.iter().map(|z| z.norm_sqr() as f64).sum::<f64>() / nfft as f64;
    for z in v.iter_mut() {
        *z = Complex::new((z.norm_sqr() as f64 - mean) as f32, 0.0);
    }
    fwd.process(&mut v);
    let k0 = ((lo_f * rs0 * nfft as f64 / fs).floor() as usize).max(2);
    let k1 = ((1.25 * rs0 * nfft as f64 / fs).ceil() as usize).min(nfft - 2);
    if k1 <= k0 + 8 {
        return 0.0;
    }
    let kr = rs0 * nfft as f64 / fs;
    let mag: Vec<f32> = (k0..=k1).map(|k| v[k].norm()).collect();
    let mut best = k0;
    for k in k0..=k1 {
        let m = mag[k - k0];
        let mb = mag[best - k0];
        if m > mb * 1.0001 || (m >= mb * 0.9999 && (k as f64 - kr).abs() < (best as f64 - kr).abs())
        {
            best = k;
        }
    }
    let mut sorted = mag.clone();
    sorted.sort_by(|a, b| a.total_cmp(b));
    let median = sorted[sorted.len() / 2];
    if !(mag[best - k0] > min_ratio * median) || best <= k0 || best >= k1 {
        return 0.0;
    }
    let (a, b, c) = (
        mag[best - k0 - 1] as f64,
        mag[best - k0] as f64,
        mag[best - k0 + 1] as f64,
    );
    let d = 0.5 * (a - c) / (a - 2.0 * b + c).min(-1e-30);
    (best as f64 + d.clamp(-0.5, 0.5)) * fs / nfft as f64
}

mod analyse_one;
use analyse_one::*;

#[cfg(test)]
mod tests;
