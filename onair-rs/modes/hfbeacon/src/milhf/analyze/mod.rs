// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Military / government HF waveform identifier: measures the physical layer of an audio-rate signal (occupied band,
//! baud rate, tone comb, constellation order, frame periodicity, pilots, bursts) and ranks candidate waveforms.
//! IDENTIFICATION ONLY: nothing is decoded, no message content is read and no encryption is touched. The candidates are
//! estimates from measured features, not decoder results. Clean-room in the C++ (written from the published
//! physical-layer parameters only); port of core/src/milhf/milhf_rx.cpp.

use crate::common::{Cd, FftD};
use std::f64::consts::PI;

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Features {
    /// Something above the noise floor.
    pub signal: bool,
    pub snr_db: f64,
    pub lo_hz: f64,
    pub hi_hz: f64,
    pub bw_hz: f64,
    pub centre_hz: f64,
    /// Envelope clock line (0: none) and its height over its surroundings.
    pub baud_hz: f64,
    pub baud_db: f64,
    /// Constellation guess at the baud: 2, 4, 8, 99 (higher or unclear), 0 (not tried).
    pub order: i32,
    pub order_score: f64,
    /// Repetition period of the symbol stream, symbols; 0 none.
    pub frame_lag_sym: i32,
    pub frame_lag_ms: f64,
    pub frame_corr: f64,
    pub n_tones: i32,
    pub tone_spacing_hz: f64,
    pub comb_score: f64,
    /// Two-peak signals: the distance of the peaks.
    pub shift_hz: f64,
    pub pilot605: bool,
    pub pilot605_db: f64,
    pub sync2915: bool,
    pub carrier_hz: f64,
    pub carrier_db: f64,
    pub env_mod_hz: f64,
    pub env_mod_db: f64,
    /// Fraction of time on and number of bursts (0 bursts: continuous).
    pub duty: f64,
    pub bursts: i32,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Candidate {
    pub name: String,
    /// 0..1, an estimate.
    pub conf: f32,
    pub basis: String,
    pub note: String,
    pub url: String,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct AnalysisResult {
    pub f: Features,
    /// Best first; empty when no signal.
    pub cands: Vec<Candidate>,
}

/// Welch power spectrum, Hann window, 50 % overlap (nfft/2+1 bins, linear power).
fn welch(x: &[f32], nfft: usize) -> Vec<f64> {
    let mut p = vec![0.0; nfft / 2 + 1];
    if nfft < 2 || x.len() < nfft {
        return p;
    }
    let w: Vec<f64> = (0..nfft)
        .map(|i| 0.5 - 0.5 * (2.0 * PI * i as f64 / nfft as f64).cos())
        .collect();
    let fft = FftD::new(nfft);
    let mut b = vec![Cd::default(); nfft];
    let mut cnt = 0;
    let mut s = 0;
    while s + nfft <= x.len() {
        for i in 0..nfft {
            b[i] = Cd::new(x[s + i] as f64 * w[i], 0.0);
        }
        fft.forward(&mut b);
        for k in 0..=nfft / 2 {
            p[k] += b[k].norm_sqr();
        }
        cnt += 1;
        s += nfft / 2;
    }
    if cnt > 0 {
        for v in &mut p {
            *v /= cnt as f64;
        }
    }
    p
}

fn box_smooth(v: &[f64], half: usize) -> Vec<f64> {
    (0..v.len())
        .map(|i| {
            let a = i.saturating_sub(half);
            let b = (v.len() - 1).min(i + half);
            v[a..=b].iter().sum::<f64>() / (b - a + 1) as f64
        })
        .collect()
}

fn median_of(v: &[f64]) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    let mut t = v.to_vec();
    let m = t.len() / 2;
    t.select_nth_unstable_by(m, f64::total_cmp);
    t[m]
}

fn close_to(x: f64, target: f64, tol: f64) -> f64 {
    (1.0 - (x - target).abs() / tol).max(0.0)
}

fn pow2_floor(n: usize) -> usize {
    let mut p = 1;
    while p * 2 <= n {
        p *= 2;
    }
    p
}
fn pow2_ceil(n: usize) -> usize {
    n.max(1).next_power_of_two()
}

/// Largest |P|^2 over its mean for the M-th power of the symbols (a line means the points sit on M phases).
fn power_line(s: &[Cd], m: i32) -> f64 {
    let kp = pow2_ceil(s.len());
    let mut p = vec![Cd::default(); kp];
    for (o, v) in p.iter_mut().zip(s) {
        *o = v.powi(m);
    }
    FftD::new(kp).forward(&mut p);
    let mut mx = 0f64;
    let mut sum = 0.0;
    for v in &p {
        let e = v.norm_sqr();
        mx = mx.max(e);
        sum += e;
    }
    if sum > 0.0 {
        mx / (sum / kp as f64)
    } else {
        0.0
    }
}

/// Averaged power spectrum in dB (nfft/2+1 bins), for the spectrogram.
pub fn psd_db(x: &[f32], nfft: usize) -> Vec<f32> {
    if x.len() < nfft || nfft < 16 {
        return Vec::new();
    }
    welch(x, nfft)
        .iter()
        .map(|p| (10.0 * (p + 1e-20).log10()) as f32)
        .collect()
}

mod candidates;
mod measure;

use candidates::*;
pub use measure::*;
