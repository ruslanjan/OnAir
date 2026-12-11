// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Parallel code-phase acquisition of GPS L1 C/A with the FFT.
//!
//! The input is 2.048 MS/s, so one code period is 2048 samples and one FFT bin
//! is 1 kHz: a Doppler of k kHz is a shift of the input spectrum by k bins. A
//! second spectrum of the input mixed down by 500 Hz gives the half-kHz bins.
//! So each millisecond costs two forward FFTs for all satellites, and each
//! Doppler bin of each satellite one product and one inverse FFT. Four
//! milliseconds are summed without phase (data bits may change in between).

use crate::codes::{CA_LEN, ca_code_f32};
use crate::nav::CHIP_RATE;
use rusty_air_sdr_core::Complex32;
use rustfft::{Fft, FftPlanner};
use std::sync::Arc;

/// The receiver's sample rate, samples/s.
pub const FS: f64 = 2.048e6;
/// Samples per millisecond (one code period).
pub const N: usize = 2048;
/// Milliseconds summed without phase per search.
pub const ACQ_MS: usize = 4;
/// Doppler step, Hz.
const STEP_HZ: f64 = 500.0;

/// One satellite found.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AcqHit {
    pub prn: u8,
    /// Carrier offset from the tuned frequency, Hz (interpolated between bins).
    pub doppler_hz: f64,
    /// Where a code period starts, in samples after the start of the block (0..2048, fractional).
    pub code_start: f64,
    /// Peak over the mean of the search grid.
    pub ratio: f32,
}

pub struct Acquirer {
    fft: Arc<dyn Fft<f32>>,
    ifft: Arc<dyn Fft<f32>>,
    /// conj(FFT(code sampled at FS)) per PRN 1..=32.
    codes: Vec<Vec<Complex32>>,
    /// Input spectra: [half shift 0 / 1][ms] of N bins.
    spectra: Vec<Vec<Complex32>>,
    half_turn: Vec<Complex32>,
    work: Vec<Complex32>,
    scratch: Vec<Complex32>,
    power: Vec<f32>,
    /// Half-width of the Doppler search, Hz.
    pub range_hz: f64,
    /// Detection threshold: peak over grid mean.
    pub threshold: f32,
}

impl Default for Acquirer {
    fn default() -> Self {
        Self::new()
    }
}

impl Acquirer {
    pub fn new() -> Self {
        let mut planner = FftPlanner::<f32>::new();
        let fft = planner.plan_fft_forward(N);
        let ifft = planner.plan_fft_inverse(N);
        let mut scratch = vec![
            Complex32::new(0.0, 0.0);
            fft.get_inplace_scratch_len()
                .max(ifft.get_inplace_scratch_len())
        ];
        let codes = (1..=32u8)
            .map(|prn| {
                let c = ca_code_f32(prn).unwrap_or([1.0; CA_LEN]);
                let mut v: Vec<Complex32> = (0..N)
                    .map(|n| {
                        let chip = ((n as f64 * CHIP_RATE / FS) as usize) % CA_LEN;
                        Complex32::new(c[chip], 0.0)
                    })
                    .collect();
                fft.process_with_scratch(&mut v, &mut scratch);
                v.iter().map(|z| z.conj()).collect()
            })
            .collect();
        let half_turn = (0..N)
            .map(|n| {
                let a = -2.0 * std::f64::consts::PI * STEP_HZ * n as f64 / FS;
                Complex32::new(a.cos() as f32, a.sin() as f32)
            })
            .collect();
        Acquirer {
            fft,
            ifft,
            codes,
            spectra: vec![vec![Complex32::new(0.0, 0.0); N]; 2 * ACQ_MS],
            half_turn,
            work: vec![Complex32::new(0.0, 0.0); N],
            scratch,
            power: vec![0.0; N],
            range_hz: 10_000.0,
            threshold: 7.5,
        }
    }

    /// Take a block of `ACQ_MS * N` samples (shorter blocks are padded with zeros).
    pub fn prepare(&mut self, block: &[Complex32]) {
        for ms in 0..ACQ_MS {
            for h in 0..2 {
                let s = &mut self.spectra[h * ACQ_MS + ms];
                for (n, o) in s.iter_mut().enumerate() {
                    let mut x = block.get(ms * N + n).copied().unwrap_or_default();
                    if !(x.re.is_finite() && x.im.is_finite()) {
                        x = Complex32::new(0.0, 0.0);
                    }
                    *o = if h == 1 { x * self.half_turn[n] } else { x };
                }
                self.fft.process_with_scratch(s, &mut self.scratch);
            }
        }
    }

    /// Search one PRN (1..=32) in the prepared block.
    pub fn search(&mut self, prn: u8) -> Option<AcqHit> {
        let code = self.codes.get(usize::from(prn).checked_sub(1)?)?;
        let jmax = (self.range_hz / STEP_HZ).round().clamp(0.0, 40.0) as i32;
        let nb = (2 * jmax + 1) as usize;
        // per Doppler bin: the best lag and its power, and the grid total
        let mut best = (0f32, 0usize, 0usize);
        let mut total = 0f64;
        let mut grid: Vec<Vec<f32>> = Vec::with_capacity(nb);
        for (bi, j) in (-jmax..=jmax).enumerate() {
            let k = j.div_euclid(2);
            let h = j.rem_euclid(2) as usize;
            self.power.iter_mut().for_each(|p| *p = 0.0);
            for ms in 0..ACQ_MS {
                let s = &self.spectra[h * ACQ_MS + ms];
                let k = (i64::from(k)).rem_euclid(N as i64) as usize;
                let (head, tail) = self.work.split_at_mut(N - k);
                for ((w, &x), &c) in head.iter_mut().zip(&s[k..]).zip(&code[..N - k]) {
                    *w = x * c;
                }
                for ((w, &x), &c) in tail.iter_mut().zip(&s[..k]).zip(&code[N - k..]) {
                    *w = x * c;
                }
                self.ifft
                    .process_with_scratch(&mut self.work, &mut self.scratch);
                for (p, w) in self.power.iter_mut().zip(self.work.iter()) {
                    *p += w.norm_sqr();
                }
            }
            let mut sum = 0f64;
            for (lag, &p) in self.power.iter().enumerate() {
                sum += f64::from(p);
                if p > best.0 {
                    best = (p, bi, lag);
                }
            }
            total += sum;
            grid.push(self.power.clone());
        }
        let mean = (total / (nb * N) as f64) as f32;
        if mean.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) || !best.0.is_finite() {
            return None;
        }
        let ratio = best.0 / mean;
        if ratio < self.threshold {
            return None;
        }
        let (_, bi, lag) = best;
        // parabolic interpolation in Doppler and in lag (on amplitudes)
        let amp = |b: usize, l: usize| grid[b][l % N].sqrt();
        let parab = |a: f32, b: f32, c: f32| {
            let d = a - 2.0 * b + c;
            if d.abs() > 1e-20 {
                (0.5 * (a - c) / d).clamp(-0.5, 0.5)
            } else {
                0.0
            }
        };
        let mut df = 0.0;
        if bi > 0 && bi + 1 < nb {
            df = parab(amp(bi - 1, lag), amp(bi, lag), amp(bi + 1, lag));
        }
        let dl = parab(amp(bi, lag + N - 1), amp(bi, lag), amp(bi, lag + 1));
        let j = bi as f64 - f64::from(jmax) + f64::from(df);
        Some(AcqHit {
            prn,
            doppler_hz: j * STEP_HZ,
            code_start: (lag as f64 + f64::from(dl)).rem_euclid(N as f64),
            ratio,
        })
    }
}
