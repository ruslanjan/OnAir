// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Block DSP shared by the cell-search modes: a windowed-sinc resampler that reads a block at any start and step,
//! a mixer, a Welch spectrum and small FFT helpers.

use rusty_air_sdr_core::Complex32;
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::Arc;

const OVER: usize = 64;

/// Windowed-sinc (Blackman) interpolator: `run` reads a block at `start + o * step` (in input samples).
pub struct Resampler {
    h: usize,
    tab: Vec<f32>,
    bank: Vec<f32>,
}

impl Resampler {
    /// `cutoff`: in cycles per input sample (0.005 .. 0.5). `half_len` 0: chosen from the cutoff.
    pub fn new(cutoff: f64, half_len: usize) -> Resampler {
        let fc = if cutoff.is_finite() {
            cutoff.clamp(0.005, 0.5)
        } else {
            0.5
        };
        let h = if half_len > 0 {
            half_len
        } else {
            ((4.0 / fc).ceil() as usize).max(8)
        };
        let n = 2 * h * OVER + 1;
        let tab: Vec<f32> = (0..=n)
            .map(|i| {
                let t = (i as f64 - (h * OVER) as f64) / OVER as f64;
                let a = 2.0 * fc * t;
                let s = if a.abs() < 1e-9 {
                    1.0
                } else {
                    (PI * a).sin() / (PI * a)
                };
                let u = t / h as f64;
                let w = if u.abs() >= 1.0 {
                    0.0
                } else {
                    0.42 + 0.5 * (PI * u).cos() + 0.08 * (2.0 * PI * u).cos()
                };
                (2.0 * fc * s * w) as f32
            })
            .collect();
        let taps = 2 * h;
        let mut bank = vec![0f32; (OVER + 1) * taps];
        for q in 0..=OVER {
            for j in 0..taps {
                bank[q * taps + j] = tab[(taps - 1 - j) * OVER + q];
            }
        }
        Resampler { h, tab, bank }
    }

    pub fn half_len(&self) -> usize {
        self.h
    }

    pub fn run(&self, x: &[Complex32], start: f64, step: f64, out: &mut [Complex32]) {
        let n = x.len() as i64;
        let taps = 2 * self.h;
        let hh = self.h as i64;
        for (o, y) in out.iter_mut().enumerate() {
            let tau = start + o as f64 * step;
            if !tau.is_finite() {
                *y = Complex32::new(0.0, 0.0);
                continue;
            }
            let c = tau.floor() as i64;
            let fr = tau - c as f64;
            let (i0, i1) = (c - hh + 1, c + hh);
            if i1 < 0 || i0 >= n {
                *y = Complex32::new(0.0, 0.0);
                continue;
            }
            if i0 >= 0 && i1 < n {
                let qf = fr * OVER as f64;
                let q = (qf as usize).min(OVER - 1);
                let f = (qf - q as f64) as f32;
                let b0 = &self.bank[q * taps..q * taps + taps];
                let b1 = &self.bank[(q + 1) * taps..(q + 1) * taps + taps];
                let xs = &x[i0 as usize..i0 as usize + taps];
                let (mut r0, mut r1) = (Complex32::new(0.0, 0.0), Complex32::new(0.0, 0.0));
                for j in 0..taps {
                    r0 += xs[j] * b0[j];
                    r1 += xs[j] * b1[j];
                }
                *y = r0 + (r1 - r0) * f;
                continue;
            }
            let (i0, i1) = (i0.max(0), i1.min(n - 1));
            let mut acc = Complex32::new(0.0, 0.0);
            let mut pos = (tau - i0 as f64 + self.h as f64) * OVER as f64;
            for i in i0..=i1 {
                let p = pos as i64;
                if p >= 0 && (p as usize) < self.tab.len() - 1 {
                    let p = p as usize;
                    let f = (pos - p as f64) as f32;
                    let hv = self.tab[p] + f * (self.tab[p + 1] - self.tab[p]);
                    acc += x[i as usize] * hv;
                }
                pos -= OVER as f64;
            }
            *y = acc;
        }
    }
}

/// Multiplies by e^{-j 2 pi hz n / rate}, n counted from `n0`. The oscillator is re-anchored every 1024 samples.
pub fn mix_down(x: &mut [Complex32], hz: f64, rate: f64, n0: f64) {
    if hz == 0.0 || !hz.is_finite() || rate <= 0.0 {
        return;
    }
    let w = -2.0 * PI * hz / rate;
    for (k, chunk) in x.chunks_mut(1024).enumerate() {
        let ph = (w * (n0 + (k * 1024) as f64)) % (2.0 * PI);
        let mut o = (ph.cos(), ph.sin());
        let st = (w.cos(), w.sin());
        for v in chunk.iter_mut() {
            *v *= Complex32::new(o.0 as f32, o.1 as f32);
            o = (o.0 * st.0 - o.1 * st.1, o.0 * st.1 + o.1 * st.0);
        }
    }
}

/// Resamples part of a block: `n_out` samples at `fs_out` starting at input sample `start`, after mixing `shift_hz`
/// down, with a low-pass of `bw_hz`. `clock_scale` stretches the input clock (1 = exact).
pub fn resample_block(
    x: &[Complex32],
    fs_in: f64,
    fs_out: f64,
    shift_hz: f64,
    bw_hz: f64,
    start: f64,
    n_out: usize,
    clock_scale: f64,
) -> Vec<Complex32> {
    let step = fs_in / fs_out * clock_scale;
    let a = ((start.floor() as i64) - 200).max(0) as usize;
    let b = ((start + step * n_out as f64).ceil() as i64 + 200).clamp(0, x.len() as i64) as usize;
    let mut out = vec![Complex32::new(0.0, 0.0); n_out];
    if b <= a {
        return out;
    }
    let mut m = x[a..b].to_vec();
    mix_down(&mut m, shift_hz, fs_in, a as f64);
    let rs = Resampler::new((0.5 * bw_hz / fs_in).min(0.5), 0);
    rs.run(&m, start - a as f64, step, &mut out);
    out
}

pub fn fft_plan(n: usize, inverse: bool) -> Arc<dyn Fft<f32>> {
    let mut p = FftPlanner::new();
    if inverse {
        p.plan_fft_inverse(n)
    } else {
        p.plan_fft_forward(n)
    }
}

/// Averaged Hann-window power spectrum, centred (bin nfft/2 = 0 Hz), normalised by the window count and nfft.
pub fn welch(x: &[Complex32], nfft: usize, max_avg: usize) -> Vec<f32> {
    let mut p = vec![0f32; nfft];
    let segs = x.len() / nfft.max(1);
    if nfft < 2 || segs == 0 {
        return p;
    }
    let w: Vec<f32> = (0..nfft)
        .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / nfft as f64).cos()) as f32)
        .collect();
    let f = fft_plan(nfft, false);
    let stride = (segs / max_avg.max(1)).max(1);
    let mut b = vec![Complex32::new(0.0, 0.0); nfft];
    let mut cnt = 0;
    let mut s = 0;
    while s < segs {
        for i in 0..nfft {
            b[i] = x[s * nfft + i] * w[i];
        }
        f.process(&mut b);
        for i in 0..nfft {
            p[(i + nfft / 2) % nfft] += b[i].norm_sqr();
        }
        cnt += 1;
        s += stride;
    }
    let d = cnt.max(1) as f32 * nfft as f32;
    p.iter_mut().for_each(|v| *v /= d);
    p
}

pub fn pow2_at(n: usize) -> usize {
    n.max(1).next_power_of_two()
}
