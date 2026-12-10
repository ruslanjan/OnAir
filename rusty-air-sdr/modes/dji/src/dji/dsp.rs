// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DSP of the DJI mode (port of `core/include/dect2/dji/dji_dsp.h`): an FFT wrapper and a windowed-sinc polyphase resampler
//! (256 phases, linearly interpolated) that brings a burst from the radio's rate to 15.36 Msps and the test signal the other way.

use rusty_air_sdr_core::Complex32;
use rustfft::FftPlanner;
use std::f64::consts::PI;
use std::sync::Arc;

/// Complex FFT of one size; forward e^(-j...), inverse not normalised.
pub struct Fft {
    fwd: Arc<dyn rustfft::Fft<f32>>,
    inv: Arc<dyn rustfft::Fft<f32>>,
    scratch: Vec<Complex32>,
}

impl Fft {
    pub fn new(n: usize) -> Fft {
        let mut p = FftPlanner::new();
        let fwd = p.plan_fft_forward(n);
        let inv = p.plan_fft_inverse(n);
        let s = fwd
            .get_inplace_scratch_len()
            .max(inv.get_inplace_scratch_len());
        Fft {
            fwd,
            inv,
            scratch: vec![Complex32::default(); s],
        }
    }
    pub fn forward(&mut self, x: &mut [Complex32]) {
        self.fwd.process_with_scratch(x, &mut self.scratch);
    }
    pub fn inverse(&mut self, x: &mut [Complex32]) {
        self.inv.process_with_scratch(x, &mut self.scratch);
    }
}

const PHASES: usize = 256;

pub struct Resampler {
    in_rate: f64,
    out_rate: f64,
    hw: i64,
    taps: usize,
    table: Vec<f32>,
}

impl Resampler {
    /// `cut_hz`: the pass band edge (half the width of what is kept).
    pub fn new(in_rate: f64, out_rate: f64, cut_hz: f64) -> Resampler {
        let fc = cut_hz / in_rate;
        let hw = (6.0 / (2.0 * fc)).ceil().clamp(2.0, 4096.0) as i64;
        let taps = 2 * hw as usize;
        let mut table = vec![0f32; (PHASES + 1) * taps];
        for p in 0..=PHASES {
            let frac = p as f64 / PHASES as f64;
            for t in 0..taps {
                let d = (t as i64 - hw + 1) as f64 - frac;
                let a = 2.0 * fc * d;
                let sinc = if a.abs() < 1e-9 {
                    1.0
                } else {
                    (PI * a).sin() / (PI * a)
                };
                let hwf = hw as f64;
                let w = if d.abs() >= hwf {
                    0.0
                } else {
                    0.42 + 0.5 * (PI * d / hwf).cos() + 0.08 * (2.0 * PI * d / hwf).cos()
                };
                table[p * taps + t] = (2.0 * fc * sinc * w) as f32;
            }
        }
        Resampler {
            in_rate,
            out_rate,
            hw,
            taps,
            table,
        }
    }

    /// Output m is taken at input position start + m * in_rate / out_rate; positions outside the input read as zero.
    pub fn run(&self, input: &[Complex32], start: f64, n_out: usize) -> Vec<Complex32> {
        let step = self.in_rate / self.out_rate;
        let n_in = input.len() as i64;
        (0..n_out)
            .map(|m| {
                let pos = start + m as f64 * step;
                let fl = pos.floor();
                let j0 = fl as i64;
                let ph = (pos - fl) * PHASES as f64;
                let p0 = (ph as usize).min(PHASES - 1);
                let a = (ph - p0 as f64) as f32;
                let h0 = &self.table[p0 * self.taps..(p0 + 1) * self.taps];
                let h1 = &self.table[(p0 + 1) * self.taps..(p0 + 2) * self.taps];
                let first = j0 - self.hw + 1;
                let lo = (-first).clamp(0, self.taps as i64) as usize;
                let hi = (n_in - first).clamp(0, self.taps as i64) as usize;
                let mut acc = Complex32::default();
                for t in lo..hi {
                    let h = h0[t] + a * (h1[t] - h0[t]);
                    acc += input[(first + t as i64) as usize] * h;
                }
                acc
            })
            .collect()
    }
}

/// Multiplies by e^(j 2 pi f n / rate), n counted from `n0`.
pub fn mix_in_place(x: &mut [Complex32], f: f64, rate: f64, n0: f64) {
    let step = 2.0 * PI * f / rate;
    let ph = (step * n0) % (2.0 * PI);
    let mut p = Complex32::new(ph.cos() as f32, ph.sin() as f32);
    let inc = Complex32::new(step.cos() as f32, step.sin() as f32);
    for (i, v) in x.iter_mut().enumerate() {
        *v *= p;
        p *= inc;
        if i & 1023 == 1023 {
            p /= p.norm().max(1e-6);
        }
    }
}
