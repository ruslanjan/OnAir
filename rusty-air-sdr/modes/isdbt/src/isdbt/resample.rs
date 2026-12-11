// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The receiver's resampler (port of `TrackingResampler` in `core/include/dect2/isdbt/isdbt_resample.h`): a
//! Kaiser-windowed sinc bank of 2048 phases, any ratio up to 4, and a step that can be scaled while running (the
//! clock tracking follows the transmitter's sample clock through it).

use rusty_air_sdr_core::Complex32;

const PHASES: usize = 2048;

fn bessel_i0(x: f64) -> f64 {
    let mut sum = 1.0;
    let mut term = 1.0;
    let q = x * x / 4.0;
    for k in 1..60 {
        term *= q / (k as f64 * k as f64);
        sum += term;
        if term < 1e-15 * sum {
            break;
        }
    }
    sum
}

#[derive(Clone)]
pub struct TrackingResampler {
    step: f64,
    half: usize,
    taps: usize,
    bank: Vec<f32>,
    re: Vec<f32>,
    im: Vec<f32>,
    pos: f64,
    ok: bool,
    /// Equal rates and no correction yet: the samples go straight through (the last few are kept so that the
    /// filter can take over seamlessly at the first correction).
    pass: bool,
}

impl Default for TrackingResampler {
    fn default() -> Self {
        TrackingResampler {
            step: 1.0,
            half: 8,
            taps: 16,
            bank: Vec::new(),
            re: Vec::new(),
            im: Vec::new(),
            pos: 0.0,
            ok: false,
            pass: false,
        }
    }
}

impl TrackingResampler {
    /// False when the rates do not fit (output more than 4 times the input, or not positive).
    pub fn configure(&mut self, in_rate: f64, out_rate: f64) -> bool {
        self.ok = false;
        if !(in_rate > 0.0 && out_rate > 0.0 && out_rate <= 4.0 * in_rate) {
            return false;
        }
        let ratio = out_rate / in_rate;
        self.step = in_rate / out_rate;
        let down = ratio.min(1.0);
        let fc = 0.5 * down * 0.97;
        self.half = ((if down < 1.0 { 16.0 } else { 8.0 }) / down).ceil() as usize;
        self.taps = 2 * self.half;
        let beta = 8.0;
        let i0b = bessel_i0(beta);
        self.bank = vec![0f32; (PHASES + 1) * self.taps];
        let h = self.half as f64;
        for p in 0..=PHASES {
            let tau = p as f64 / PHASES as f64;
            let mut t = vec![0f64; self.taps];
            let mut sum = 0.0;
            for (k, v) in t.iter_mut().enumerate() {
                let x = (k as f64 - (h - 1.0)) - tau;
                let w = if x.abs() < h {
                    bessel_i0(beta * (1.0 - (x / h) * (x / h)).sqrt()) / i0b
                } else {
                    0.0
                };
                let a = 2.0 * std::f64::consts::PI * fc * x;
                let sc = if x == 0.0 { 1.0 } else { a.sin() / a };
                *v = 2.0 * fc * sc * w;
                sum += *v;
            }
            for k in 0..self.taps {
                self.bank[p * self.taps + k] = (t[k] / sum) as f32;
            }
        }
        self.ok = true;
        self.pass = (ratio - 1.0).abs() < 1e-12;
        self.reset();
        true
    }

    pub fn reset(&mut self) {
        self.re = vec![0.0; self.half + 2];
        self.im = vec![0.0; self.half + 2];
        self.pos = self.re.len() as f64;
    }

    /// Scales the step (input samples per output sample).
    pub fn scale_step(&mut self, f: f64) {
        if f.is_finite() && f > 0.5 && f < 2.0 && f != 1.0 {
            self.step *= f;
            if self.pass {
                // the history holds the last input samples: the next output falls on the next input sample
                self.pass = false;
                self.pos = self.re.len() as f64;
            }
        }
    }

    pub fn step(&self) -> f64 {
        self.step
    }

    /// Appends the resampled samples to `out`.
    pub fn process(&mut self, input: &[Complex32], out: &mut Vec<Complex32>) {
        if !self.ok || input.is_empty() {
            return;
        }
        if self.pass {
            out.extend_from_slice(input);
            let keep = self.half + 2;
            let tail = &input[input.len().saturating_sub(keep)..];
            let drop = (self.re.len() + tail.len()).saturating_sub(keep);
            self.re.drain(..drop);
            self.im.drain(..drop);
            for v in tail {
                self.re.push(v.re);
                self.im.push(v.im);
            }
            return;
        }
        for v in input {
            self.re.push(v.re);
            self.im.push(v.im);
        }
        let avail = self.re.len();
        let hm1 = self.half as f64 - 1.0;
        let taps = self.taps;
        loop {
            let fl = self.pos.floor();
            let base = fl - hm1;
            if base < 0.0 || base as usize + taps > avail {
                break;
            }
            let b = base as usize;
            let frac = self.pos - fl;
            let ph = ((frac * PHASES as f64).round() as usize).min(PHASES);
            let row = &self.bank[ph * taps..ph * taps + taps];
            let (mut sr, mut si) = (0f32, 0f32);
            for ((&w, &r), &i) in row
                .iter()
                .zip(self.re[b..b + taps].iter())
                .zip(self.im[b..b + taps].iter())
            {
                sr += w * r;
                si += w * i;
            }
            out.push(Complex32::new(sr, si));
            self.pos += self.step;
        }
        let keep_from = (self.pos.floor() - hm1).max(0.0) as usize;
        if keep_from > 4096 {
            self.re.drain(..keep_from);
            self.im.drain(..keep_from);
            self.pos -= keep_from as f64;
        }
    }
}
