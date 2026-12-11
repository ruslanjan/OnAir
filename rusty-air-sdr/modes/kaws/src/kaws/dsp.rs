// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The conversion between the mode's 12 kHz complex input (dial frequency at 0 Hz, upper sideband) and the KAWS baseband (2400 samples/s, one per
//! chip, centred on 1500 Hz audio). The filter is the 127-tap Blackman windowed sinc of `rust/rusty_air_sdr_kaws/src/audio.rs` (cut-off 1250 Hz).

use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_dsp::{FirDecimator, Mixer};
use rusty_air_sdr_kaws::cplx::C;

pub const RATE: f64 = 12_000.0;
pub const BASE_RATE: f64 = 2400.0;
pub const CENTRE_HZ: f64 = 1500.0;
pub const FACTOR: usize = 5;

pub fn taps() -> Vec<f32> {
    const NT: usize = 127;
    let fc = 1250.0 / RATE;
    let mid = (NT / 2) as f64;
    let pi = std::f64::consts::PI;
    (0..NT)
        .map(|i| {
            let x = i as f64 - mid;
            let s = if x == 0.0 {
                2.0 * fc
            } else {
                (2.0 * pi * fc * x).sin() / (pi * x)
            };
            let w = 0.42 - 0.5 * (2.0 * pi * i as f64 / (NT - 1) as f64).cos()
                + 0.08 * (4.0 * pi * i as f64 / (NT - 1) as f64).cos();
            (s * w) as f32
        })
        .collect()
}

pub fn to_c(v: Complex32) -> C {
    C::new(v.re, v.im)
}

pub fn from_c(v: C) -> Complex32 {
    Complex32::new(v.re, v.im)
}

/// 12 kHz in, 2400/s baseband out, streaming.
pub struct Front {
    mix: Mixer,
    dec: FirDecimator<Complex32>,
    tmp: Vec<Complex32>,
}

impl Default for Front {
    fn default() -> Self {
        Self::new()
    }
}

impl Front {
    pub fn new() -> Self {
        Front {
            mix: Mixer::new(RATE, -CENTRE_HZ),
            dec: FirDecimator::with_taps(FACTOR, taps()),
            tmp: Vec::new(),
        }
    }
    pub fn process(&mut self, iq: &[Complex32], out: &mut Vec<Complex32>) {
        self.mix.process(iq, &mut self.tmp);
        self.dec.process(&self.tmp, out);
    }
    pub fn reset(&mut self) {
        *self = Front::new();
    }
}

/// Baseband burst (2400/s) to the 12 kHz complex signal: interpolate by 5 and move to +1500 Hz. `amp` scales the output.
pub fn upconvert(x: &[C], amp: f32) -> Vec<Complex32> {
    let h = taps();
    let nt = h.len();
    let n_out = x.len() * FACTOR + nt;
    let mut out = vec![Complex32::new(0.0, 0.0); n_out];
    for (i, v) in x.iter().enumerate() {
        let s = Complex32::new(v.re, v.im) * (FACTOR as f32 * amp);
        for (j, &t) in h.iter().enumerate() {
            out[i * FACTOR + j] += s * t;
        }
    }
    let w = 2.0 * std::f64::consts::PI * CENTRE_HZ / RATE;
    for (n, v) in out.iter_mut().enumerate() {
        let ph = (w * n as f64) % (2.0 * std::f64::consts::PI);
        *v *= Complex32::new(ph.cos() as f32, ph.sin() as f32);
    }
    out
}
