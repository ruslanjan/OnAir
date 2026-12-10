// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DSP helpers of this crate on top of rusty-air-sdr-dsp: a mix / low-pass / decimate stage (port of core/include/dect2/dsp/
//! group_decimator.h: Blackman windowed sinc, unity gain at DC) and an FM discriminator.

use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_dsp::{FirDecimator, Mixer};
use std::f64::consts::PI;

/// Mixes `mid_hz` to 0 Hz, low-passes to `half_span_hz` and decimates by `d`.
pub struct GroupDecimator {
    mix: Mixer,
    dec: FirDecimator<Complex32>,
    out_rate: f64,
    tmp: Vec<Complex32>,
    out: Vec<Complex32>,
}

impl GroupDecimator {
    /// None when the transition band left between `half_span_hz` and rate / d - `half_span_hz` is narrower than `min_trans_hz`.
    pub fn new(
        rate: f64,
        mid_hz: f64,
        half_span_hz: f64,
        d: usize,
        min_trans_hz: f64,
        max_taps: usize,
    ) -> Option<Self> {
        if rate.is_nan() || rate <= 0.0 || d < 2 {
            return None;
        }
        let fo = rate / d as f64;
        let stop = fo - half_span_hz;
        if stop - half_span_hz < min_trans_hz {
            return None;
        }
        let nt = ((5.5 * rate / (stop - half_span_hz)).ceil() as usize).min(max_taps) | 1;
        let cutoff = 0.5 * (half_span_hz + stop) / rate;
        let m = (nt / 2) as f64;
        let mut h: Vec<f64> = (0..nt)
            .map(|i| {
                let k = i as f64 - m;
                let s = if k == 0.0 {
                    2.0 * cutoff
                } else {
                    (2.0 * PI * cutoff * k).sin() / (PI * k)
                };
                let w = if nt > 1 {
                    0.42 - 0.5 * (2.0 * PI * i as f64 / (nt - 1) as f64).cos()
                        + 0.08 * (4.0 * PI * i as f64 / (nt - 1) as f64).cos()
                } else {
                    1.0
                };
                s * w
            })
            .collect();
        let sum: f64 = h.iter().sum();
        h.iter_mut().for_each(|v| *v /= sum);
        Some(GroupDecimator {
            mix: Mixer::new(rate, -mid_hz),
            dec: FirDecimator::with_taps(d, h.iter().map(|&v| v as f32).collect()),
            out_rate: fo,
            tmp: Vec::new(),
            out: Vec::new(),
        })
    }
    pub fn out_rate(&self) -> f64 {
        self.out_rate
    }
    pub fn process(&mut self, x: &[Complex32]) -> &[Complex32] {
        self.mix.process(x, &mut self.tmp);
        self.dec.process(&self.tmp, &mut self.out);
        &self.out
    }
}

/// Instantaneous frequency (Hz) of consecutive samples.
#[derive(Default, Clone)]
pub struct Discriminator {
    prev: Complex32,
}

impl Discriminator {
    pub fn next(&mut self, v: Complex32, rate: f64) -> f32 {
        let m = v * self.prev.conj();
        self.prev = v;
        (f64::from(m.im).atan2(f64::from(m.re)) * rate / (2.0 * PI)) as f32
    }
}
