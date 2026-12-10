// SPDX-License-Identifier: GPL-3.0-or-later
//! Numerically controlled oscillator and frequency shifter.
//!
//! The oscillator is a complex rotator (one complex multiply per sample). Its
//! phase is also kept in `f64` and the rotator is rebuilt from it every
//! [`RENORM_INTERVAL`] samples, so neither amplitude nor phase drifts.

use num_complex::Complex64;
use rusty_air_sdr_core::Complex32;
use std::f64::consts::TAU;

/// Samples between rebuilds of the rotator from the exact phase.
pub const RENORM_INTERVAL: u32 = 1024;

/// Complex oscillator `exp(j 2 pi f t)`.
#[derive(Debug, Clone)]
pub struct Nco {
    sample_rate: f64,
    freq_hz: f64,
    /// Phase (radians, wrapped) of the sample that `rot` holds.
    phase: f64,
    step: f64,
    rot: Complex64,
    rot_step: Complex64,
    count: u32,
}

fn cis(ph: f64) -> Complex64 {
    let (s, c) = ph.sin_cos();
    Complex64::new(c, s)
}

impl Nco {
    /// Oscillator at `freq_hz` (may be negative). A bad sample rate becomes 1 Hz.
    pub fn new(sample_rate: f64, freq_hz: f64) -> Self {
        let sample_rate = if sample_rate.is_finite() && sample_rate > 0.0 {
            sample_rate
        } else {
            1.0
        };
        let mut n = Nco {
            sample_rate,
            freq_hz: 0.0,
            phase: 0.0,
            step: 0.0,
            rot: Complex64::new(1.0, 0.0),
            rot_step: Complex64::new(1.0, 0.0),
            count: 0,
        };
        n.set_frequency(freq_hz);
        n
    }
    /// Change the frequency; the phase stays continuous. Non-finite becomes 0.
    pub fn set_frequency(&mut self, freq_hz: f64) {
        self.freq_hz = if freq_hz.is_finite() { freq_hz } else { 0.0 };
        self.step = (TAU * self.freq_hz / self.sample_rate).rem_euclid(TAU);
        self.rot_step = cis(self.step);
        self.rot = cis(self.phase);
        self.count = 0;
    }
    /// Frequency in Hz.
    pub fn frequency(&self) -> f64 {
        self.freq_hz
    }
    /// Sample rate in Hz.
    pub fn sample_rate(&self) -> f64 {
        self.sample_rate
    }
    /// Current phase in radians (0 ..< 2 pi).
    pub fn phase(&self) -> f64 {
        self.phase
    }
    /// Set the phase (radians).
    pub fn set_phase(&mut self, phase: f64) {
        self.phase = if phase.is_finite() {
            phase.rem_euclid(TAU)
        } else {
            0.0
        };
        self.rot = cis(self.phase);
        self.count = 0;
    }
    /// Next oscillator sample.
    #[inline]
    pub fn next_sample(&mut self) -> Complex32 {
        let out = Complex32::new(self.rot.re as f32, self.rot.im as f32);
        self.rot *= self.rot_step;
        self.phase += self.step;
        if self.phase >= TAU {
            self.phase -= TAU;
        }
        self.count += 1;
        if self.count >= RENORM_INTERVAL {
            self.count = 0;
            self.rot = cis(self.phase);
        }
        out
    }
    /// Fill `out` with oscillator samples.
    pub fn fill(&mut self, out: &mut [Complex32]) {
        out.iter_mut().for_each(|o| *o = self.next_sample());
    }
}

/// Frequency shifter: `out = in * exp(j 2 pi shift t)`. A positive shift
/// moves the signal up. To bring a signal at +f Hz to DC, use shift -f.
#[derive(Debug, Clone)]
pub struct Mixer {
    nco: Nco,
}

impl Mixer {
    /// New shifter.
    pub fn new(sample_rate: f64, shift_hz: f64) -> Self {
        Mixer {
            nco: Nco::new(sample_rate, shift_hz),
        }
    }
    /// Change the shift (phase continuous).
    pub fn set_shift(&mut self, shift_hz: f64) {
        self.nco.set_frequency(shift_hz);
    }
    /// The shift in Hz.
    pub fn shift(&self) -> f64 {
        self.nco.frequency()
    }
    /// Shift a block in place. Non-finite samples become zero.
    pub fn process_in_place(&mut self, buf: &mut [Complex32]) {
        if self.nco.step == 0.0 && self.nco.phase == 0.0 {
            for x in buf.iter_mut() {
                if !(x.re.is_finite() && x.im.is_finite()) {
                    *x = Complex32::default();
                }
            }
            return;
        }
        for x in buf.iter_mut() {
            let r = self.nco.next_sample();
            *x = if x.re.is_finite() && x.im.is_finite() {
                *x * r
            } else {
                Complex32::default()
            };
        }
    }
    /// Shift a block into `out` (cleared first).
    pub fn process(&mut self, input: &[Complex32], out: &mut Vec<Complex32>) {
        out.clear();
        out.extend_from_slice(input);
        self.process_in_place(out);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nco_long_run_stays_exact() {
        let fs = 2.4e6;
        let f = 123_456.7;
        let mut n = Nco::new(fs, f);
        let total = 3_000_000u64;
        let mut last = Complex32::default();
        for _ in 0..total {
            last = n.next_sample();
        }
        let w = cis(TAU * f * (total - 1) as f64 / fs);
        let want = Complex32::new(w.re as f32, w.im as f32);
        assert!((last - want).norm() < 1e-4, "{last} vs {want}");
        assert!((last.norm() - 1.0).abs() < 1e-5);
    }

    #[test]
    fn mixer_shifts_tone_and_is_block_independent() {
        let fs = 48_000.0;
        let mut a = Mixer::new(fs, -1000.0);
        let mut b = Mixer::new(fs, -1000.0);
        let x: Vec<Complex32> = (0..4800)
            .map(|i| {
                let w = cis(TAU * 1000.0 * i as f64 / fs);
                Complex32::new(w.re as f32, w.im as f32)
            })
            .collect();
        let mut y = x.clone();
        a.process_in_place(&mut y);
        for v in &y {
            assert!((v - Complex32::new(1.0, 0.0)).norm() < 1e-4);
        }
        let mut z = Vec::new();
        let mut tmp = Vec::new();
        for c in x.chunks(77) {
            b.process(c, &mut tmp);
            z.extend_from_slice(&tmp);
        }
        for (p, q) in y.iter().zip(&z) {
            assert!((p - q).norm() < 1e-6);
        }
        let mut bad = [Complex32::new(f32::NAN, 0.0)];
        a.process_in_place(&mut bad);
        assert_eq!(bad[0], Complex32::default());
        let mut c = Mixer::new(f64::NAN, f64::INFINITY);
        c.process_in_place(&mut bad);
    }
}
