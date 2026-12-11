// SPDX-License-Identifier: GPL-3.0-or-later
//! Biquad filters from the RBJ Audio EQ Cookbook (transposed direct form II).

use crate::util::Sample;
use std::f32::consts::PI;

/// Second-order IIR section over `f32` or `Complex32` samples.
#[derive(Debug, Clone)]
pub struct Biquad<S: Sample = f32> {
    b0: f32,
    b1: f32,
    b2: f32,
    a1: f32,
    a2: f32,
    z1: S,
    z2: S,
}

impl<S: Sample> Biquad<S> {
    fn from_coeffs(b: [f32; 3], a: [f32; 3]) -> Self {
        let a0 = a[0];
        let ok = [b[0], b[1], b[2], a[1], a[2], a0]
            .iter()
            .all(|v| v.is_finite())
            && a0.abs() > 1e-20;
        let (b, a) = if ok {
            (b, a)
        } else {
            ([1.0, 0.0, 0.0], [1.0, 0.0, 0.0])
        };
        let a0 = a[0];
        Biquad {
            b0: b[0] / a0,
            b1: b[1] / a0,
            b2: b[2] / a0,
            a1: a[1] / a0,
            a2: a[2] / a0,
            z1: S::default(),
            z2: S::default(),
        }
    }

    fn params(fs: f32, f0: f32, q: f32) -> (f32, f32) {
        let fs = if fs.is_finite() && fs > 0.0 { fs } else { 1.0 };
        let f0 = if f0.is_finite() {
            f0.clamp(fs * 1e-6, fs * 0.499)
        } else {
            fs / 4.0
        };
        let q = if q.is_finite() {
            q.max(0.01)
        } else {
            std::f32::consts::FRAC_1_SQRT_2
        };
        let w0 = 2.0 * PI * f0 / fs;
        (w0.cos(), w0.sin() / (2.0 * q))
    }

    /// Low-pass at `f0` Hz with quality `q` (0.707 = Butterworth).
    pub fn lowpass(sample_rate: f32, f0: f32, q: f32) -> Self {
        let (c, al) = Self::params(sample_rate, f0, q);
        Self::from_coeffs(
            [(1.0 - c) / 2.0, 1.0 - c, (1.0 - c) / 2.0],
            [1.0 + al, -2.0 * c, 1.0 - al],
        )
    }
    /// High-pass at `f0` Hz.
    pub fn highpass(sample_rate: f32, f0: f32, q: f32) -> Self {
        let (c, al) = Self::params(sample_rate, f0, q);
        Self::from_coeffs(
            [(1.0 + c) / 2.0, -(1.0 + c), (1.0 + c) / 2.0],
            [1.0 + al, -2.0 * c, 1.0 - al],
        )
    }
    /// Band-pass centred on `f0` Hz with 0 dB peak gain; bandwidth is `f0 / q`.
    pub fn bandpass(sample_rate: f32, f0: f32, q: f32) -> Self {
        let (c, al) = Self::params(sample_rate, f0, q);
        Self::from_coeffs([al, 0.0, -al], [1.0 + al, -2.0 * c, 1.0 - al])
    }
    /// Notch at `f0` Hz.
    pub fn notch(sample_rate: f32, f0: f32, q: f32) -> Self {
        let (c, al) = Self::params(sample_rate, f0, q);
        Self::from_coeffs([1.0, -2.0 * c, 1.0], [1.0 + al, -2.0 * c, 1.0 - al])
    }

    /// Filter one sample.
    #[inline]
    pub fn process_sample(&mut self, x: S) -> S {
        if !x.finite() {
            self.reset();
            return S::default();
        }
        let y = x * self.b0 + self.z1;
        self.z1 = x * self.b1 - y * self.a1 + self.z2;
        self.z2 = x * self.b2 - y * self.a2;
        if y.finite() && self.z1.finite() && self.z2.finite() {
            y
        } else {
            self.reset();
            S::default()
        }
    }
    /// Filter a block in place.
    pub fn process_in_place(&mut self, buf: &mut [S]) {
        buf.iter_mut().for_each(|x| *x = self.process_sample(*x));
    }
    /// Clear the state.
    pub fn reset(&mut self) {
        self.z1 = S::default();
        self.z2 = S::default();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::goertzel::tone_amplitude;

    fn gain(mut f: Biquad<f32>, fs: f32, tone: f32) -> f32 {
        let mut x: Vec<f32> = (0..48_000)
            .map(|i| (2.0 * PI * tone * i as f32 / fs).sin())
            .collect();
        f.process_in_place(&mut x);
        tone_amplitude(&x[8000..], fs, tone)
    }

    #[test]
    fn responses() {
        let fs = 48_000.0;
        assert!((gain(Biquad::lowpass(fs, 1000.0, 0.707), fs, 100.0) - 1.0).abs() < 0.01);
        assert!((gain(Biquad::lowpass(fs, 1000.0, 0.707), fs, 1000.0) - 0.707).abs() < 0.01);
        assert!(gain(Biquad::lowpass(fs, 1000.0, 0.707), fs, 10_000.0) < 0.02);
        assert!(gain(Biquad::highpass(fs, 1000.0, 0.707), fs, 100.0) < 0.02);
        assert!((gain(Biquad::bandpass(fs, 2000.0, 5.0), fs, 2000.0) - 1.0).abs() < 0.01);
        assert!(gain(Biquad::notch(fs, 2000.0, 5.0), fs, 2000.0) < 0.01);
        let mut b = Biquad::<f32>::lowpass(f32::NAN, f32::NAN, f32::NAN);
        assert_eq!(b.process_sample(f32::NAN), 0.0);
        assert!(b.process_sample(1.0).is_finite());
    }
}
