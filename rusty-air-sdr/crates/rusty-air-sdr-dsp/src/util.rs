// SPDX-License-Identifier: GPL-3.0-or-later
//! Small helpers: power and dB conversions, and the [`Sample`] trait that
//! lets filters work on both `f32` and [`Complex32`].

use rusty_air_sdr_core::Complex32;
use std::ops::{Add, AddAssign, Mul, Sub};

/// The lowest level that the dB helpers return (for zero or bad input).
pub const FLOOR_DB: f32 = -200.0;

/// A sample type that the generic blocks accept: `f32` or [`Complex32`].
pub trait Sample:
    Copy
    + Default
    + Send
    + Sync
    + std::fmt::Debug
    + 'static
    + Add<Output = Self>
    + Sub<Output = Self>
    + Mul<f32, Output = Self>
    + AddAssign
{
    /// True when every component is finite.
    fn finite(self) -> bool;
    /// Squared magnitude.
    fn power(self) -> f32;
}

impl Sample for f32 {
    #[inline]
    fn finite(self) -> bool {
        self.is_finite()
    }
    #[inline]
    fn power(self) -> f32 {
        self * self
    }
}

impl Sample for Complex32 {
    #[inline]
    fn finite(self) -> bool {
        self.re.is_finite() && self.im.is_finite()
    }
    #[inline]
    fn power(self) -> f32 {
        self.norm_sqr()
    }
}

/// Mean power (mean of |x|^2) of a block; non-finite samples are skipped.
/// Returns 0 for an empty block.
pub fn mean_power<S: Sample>(x: &[S]) -> f32 {
    let mut sum = 0.0f64;
    let mut n = 0usize;
    for &s in x {
        let p = s.power();
        if p.is_finite() {
            sum += p as f64;
            n += 1;
        }
    }
    if n == 0 { 0.0 } else { (sum / n as f64) as f32 }
}

/// Mean power of a complex block in dBFS (a full-scale tone, |x| = 1, is 0 dB).
/// Returns [`FLOOR_DB`] for an empty or silent block.
pub fn power_db(x: &[Complex32]) -> f32 {
    power_to_db(mean_power(x))
}

/// RMS of a real block (non-finite samples skipped).
pub fn rms(x: &[f32]) -> f32 {
    mean_power(x).sqrt()
}

/// Power ratio to dB, clamped at [`FLOOR_DB`].
pub fn power_to_db(p: f32) -> f32 {
    if p.is_finite() && p > 0.0 {
        (10.0 * p.log10()).max(FLOOR_DB)
    } else {
        FLOOR_DB
    }
}

/// dB to power ratio.
pub fn db_to_power(db: f32) -> f32 {
    10f32.powf(db / 10.0)
}

/// Amplitude ratio to dB, clamped at [`FLOOR_DB`].
pub fn amplitude_to_db(a: f32) -> f32 {
    if a.is_finite() && a > 0.0 {
        (20.0 * a.log10()).max(FLOOR_DB)
    } else {
        FLOOR_DB
    }
}

/// dB to amplitude ratio.
pub fn db_to_amplitude(db: f32) -> f32 {
    10f32.powf(db / 20.0)
}

/// Replace non-finite samples by zero; returns the count replaced.
pub fn sanitize<S: Sample>(x: &mut [S]) -> usize {
    let mut n = 0;
    for s in x.iter_mut() {
        if !s.finite() {
            *s = S::default();
            n += 1;
        }
    }
    n
}

/// A one-pole smoothing coefficient for a time constant `tau_s` at `sample_rate`.
/// Returns a value in (0, 1]; 1 means no smoothing.
pub fn one_pole_alpha(sample_rate: f32, tau_s: f32) -> f32 {
    let n = sample_rate * tau_s;
    if !n.is_finite() || n <= 0.0 {
        1.0
    } else {
        (1.0 - (-1.0 / n).exp()).clamp(1e-9, 1.0)
    }
}

/// Clamp a value that may be NaN: NaN becomes `default`.
pub(crate) fn finite_or(v: f32, default: f32) -> f32 {
    if v.is_finite() { v } else { default }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn db_helpers() {
        assert_eq!(power_db(&[]), FLOOR_DB);
        assert!((power_db(&[Complex32::new(1.0, 0.0); 4])).abs() < 1e-6);
        assert!((power_db(&[Complex32::new(0.1, 0.0)]) + 20.0).abs() < 1e-4);
        assert!((db_to_power(power_to_db(0.25)) - 0.25).abs() < 1e-6);
        assert!((db_to_amplitude(amplitude_to_db(0.5)) - 0.5).abs() < 1e-6);
        assert_eq!(power_to_db(f32::NAN), FLOOR_DB);
        let x = [Complex32::new(f32::NAN, 0.0), Complex32::new(1.0, 0.0)];
        assert!((power_db(&x)).abs() < 1e-6);
        let mut y = [1.0, f32::INFINITY, f32::NAN];
        assert_eq!(sanitize(&mut y), 2);
        assert_eq!(y, [1.0, 0.0, 0.0]);
    }
}
