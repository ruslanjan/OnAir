// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Windowed-sinc low-pass taps for a given number of taps: one copy for the mode crates that made their own.

use std::f64::consts::PI;

/// The fixed windows of [`sinc_lowpass`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SincWindow {
    /// `0.54 - 0.46 cos(2 pi i / (n - 1))`.
    Hamming,
    /// `0.42 - 0.5 cos(2 pi i / (n - 1)) + 0.08 cos(4 pi i / (n - 1))`.
    Blackman,
}

/// Low-pass taps: exactly `n` taps (at least 1), the -6 dB point at `cutoff` (cycles per sample), unity DC gain.
///
/// The taps are `f64`; a caller that needs `f32` converts them. For a design from a transition width, use
/// [`lowpass_taps`](super::lowpass_taps).
pub fn sinc_lowpass(n: usize, cutoff: f64, window: SincWindow) -> Vec<f64> {
    let n = n.max(1);
    let centre = (n - 1) as f64 / 2.0;
    let mut h: Vec<f64> = (0..n)
        .map(|i| {
            let t = i as f64 - centre;
            let s = if t == 0.0 {
                2.0 * cutoff
            } else {
                (2.0 * PI * cutoff * t).sin() / (PI * t)
            };
            let a = if n > 1 {
                2.0 * PI * i as f64 / (n - 1) as f64
            } else {
                PI
            };
            let w = match window {
                SincWindow::Hamming => 0.54 - 0.46 * a.cos(),
                SincWindow::Blackman => 0.42 - 0.5 * a.cos() + 0.08 * (2.0 * a).cos(),
            };
            s * w
        })
        .collect();
    let sum: f64 = h.iter().sum();
    if sum.abs() > 1e-30 {
        h.iter_mut().for_each(|v| *v /= sum);
    }
    h
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gain(h: &[f64], f: f64) -> f64 {
        let (mut re, mut im) = (0.0, 0.0);
        for (i, &v) in h.iter().enumerate() {
            re += v * (2.0 * PI * f * i as f64).cos();
            im -= v * (2.0 * PI * f * i as f64).sin();
        }
        re.hypot(im)
    }

    #[test]
    fn length_symmetry_and_response() {
        for w in [SincWindow::Hamming, SincWindow::Blackman] {
            for n in [1usize, 2, 3, 64, 65, 129] {
                let h = sinc_lowpass(n, 0.1, w);
                assert_eq!(h.len(), n);
                assert!((h.iter().sum::<f64>() - 1.0).abs() < 1e-12);
                for i in 0..n {
                    assert!((h[i] - h[n - 1 - i]).abs() < 1e-15);
                }
            }
            let h = sinc_lowpass(129, 0.1, w);
            assert!(gain(&h, 0.02) > 0.99);
            assert!((gain(&h, 0.1) - 0.5).abs() < 0.02);
            assert!(gain(&h, 0.2) < 0.01);
        }
        assert_eq!(sinc_lowpass(0, 0.1, SincWindow::Hamming).len(), 1);
    }
}
