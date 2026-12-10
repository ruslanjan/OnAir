// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The root raised cosine pulse: one copy for all mode crates.

use std::f64::consts::PI;

/// The root raised cosine impulse response at `t` symbol periods, for the roll-off `alpha` (0 to 1).
///
/// The scale is that of the usual formula: the value at `t = 0` is `1 - alpha + 4 alpha / pi`, and the energy of the
/// pulse is 1 for a symbol period of 1. `alpha = 0` gives `sin(pi t) / (pi t)`. At the two points where the formula
/// is 0 / 0 (`t = 0` and `|t| = 1 / (4 alpha)`) the function returns the limit. A caller that makes filter taps
/// samples this function and then applies its own gain.
pub fn rrc_pulse(t: f64, alpha: f64) -> f64 {
    let a = alpha;
    if t.abs() < 1e-9 {
        return 1.0 - a + 4.0 * a / PI;
    }
    if a > 0.0 && (t.abs() - 1.0 / (4.0 * a)).abs() < 1e-9 {
        return a / 2f64.sqrt()
            * ((1.0 + 2.0 / PI) * (PI / (4.0 * a)).sin()
                + (1.0 - 2.0 / PI) * (PI / (4.0 * a)).cos());
    }
    ((PI * t * (1.0 - a)).sin() + 4.0 * a * t * (PI * t * (1.0 + a)).cos())
        / (PI * t * (1.0 - 16.0 * a * a * t * t))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn centre_symmetry_and_sinc() {
        for a in [0.0, 0.2, 0.35, 0.5, 1.0] {
            assert!((rrc_pulse(0.0, a) - (1.0 - a + 4.0 * a / PI)).abs() < 1e-15);
            for k in 1..200 {
                let t = k as f64 / 16.0;
                assert_eq!(rrc_pulse(t, a), rrc_pulse(-t, a));
            }
        }
        for k in 1..100 {
            let t = k as f64 / 7.0;
            assert!((rrc_pulse(t, 0.0) - (PI * t).sin() / (PI * t)).abs() < 1e-15);
        }
    }

    #[test]
    fn continuous_at_the_singular_points() {
        for a in [0.2, 0.25, 0.35, 0.5, 1.0] {
            let t0 = 1.0 / (4.0 * a);
            let at = rrc_pulse(t0, a);
            for d in [1e-5, -1e-5] {
                assert!((rrc_pulse(t0 + d, a) - at).abs() < 1e-4, "alpha {a}");
            }
            assert!((rrc_pulse(1e-6, a) - rrc_pulse(0.0, a)).abs() < 1e-9);
        }
    }

    /// Two root raised cosine filters in series are a Nyquist filter: no intersymbol interference.
    #[test]
    fn matched_pair_is_nyquist() {
        let sps = 8;
        let half = 12 * sps as i32;
        for a in [0.2, 0.35, 0.5] {
            let h: Vec<f64> = (-half..=half)
                .map(|i| rrc_pulse(i as f64 / sps as f64, a) / (sps as f64).sqrt())
                .collect();
            for n in 0..6usize {
                let lag = n * sps;
                let c: f64 = h.iter().zip(&h[lag..]).map(|(x, y)| x * y).sum();
                let want = if n == 0 { 1.0 } else { 0.0 };
                assert!((c - want).abs() < 2e-3, "alpha {a}, symbol {n}: {c}");
            }
        }
    }
}
