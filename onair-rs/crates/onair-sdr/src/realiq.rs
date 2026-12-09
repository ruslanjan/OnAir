// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Real samples with the signal around a quarter of the rate (an IF at fs/4)
//! to complex samples at half the rate: shift by +fs/4, half-band low-pass,
//! keep every second sample. The same method as libairspy's IQ converter:
//! after the shift the even samples carry only I and the odd ones only Q,
//! so the I path is a symmetric FIR with the even taps and the Q path is a
//! delay with the centre tap.

use onair_core::Complex32;
use std::collections::VecDeque;

/// Half-band taps of a windowed sinc (cut-off fs/4) on each side of the centre.
const HALF: usize = 12;

/// The converter (keeps its history between calls).
#[derive(Debug, Clone)]
pub struct RealToIq {
    /// Taps of the I path (the even taps of the half-band filter).
    taps: Vec<f32>,
    i_hist: VecDeque<f32>,
    q_hist: VecDeque<f32>,
    /// Position in the 4-sample pattern of the shift.
    phase: usize,
    dc: f32,
    pending: Option<f32>,
}

impl Default for RealToIq {
    fn default() -> Self {
        RealToIq::new()
    }
}

impl RealToIq {
    pub fn new() -> RealToIq {
        // h[k] = 0.5 sinc((k - c) / 2) w[k], k = 0..4L-2, c = 2L-1; the nonzero
        // even taps are at k - c odd.
        let n = 4 * HALF - 1;
        let c = (n - 1) as f64 / 2.0;
        let mut taps = Vec::with_capacity(2 * HALF);
        for k in (0..n).step_by(2) {
            let x = (k as f64 - c) / 2.0;
            let s = (std::f64::consts::PI * x).sin() / (std::f64::consts::PI * x);
            let w = 0.42 - 0.5 * (2.0 * std::f64::consts::PI * k as f64 / (n - 1) as f64).cos()
                + 0.08 * (4.0 * std::f64::consts::PI * k as f64 / (n - 1) as f64).cos();
            taps.push(0.5 * s * w);
        }
        let sum: f64 = taps.iter().sum();
        let taps = taps.iter().map(|t| (t * 0.5 / sum) as f32).collect();
        RealToIq {
            taps,
            i_hist: VecDeque::from(vec![0.0; 2 * HALF]),
            q_hist: VecDeque::from(vec![0.0; HALF + 1]),
            phase: 0,
            dc: 0.0,
            pending: None,
        }
    }

    /// Converts `x` (real, full scale 1) and appends the complex samples to `out`.
    pub fn process(&mut self, x: &[f32], out: &mut Vec<Complex32>) {
        for &v in x {
            let v = if v.is_finite() { v } else { 0.0 };
            // slow DC removal (the ADC offset)
            self.dc += 1e-4 * (v - self.dc);
            let v = v - self.dc;
            // multiply by j^n: n = 0 -> I+, 1 -> Q+, 2 -> I-, 3 -> Q-
            let s = if self.phase < 2 { v } else { -v };
            let even = self.phase.is_multiple_of(2);
            self.phase = (self.phase + 1) % 4;
            if even {
                self.pending = Some(s);
                continue;
            }
            let i_in = self.pending.take().unwrap_or(0.0);
            self.i_hist.pop_front();
            self.i_hist.push_back(i_in);
            self.q_hist.pop_front();
            self.q_hist.push_back(s);
            let i: f32 = self
                .i_hist
                .iter()
                .zip(self.taps.iter())
                .map(|(a, b)| a * b)
                .sum();
            let q = 0.5 * self.q_hist[0];
            out.push(Complex32::new(i, q));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Frequency of `z` in cycles per sample.
    fn freq(z: &[Complex32]) -> f64 {
        let mut acc = Complex32::new(0.0, 0.0);
        for w in z.windows(2) {
            acc += w[1] * w[0].conj();
        }
        f64::from(acc.im.atan2(acc.re)) / (2.0 * std::f64::consts::PI)
    }

    fn tone(f: f64, n: usize) -> Vec<f32> {
        (0..n)
            .map(|k| (2.0 * std::f64::consts::PI * f * k as f64).cos() as f32 * 0.5)
            .collect()
    }

    #[test]
    fn if_at_quarter_rate_becomes_baseband() {
        // A real tone at fs/4 - d comes out at +2d (high-side mixing in the
        // radio puts RF above the centre below the IF).
        for d in [0.01, 0.05, -0.03, 0.1] {
            let x = tone(0.25 - d, 20_000);
            let mut c = RealToIq::new();
            let mut out = Vec::new();
            c.process(&x, &mut out);
            assert_eq!(out.len(), 10_000);
            let f = freq(&out[1000..]);
            assert!((f - 2.0 * d).abs() < 1e-3, "d {d}: {f}");
            // the level: half the real amplitude, no image
            let p: f32 = out[1000..].iter().map(|z| z.norm_sqr()).sum::<f32>() / 9000.0;
            assert!((p.sqrt() - 0.25).abs() < 0.02, "{}", p.sqrt());
        }
        // pieces give the same result as the whole
        let x = tone(0.2, 1001);
        let mut whole = Vec::new();
        RealToIq::new().process(&x, &mut whole);
        let mut c = RealToIq::new();
        let mut parts = Vec::new();
        for ch in x.chunks(7) {
            c.process(ch, &mut parts);
        }
        assert_eq!(whole, parts);
        let mut out = Vec::new();
        RealToIq::new().process(&[f32::NAN, f32::INFINITY], &mut out);
        assert!(out[0].re.is_finite());
    }
}
