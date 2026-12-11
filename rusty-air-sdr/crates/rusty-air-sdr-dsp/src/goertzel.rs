// SPDX-License-Identifier: GPL-3.0-or-later
//! Goertzel single-frequency detector.

use std::f64::consts::TAU;

/// Streaming Goertzel detector over blocks of `block_len` real samples.
#[derive(Debug, Clone)]
pub struct Goertzel {
    coeff: f64,
    s1: f64,
    s2: f64,
    len: usize,
    count: usize,
}

impl Goertzel {
    /// Detector for `freq_hz` at `sample_rate`, one result per `block_len` samples.
    pub fn new(sample_rate: f32, freq_hz: f32, block_len: usize) -> Self {
        let w = TAU * freq_hz as f64 / sample_rate as f64;
        let w = if w.is_finite() { w } else { 0.0 };
        Goertzel {
            coeff: 2.0 * w.cos(),
            s1: 0.0,
            s2: 0.0,
            len: block_len.max(1),
            count: 0,
        }
    }
    /// Push one sample; at the end of each block return the tone amplitude
    /// (a sine of amplitude A at the frequency gives about A).
    #[inline]
    pub fn push(&mut self, x: f32) -> Option<f32> {
        let x = if x.is_finite() { x as f64 } else { 0.0 };
        let s = x + self.coeff * self.s1 - self.s2;
        self.s2 = self.s1;
        self.s1 = s;
        self.count += 1;
        if self.count < self.len {
            return None;
        }
        let p = self.s1 * self.s1 + self.s2 * self.s2 - self.coeff * self.s1 * self.s2;
        self.reset();
        let a = 2.0 * p.max(0.0).sqrt() / self.len as f64;
        Some(if a.is_finite() { a as f32 } else { 0.0 })
    }
    /// Start a new block.
    pub fn reset(&mut self) {
        self.s1 = 0.0;
        self.s2 = 0.0;
        self.count = 0;
    }
}

/// Amplitude of the tone at `freq_hz` in a whole real block (0 for an empty block).
pub fn tone_amplitude(x: &[f32], sample_rate: f32, freq_hz: f32) -> f32 {
    if x.is_empty() {
        return 0.0;
    }
    let mut g = Goertzel::new(sample_rate, freq_hz, x.len());
    let mut out = 0.0;
    for &v in x {
        if let Some(a) = g.push(v) {
            out = a;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn detects_tone() {
        let fs = 8000.0;
        let x: Vec<f32> = (0..800)
            .map(|i| 0.7 * (TAU as f32 * 1000.0 * i as f32 / fs).sin())
            .collect();
        assert!((tone_amplitude(&x, fs, 1000.0) - 0.7).abs() < 0.01);
        assert!(tone_amplitude(&x, fs, 1500.0) < 0.01);
        assert_eq!(tone_amplitude(&[], fs, 1000.0), 0.0);
        let mut g = Goertzel::new(fs, 1000.0, 400);
        let r: Vec<f32> = x.iter().filter_map(|&v| g.push(v)).collect();
        assert_eq!(r.len(), 2);
        assert!(g.push(f32::NAN).is_none());
    }
}
