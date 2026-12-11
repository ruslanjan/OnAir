// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Whole-span decoding: the span decimator. Port of the C++
//! `engine/widespan.cpp`.
//!
//! [`WideDecimator`] mixes the dial frequency to 0 Hz and brings the span
//! (at most [`span_cap_hz`]) down to a rate of 1.5 times the span (at least
//! 260 kHz). It uses a windowed-sinc FIR (Blackman window) that it
//! calculates only at the output samples.

use rusty_air_sdr_core::Complex32;
use std::sync::atomic::{AtomicU64, Ordering};

/// The default cap on the span (one decoder per slice: a wider span costs
/// more processor time).
pub const MAX_SPAN_HZ: f64 = 250_000.0;

static CAP: AtomicU64 = AtomicU64::new(0);

/// The span cap: [`MAX_SPAN_HZ`] until [`set_span_cap_hz`] changes it.
pub fn span_cap_hz() -> f64 {
    let c = f64::from_bits(CAP.load(Ordering::Relaxed));
    if c > 0.0 { c } else { MAX_SPAN_HZ }
}

/// Change the span cap (0 or less: the default). The user may ask for a
/// wider span; it only costs processor time.
pub fn set_span_cap_hz(hz: f64) {
    let v = if hz.is_finite() && hz > 0.0 { hz } else { 0.0 };
    CAP.store(v.to_bits(), Ordering::Relaxed);
}

/// The decimator (see the module text).
#[derive(Debug, Clone, Default)]
pub struct WideDecimator {
    fs: f64,
    out_rate: f64,
    span: f64,
    off: f64,
    dec: usize,
    h: Vec<f32>,
    buf: Vec<Complex32>,
    pos: usize,
    rot: (f32, f32),
    step: (f32, f32),
    rot_count: u32,
}

impl WideDecimator {
    pub fn new(in_rate: f64, span_hz: f64) -> WideDecimator {
        let mut d = WideDecimator::default();
        d.configure(in_rate, span_hz);
        d
    }

    /// When the input is too slow to split (below 260 kHz), the output
    /// rate is the input rate and the span is at most 80 % of it.
    pub fn configure(&mut self, in_rate: f64, span_hz: f64) {
        self.fs = if in_rate.is_finite() && in_rate > 0.0 {
            in_rate
        } else {
            0.0
        };
        let span_hz = if span_hz.is_finite() { span_hz } else { 0.0 };
        self.span = span_hz.min(span_cap_hz()).max(1000.0);
        let want = (1.5 * self.span).max(260_000.0);
        self.dec = ((self.fs / want).floor() as usize).max(1);
        self.out_rate = self.fs / self.dec as f64;
        self.span = self.span.min(0.8 * self.out_rate);
        self.h.clear();
        if self.dec > 1 {
            // pass to the span edge, stop where it would fold back onto it
            let (lo, hi) = (self.span / 2.0, self.out_rate - self.span / 2.0);
            let fc = 0.5 * (lo + hi) / self.fs;
            let tr = (hi - lo) / self.fs;
            let n = (((4.0 / tr).ceil() as usize) | 1).max(2 * self.dec + 1);
            let pi = std::f64::consts::PI;
            let mut s = 0.0;
            let mut h = Vec::with_capacity(n);
            for i in 0..n {
                let m = i as f64 - (n - 1) as f64 / 2.0;
                let sinc = if m == 0.0 {
                    2.0 * fc
                } else {
                    (2.0 * pi * fc * m).sin() / (pi * m)
                };
                let a = 2.0 * pi * i as f64 / (n - 1) as f64;
                let w = 0.42 - 0.5 * a.cos() + 0.08 * (2.0 * a).cos();
                h.push(sinc * w);
                s += sinc * w;
            }
            self.h = h.into_iter().map(|v| (v / s) as f32).collect();
        }
        self.set_offset_hz(self.off);
        self.reset();
    }

    /// Where the dial is in the input (mixed to 0 Hz).
    pub fn set_offset_hz(&mut self, hz: f64) {
        self.off = hz;
        if self.fs > 0.0 {
            let w = -std::f64::consts::TAU * hz / self.fs;
            self.step = (w.cos() as f32, w.sin() as f32);
        }
    }

    pub fn reset(&mut self) {
        self.rot = (1.0, 0.0);
        self.rot_count = 0;
        self.buf.clear();
        self.buf.resize(self.h.len(), Complex32::default());
        self.pos = 0;
    }

    pub fn out_rate(&self) -> f64 {
        self.out_rate
    }

    pub fn span_hz(&self) -> f64 {
        self.span
    }

    pub fn decimation(&self) -> usize {
        self.dec
    }

    fn mix(&mut self, x: Complex32) -> Complex32 {
        let (rr, ri) = self.rot;
        let (sr, si) = self.step;
        let y = Complex32::new(x.re * rr - x.im * ri, x.re * ri + x.im * rr);
        let (mut nr, mut ni) = (rr * sr - ri * si, rr * si + ri * sr);
        self.rot_count += 1;
        if self.rot_count >= 1024 {
            self.rot_count = 0;
            let g = 1.0 / (nr * nr + ni * ni).sqrt();
            nr *= g;
            ni *= g;
        }
        self.rot = (nr, ni);
        y
    }

    /// Appends the output to `out`.
    pub fn process(&mut self, x: &[Complex32], out: &mut Vec<Complex32>) {
        if self.fs <= 0.0 {
            return;
        }
        if self.dec == 1 {
            for &v in x {
                let y = self.mix(v);
                out.push(y);
            }
            return;
        }
        for &v in x {
            let y = self.mix(v);
            self.buf.push(y);
        }
        let n = self.h.len();
        while self.pos + n <= self.buf.len() {
            let b = &self.buf[self.pos..self.pos + n];
            let mut acc = Complex32::default();
            for (h, s) in self.h.iter().zip(b) {
                acc += s * *h;
            }
            out.push(acc);
            self.pos += self.dec;
        }
        if self.pos > 65_536 {
            self.buf.drain(..self.pos);
            self.pos = 0;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tone(n: usize, fs: f64, f: f64) -> Vec<Complex32> {
        (0..n)
            .map(|i| {
                let p = std::f64::consts::TAU * f * i as f64 / fs;
                Complex32::new(p.cos() as f32, p.sin() as f32)
            })
            .collect()
    }

    fn power(x: &[Complex32]) -> f64 {
        x.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / x.len().max(1) as f64
    }

    #[test]
    fn rates_and_cap() {
        let d = WideDecimator::new(2.4e6, 200e3);
        assert_eq!(d.decimation(), 8);
        assert!((d.out_rate() - 300e3).abs() < 1e-6);
        assert_eq!(d.span_hz(), 200e3);
        // capped at 250 kHz
        let d = WideDecimator::new(10e6, 2e6);
        assert_eq!(d.span_hz(), MAX_SPAN_HZ);
        // too slow to split
        let d = WideDecimator::new(192e3, 200e3);
        assert_eq!(d.decimation(), 1);
        assert!((d.span_hz() - 0.8 * 192e3).abs() < 1e-6);
        let mut d = WideDecimator::new(f64::NAN, 1.0);
        let mut out = Vec::new();
        d.process(&tone(100, 1e6, 0.0), &mut out);
        assert!(out.is_empty());
    }

    #[test]
    fn passes_the_span_and_stops_the_rest() {
        let fs = 2.4e6;
        let mut d = WideDecimator::new(fs, 200e3);
        d.set_offset_hz(500e3);
        // 550 kHz is +50 kHz from the dial: passes
        let mut out = Vec::new();
        d.process(&tone(240_000, fs, 550e3), &mut out);
        assert!((out.len() as i64 - 30_000).abs() < 100, "{}", out.len());
        let p = power(&out[1000..]);
        assert!((p - 1.0).abs() < 0.05, "{p}");
        // at 0 Hz after the mixer: the phase steps by 50 kHz / 300 kHz each sample
        let ph = (out[2001] * out[2000].conj()).arg() as f64;
        assert!(
            (ph - std::f64::consts::TAU * 50e3 / 300e3).abs() < 0.01,
            "{ph}"
        );
        // 900 kHz is +400 kHz: stopped (it would fold to +100 kHz)
        d.reset();
        let mut out = Vec::new();
        d.process(&tone(240_000, fs, 900e3), &mut out);
        let p = power(&out[1000..]);
        assert!(p < 1e-4, "{p}");
    }
}
