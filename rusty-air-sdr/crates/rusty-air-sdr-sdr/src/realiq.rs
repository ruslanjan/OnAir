// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Real samples with the signal around a quarter of the rate (an IF at fs/4)
//! to complex samples at half the rate: shift by +fs/4, half-band low-pass,
//! keep every second sample. The same method as libairspy's IQ converter:
//! after the shift the even samples carry only I and the odd ones only Q,
//! so the I path is a symmetric FIR with the even taps and the Q path is a
//! delay with the centre tap.

use rusty_air_sdr_core::Complex32;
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

/// A real input at `fs` to complex baseband around `fc` at `fs / decim`
/// (port of `native_realddc.h`, used for the RX888 ADC):
/// `y[m] = exp(-j w m D) * sum_k (h[k] exp(-j w k)) x[mD + k]`, so one
/// decimating FIR with complex taps and one rotation per output sample.
/// `h` is a Kaiser low-pass (beta 7.5), 16 taps per output sample. A sine at
/// full scale comes out as a complex tone of the same amplitude.
#[derive(Debug, Clone)]
pub struct RealDdc {
    d: usize,
    h: Vec<f64>,
    gr: Vec<f32>,
    gi: Vec<f32>,
    input: Vec<f32>,
    ph: (f64, f64),
    step: (f64, f64),
    w: f64,
    mix_gain: f32,
}

impl Default for RealDdc {
    fn default() -> Self {
        let mut d = RealDdc {
            d: 1,
            h: vec![1.0],
            gr: Vec::new(),
            gi: Vec::new(),
            input: Vec::new(),
            ph: (1.0, 0.0),
            step: (1.0, 0.0),
            w: 0.0,
            mix_gain: 2.0,
        };
        d.tune(1.0, 0.0, 1.0);
        d
    }
}

fn bessel_i0(x: f64) -> f64 {
    let (mut sum, mut term) = (1.0, 1.0);
    for k in 1..64 {
        let t = x / (2.0 * k as f64);
        term *= t * t;
        sum += term;
        if term < 1e-17 * sum {
            break;
        }
    }
    sum
}

fn polar(angle: f64) -> (f64, f64) {
    (angle.cos(), angle.sin())
}

fn cmul(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    (a.0 * b.0 - a.1 * b.1, a.0 * b.1 + a.1 * b.0)
}

impl RealDdc {
    pub fn decim(&self) -> usize {
        self.d
    }

    /// Makes the filter for decimation `decim` (1 = a plain mixer).
    pub fn design(&mut self, decim: usize) {
        self.d = decim.max(1);
        self.input.clear();
        self.ph = (1.0, 0.0);
        if self.d == 1 {
            self.h = vec![1.0];
            return;
        }
        let n = 16 * self.d;
        let (beta, cut, mid) = (7.5, 0.5 / self.d as f64, (n - 1) as f64 / 2.0);
        let i0b = bessel_i0(beta);
        self.h = (0..n)
            .map(|k| {
                let t = k as f64 - mid;
                let r = t / (mid + 0.5);
                let sinc = if t.abs() < 1e-9 {
                    2.0 * cut
                } else {
                    (2.0 * std::f64::consts::PI * cut * t).sin() / (std::f64::consts::PI * t)
                };
                sinc * bessel_i0(beta * (1.0 - r * r).max(0.0).sqrt()) / i0b
            })
            .collect();
        let sum: f64 = self.h.iter().sum();
        self.h.iter_mut().for_each(|v| *v /= sum);
    }

    /// Centres the output on `fc` (Hz at the input rate `fs`); `gain` scales
    /// the input (1/32768 for 16-bit integers).
    pub fn tune(&mut self, fs: f64, fc: f64, gain: f64) {
        let tau = 2.0 * std::f64::consts::PI;
        let w = tau * fc / fs;
        self.gr = self
            .h
            .iter()
            .enumerate()
            .map(|(k, h)| (2.0 * gain * h * (w * k as f64 % tau).cos()) as f32)
            .collect();
        self.gi = self
            .h
            .iter()
            .enumerate()
            .map(|(k, h)| (-2.0 * gain * h * (w * k as f64 % tau).sin()) as f32)
            .collect();
        self.step = polar(-(w * self.d as f64 % tau));
        self.mix_gain = (2.0 * gain) as f32;
        self.w = w;
    }

    /// 16-bit converter samples; `derand`: the converter's randomiser is on
    /// (LSB set: every other bit is inverted), undone here.
    pub fn process_s16(&mut self, x: &[i16], derand: bool, out: &mut Vec<Complex32>) {
        let de = |v: i16| if derand && v & 1 != 0 { v ^ -2 } else { v };
        if self.d == 1 {
            let g = self.mix_gain;
            for &v in x {
                let s = g * f32::from(de(v));
                out.push(Complex32::new(s * self.ph.0 as f32, s * self.ph.1 as f32));
                self.ph = cmul(self.ph, self.step);
            }
            let m = (self.ph.0 * self.ph.0 + self.ph.1 * self.ph.1).sqrt();
            self.ph = (self.ph.0 / m, self.ph.1 / m);
            return;
        }
        self.input.extend(x.iter().map(|&v| f32::from(de(v))));
        self.filter(out);
    }

    /// Float samples (full scale 1 when `tune` got gain 1).
    pub fn process(&mut self, x: &[f32], out: &mut Vec<Complex32>) {
        if self.d == 1 {
            let g = self.mix_gain;
            for &v in x {
                out.push(Complex32::new(
                    g * v * self.ph.0 as f32,
                    g * v * self.ph.1 as f32,
                ));
                self.ph = cmul(self.ph, self.step);
            }
            return;
        }
        self.input.extend_from_slice(x);
        self.filter(out);
    }

    fn filter(&mut self, out: &mut Vec<Complex32>) {
        let n = self.h.len();
        if self.input.len() < n {
            return;
        }
        let m = (self.input.len() - n) / self.d + 1;
        let mut ph = self.ph;
        for i in 0..m {
            let x = &self.input[i * self.d..i * self.d + n];
            let (mut yr, mut yi) = (0f32, 0f32);
            for ((&v, &a), &b) in x.iter().zip(&self.gr).zip(&self.gi) {
                yr += v * a;
                yi += v * b;
            }
            let (yr, yi) = (f64::from(yr), f64::from(yi));
            out.push(Complex32::new(
                (yr * ph.0 - yi * ph.1) as f32,
                (yr * ph.1 + yi * ph.0) as f32,
            ));
            ph = cmul(ph, self.step);
        }
        let a = (ph.0 * ph.0 + ph.1 * ph.1).sqrt();
        self.ph = (ph.0 / a, ph.1 / a);
        self.input.drain(..m * self.d);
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

    #[test]
    fn real_ddc_moves_a_tone() {
        // fs 1000, fc 200, a tone at 230 -> +30 at fs/8
        let fs = 1000.0;
        let mut d = RealDdc::default();
        d.design(8);
        d.tune(fs, 200.0, 1.0);
        let x: Vec<f32> = (0..16000)
            .map(|n| (2.0 * std::f64::consts::PI * 230.0 * n as f64 / fs).cos() as f32)
            .collect();
        let mut out = Vec::new();
        d.process(&x, &mut out);
        assert!(out.len() > 1900);
        let tail = &out[out.len() - 500..];
        let amp = tail.iter().map(|c| c.norm()).sum::<f32>() / 500.0;
        assert!((amp - 1.0).abs() < 0.02, "amp {amp}");
        // phase step per output sample = 2 pi 30 / 125
        let step = (tail[1] * tail[0].conj()).arg();
        assert!((step - (2.0 * std::f32::consts::PI * 30.0 / 125.0)).abs() < 0.01);
        // an image at 170 (-30) is the same; at 400 it is filtered away
        let x: Vec<f32> = (0..16000)
            .map(|n| (2.0 * std::f64::consts::PI * 400.0 * n as f64 / fs).cos() as f32)
            .collect();
        out.clear();
        d.process(&x, &mut out);
        let amp = out[out.len() - 500..].iter().map(|c| c.norm()).sum::<f32>() / 500.0;
        assert!(amp < 1e-3, "stop band {amp}");
        // decimation 1: a mixer, the randomiser undone
        let mut d = RealDdc::default();
        d.design(1);
        d.tune(fs, 0.0, 1.0 / 32768.0);
        out.clear();
        d.process_s16(&[16384, 16384 ^ -2 | 1], true, &mut out);
        assert!((out[0].re - 1.0).abs() < 1e-6);
        assert!((out[1].re - 1.0).abs() < 1e-3, "{:?}", out[1]);
    }
}
