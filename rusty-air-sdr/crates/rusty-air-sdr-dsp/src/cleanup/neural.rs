// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Neural voice noise remover (port of the C++ `neural_nr.cpp`): RNNoise
//! through the `nnnoiseless` crate (BSD-3-Clause, a Rust port of Xiph's
//! RNNoise with its model).
//!
//! The audio (any rate that divides 48 kHz: 8, 12, 16, 24 or 48 kHz) goes up
//! to 48 kHz (zero-stuffing and a Kaiser low-pass), into frames of 480
//! samples for RNNoise, then down to its own rate again. A FIFO that starts
//! with one frame of zeros gives one sample out for each sample in. The dry
//! sound has the same delay, so the strength (0 = dry, 1 = cleaned) blends
//! two aligned signals. `process` never allocates. Off: the samples are not
//! touched.

use nnnoiseless::DenoiseState;

/// RNNoise frame: 10 ms at 48 kHz.
const FRAME: usize = 480;
/// Half-width of the resampling filter in samples of the audio rate.
const HALF_WIDTH: usize = 8;
/// FIFO length (a power of two).
const FIFO: usize = 4096;

/// Modified Bessel function I0 (power series).
fn bessel_i0(x: f64) -> f64 {
    let (mut sum, mut term) = (1.0, 1.0);
    let q = x * x / 4.0;
    for k in 1..60 {
        term *= q / (k * k) as f64;
        sum += term;
        if term < 1e-12 * sum {
            break;
        }
    }
    sum
}

#[derive(Clone)]
pub(crate) struct NeuralNr {
    l: usize,
    m: usize,
    t: usize,
    d: usize,
    p: usize,
    st: Box<DenoiseState<'static>>,
    /// Low-pass, unity gain at DC, `t` taps.
    h: Vec<f32>,
    /// Input history at the audio rate, written twice (a window never wraps).
    xh: Vec<f32>,
    xpos: usize,
    /// 48 kHz history of the decimator, written twice.
    dh: Vec<f32>,
    dpos: usize,
    dphase: usize,
    fb: Vec<f32>,
    fo: Vec<f32>,
    fi: usize,
    fifo: Vec<f32>,
    rd: usize,
    wr: usize,
    /// The dry path, `d` samples of delay.
    dly: Vec<f32>,
    dly_pos: usize,
    s_prev: f32,
    was_on: bool,
    vad: f32,
}

impl std::fmt::Debug for NeuralNr {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("NeuralNr")
            .field("rate_factor", &self.l)
            .field("latency", &self.d)
            .field("vad", &self.vad)
            .finish()
    }
}

impl NeuralNr {
    /// True when 48 kHz is a whole multiple (1..=6) of `rate`.
    pub(crate) fn rate_supported(rate: u32) -> bool {
        (8000..=48000).contains(&rate) && 48000 % rate == 0
    }

    /// None when the rate is not supported (the stage then does nothing).
    pub(crate) fn new(rate: u32) -> Option<NeuralNr> {
        if !Self::rate_supported(rate) {
            return None;
        }
        let l = (48000 / rate) as usize;
        let m = if l == 1 { 0 } else { HALF_WIDTH };
        let t = 2 * m * l + 1;
        let p = FRAME / l;
        // the filters + the zeros the FIFO starts with + RNNoise's own delay (479 samples at 48 kHz)
        let d = 2 * m + p + (FRAME - 1 + l / 2) / l;
        let mut h = Vec::new();
        if l > 1 {
            let fc = 0.45 / l as f64;
            let beta = 8.0;
            let c = (t - 1) as f64 * 0.5;
            let i0b = bessel_i0(beta);
            let taps: Vec<f64> = (0..t)
                .map(|k| {
                    let x = k as f64 - c;
                    let r = x / c;
                    let sinc = if x == 0.0 {
                        2.0 * fc
                    } else {
                        (2.0 * std::f64::consts::PI * fc * x).sin() / (std::f64::consts::PI * x)
                    };
                    sinc * bessel_i0(beta * (1.0 - r * r).max(0.0).sqrt()) / i0b
                })
                .collect();
            let sum: f64 = taps.iter().sum();
            h = taps.iter().map(|v| (v / sum) as f32).collect();
        }
        let mut n = NeuralNr {
            l,
            m,
            t,
            d,
            p,
            st: DenoiseState::new(),
            h,
            xh: vec![0.0; 2 * (2 * m + 1)],
            xpos: 0,
            dh: vec![0.0; 2 * t],
            dpos: 0,
            dphase: 0,
            fb: vec![0.0; FRAME],
            fo: vec![0.0; FRAME],
            fi: 0,
            fifo: vec![0.0; FIFO],
            rd: 0,
            wr: 0,
            dly: vec![0.0; d],
            dly_pos: 0,
            s_prev: 1.0,
            was_on: false,
            vad: 0.0,
        };
        n.clear();
        Some(n)
    }

    /// Samples the output lags the input while on.
    pub(crate) fn latency(&self) -> usize {
        self.d
    }

    /// Speech probability of the last frame, 0..1.
    pub(crate) fn vad(&self) -> f32 {
        self.vad
    }

    fn clear(&mut self) {
        self.xh.fill(0.0);
        self.dh.fill(0.0);
        self.dly.fill(0.0);
        self.fb.fill(0.0);
        self.xpos = 0;
        self.dpos = 0;
        self.dphase = 0;
        self.fi = 0;
        self.dly_pos = 0;
        self.rd = 0;
        self.wr = 0;
        for _ in 0..self.p {
            self.fifo[self.wr & (FIFO - 1)] = 0.0;
            self.wr = self.wr.wrapping_add(1);
        }
    }

    /// Forget the sound held (the stage starts again).
    pub(crate) fn reset(&mut self) {
        self.clear();
        self.was_on = false;
    }

    /// One 48 kHz sample in; a sample at the audio rate out every `l`-th.
    fn push_down(&mut self, v: f32) -> Option<f32> {
        if self.l == 1 {
            return Some(v);
        }
        let t = self.t;
        self.dh[self.dpos] = v;
        self.dh[self.dpos + t] = v;
        self.dpos += 1;
        if self.dpos >= t {
            self.dpos = 0;
        }
        let pick = self.dphase == 0;
        self.dphase += 1;
        if self.dphase >= self.l {
            self.dphase = 0;
        }
        if !pick {
            return None;
        }
        let w = &self.dh[self.dpos..self.dpos + t];
        Some(self.h.iter().zip(w).map(|(a, b)| a * b).sum())
    }

    fn frame(&mut self) {
        self.vad = self.st.process_frame(&mut self.fo, &self.fb);
        for i in 0..FRAME {
            let v = self.fo[i] * (1.0 / 32768.0);
            if let Some(y) = self.push_down(v) {
                self.fifo[self.wr & (FIFO - 1)] = y;
                self.wr = self.wr.wrapping_add(1);
            }
        }
    }

    /// In place, full scale +-1. `on` false: untouched. `strength` 0..1.
    pub(crate) fn process(&mut self, x: &mut [f32], on: bool, strength: f32) {
        if !on {
            self.was_on = false;
            return;
        }
        let s1 = if strength.is_finite() {
            strength.clamp(0.0, 1.0)
        } else {
            1.0
        };
        if !self.was_on {
            self.clear();
            self.s_prev = s1;
            self.was_on = true;
        }
        if x.is_empty() {
            return;
        }
        let ds = (s1 - self.s_prev) / x.len() as f32;
        let mut s = self.s_prev;
        let (l, nx) = (self.l, 2 * self.m + 1);
        for v in x.iter_mut() {
            let input = if v.is_finite() { *v } else { 0.0 };
            if l == 1 {
                self.fb[self.fi] = input * 32768.0;
                self.fi += 1;
            } else {
                self.xh[self.xpos] = input;
                self.xh[self.xpos + nx] = input;
                self.xpos += 1;
                if self.xpos >= nx {
                    self.xpos = 0;
                }
                for p in 0..l {
                    let mut a = 0.0;
                    for k in 0..nx {
                        let ti = p + k * l;
                        if ti >= self.t {
                            break;
                        }
                        // the newest input is xh[xpos + nx - 1]
                        a += self.h[ti] * self.xh[self.xpos + nx - 1 - k];
                    }
                    self.fb[self.fi] = a * l as f32 * 32768.0;
                    self.fi += 1;
                }
            }
            if self.fi >= FRAME {
                self.fi = 0;
                self.frame();
            }
            let mut wet = 0.0;
            if self.wr != self.rd {
                wet = self.fifo[self.rd & (FIFO - 1)];
                self.rd = self.rd.wrapping_add(1);
            }
            let dry = self.dly[self.dly_pos];
            self.dly[self.dly_pos] = input;
            self.dly_pos += 1;
            if self.dly_pos >= self.d {
                self.dly_pos = 0;
            }
            s += ds;
            *v = (dry + s * (wet - dry)).clamp(-1.0, 1.0);
        }
        self.s_prev = s1;
    }
}
