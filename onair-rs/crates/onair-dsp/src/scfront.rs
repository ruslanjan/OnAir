// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Single-carrier receiver front end: input samples -> symbols. Mixer with DC removal, half-band decimators,
//! polyphase resampler to two samples per symbol, and a polyphase root raised cosine matched filter driven by a
//! Gardner timing loop. Port of `core/src/dvbs/dvbs_dsp.cpp` and `dvbs_front.cpp`. DVB-S/S2 (`modes/dvbs`) and the
//! TDM part of DVB-SH (`modes/dvbsh`) use it.

// Kept as in the mode crates this file comes from: one counter for several arrays, and `!(a < b)` that also
// takes NaN.
#![allow(clippy::needless_range_loop, clippy::neg_cmp_op_on_partial_ord)]

use onair_core::Complex32;
use std::f64::consts::PI;

fn bessel_i0(x: f64) -> f64 {
    let mut s = 1.0;
    let mut t = 1.0;
    for k in 1..60 {
        t *= (x / (2.0 * k as f64)).powi(2);
        s += t;
        if t < 1e-12 * s {
            break;
        }
    }
    s
}

fn kaiser(x: f64, beta: f64) -> f64 {
    if x.abs() >= 1.0 {
        return 0.0;
    }
    bessel_i0(beta * (1.0 - x * x).sqrt()) / bessel_i0(beta)
}

fn sinc(x: f64) -> f64 {
    if x.abs() < 1e-12 {
        1.0
    } else {
        (PI * x).sin() / (PI * x)
    }
}

/// Root raised cosine impulse response at `t` symbol periods, unit energy per symbol period.
pub fn rrc_at(t: f64, a: f64) -> f64 {
    if t.abs() < 1e-9 {
        return 1.0 - a + 4.0 * a / PI;
    }
    if a > 0.0 && ((4.0 * a * t).abs() - 1.0).abs() < 1e-7 {
        return a / 2f64.sqrt()
            * ((1.0 + 2.0 / PI) * (PI / (4.0 * a)).sin()
                + (1.0 - 2.0 / PI) * (PI / (4.0 * a)).cos());
    }
    let num = (PI * t * (1.0 - a)).sin() + 4.0 * a * t * (PI * t * (1.0 + a)).cos();
    let den = PI * t * (1.0 - (4.0 * a * t).powi(2));
    num / den
}

/// Multiplies by exp(-j 2 pi f n / fs) and removes the mean.
#[derive(Clone, Debug)]
pub struct MixDc {
    step: f64,
    phase: f64,
    dc: Complex32,
    dc_init: bool,
}

impl MixDc {
    pub fn new(fs: f64, freq: f64) -> Self {
        MixDc {
            step: 2.0 * PI * freq / fs,
            phase: 0.0,
            dc: Complex32::new(0.0, 0.0),
            dc_init: false,
        }
    }

    pub fn reset(&mut self) {
        self.phase = 0.0;
        self.dc = Complex32::new(0.0, 0.0);
        self.dc_init = false;
    }

    pub fn process(&mut self, x: &[Complex32], out: &mut Vec<Complex32>) {
        if x.is_empty() {
            return;
        }
        if !self.dc_init {
            let s: Complex32 = x.iter().sum();
            self.dc = s / x.len() as f32;
            self.dc_init = true;
        }
        let mu = 64.0 / 131072.0f32;
        out.reserve(x.len());
        for blk in x.chunks(64) {
            let rot0 = Complex32::from_polar(1.0, -(self.phase as f32));
            let st = Complex32::from_polar(1.0, -(self.step as f32));
            let mut r = rot0;
            let mut s = Complex32::new(0.0, 0.0);
            for &v in blk {
                s += v;
                out.push((v - self.dc) * r);
                r *= st;
            }
            self.dc += (s / blk.len() as f32 - self.dc) * mu;
            self.phase = (self.phase + blk.len() as f64 * self.step) % (2.0 * PI);
        }
    }
}

/// Complex dot product of interleaved data `a` (re, im, re, im, ...) with coefficients `h` stored twice each (h0, h0,
/// h1, h1, ...): the lanes vectorise.
#[inline]
pub fn cdot(h: &[f32], a: &[f32]) -> (f32, f32) {
    let n = h.len().min(a.len());
    let (h, a) = (&h[..n], &a[..n]);
    let mut acc = [0f32; 16];
    let hc = h.chunks_exact(16);
    let ac = a.chunks_exact(16);
    let (hr, ar) = (hc.remainder(), ac.remainder());
    for (x, y) in hc.zip(ac) {
        for j in 0..16 {
            acc[j] += x[j] * y[j];
        }
    }
    let (mut re, mut im) = (0f32, 0f32);
    for j in (0..16).step_by(2) {
        re += acc[j];
        im += acc[j + 1];
    }
    for k in (0..hr.len() / 2).map(|k| 2 * k) {
        re += hr[k] * ar[k];
        im += hr[k + 1] * ar[k + 1];
    }
    (re, im)
}

fn push_interleaved(buf: &mut Vec<f32>, x: &[Complex32]) {
    buf.reserve(2 * x.len());
    for v in x {
        buf.push(v.re);
        buf.push(v.im);
    }
}

const HB_J: usize = 8;

/// Decimation by two with a half-band FIR.
#[derive(Clone, Debug)]
pub struct Halfband {
    h: [f32; HB_J],
    centre: f32,
    hist: Vec<Complex32>,
    phase: usize,
}

impl Default for Halfband {
    fn default() -> Self {
        Self::new()
    }
}

impl Halfband {
    pub fn new() -> Self {
        let beta = 7.0;
        let half = 2.0 * HB_J as f64;
        let mut h = [0f32; HB_J];
        let mut sum = 0.5;
        let mut hv = [0f64; HB_J];
        for j in 0..HB_J {
            let off = (2 * j + 1) as f64;
            let v = 0.5 * sinc(off / 2.0) * kaiser(off / (half + 1.0), beta);
            hv[j] = v;
            sum += 2.0 * v;
        }
        for j in 0..HB_J {
            h[j] = (hv[j] / sum) as f32;
        }
        let mut s = Halfband {
            h,
            centre: (0.5 / sum) as f32,
            hist: Vec::new(),
            phase: 0,
        };
        s.reset();
        s
    }

    pub fn reset(&mut self) {
        self.hist.clear();
        self.hist.resize(2 * HB_J - 1, Complex32::new(0.0, 0.0));
        self.phase = 2 * HB_J - 1;
    }

    pub fn process(&mut self, input: &[Complex32], out: &mut Vec<Complex32>) {
        self.hist.extend_from_slice(input);
        let reach = 2 * HB_J - 1;
        let sz = self.hist.len();
        if sz <= self.phase + reach {
            return;
        }
        let outs = (sz - 1 - reach - self.phase) / 2 + 1;
        let x = &self.hist;
        for m in 0..outs {
            let c = self.phase + 2 * m;
            let mut s = x[c] * self.centre;
            for j in 0..HB_J {
                let o = 2 * j + 1;
                s += (x[c - o] + x[c + o]) * self.h[j];
            }
            out.push(s);
        }
        self.phase += 2 * outs;
        let drop = self.phase - reach;
        self.hist.drain(..drop);
        self.phase -= drop;
    }
}

/// Polyphase windowed-sinc resampler, ratio = input samples per output sample (may change slowly).
#[derive(Clone, Debug)]
pub struct PolyResampler {
    ratio: f64,
    taps: usize,
    phases: usize,
    /// Coefficients twice each, phase major.
    bank: Vec<f32>,
    /// Interleaved re, im.
    hist: Vec<f32>,
    pos: f64,
}

impl PolyResampler {
    pub fn new(ratio: f64) -> Self {
        let ratio = if ratio.is_finite() && ratio > 0.01 {
            ratio
        } else {
            1.0
        };
        let fc = 0.5 * (1.0f64 / ratio).min(1.0);
        let n = (8.0 * ratio.max(1.5)).ceil() as usize;
        let n = (n.div_ceil(8) * 8).clamp(16, 64);
        let phases = 512;
        let mut bank = vec![0f32; 2 * phases * n];
        for p in 0..phases {
            let mut t = vec![0f64; n];
            let mut sum = 0.0;
            for i in 0..n {
                let tau = p as f64 / phases as f64 + (n as f64 / 2.0 - 1.0 - i as f64);
                t[i] = 2.0 * fc * sinc(2.0 * fc * tau) * kaiser(tau / (n as f64 / 2.0), 7.0);
                sum += t[i];
            }
            for i in 0..n {
                bank[2 * (p * n + i)] = (t[i] / sum) as f32;
                bank[2 * (p * n + i) + 1] = (t[i] / sum) as f32;
            }
        }
        let mut r = PolyResampler {
            ratio,
            taps: n,
            phases,
            bank,
            hist: Vec::new(),
            pos: 0.0,
        };
        r.reset();
        r
    }

    pub fn set_ratio(&mut self, r: f64) {
        if r.is_finite() && r > 0.01 {
            self.ratio = r;
        }
    }

    pub fn reset(&mut self) {
        self.hist.clear();
        self.hist.resize(self.taps, 0.0);
        self.pos = (self.taps / 2 - 1) as f64;
    }

    pub fn process(&mut self, input: &[Complex32], out: &mut Vec<Complex32>) {
        push_interleaved(&mut self.hist, input);
        let n = self.taps;
        let half = n / 2;
        let len = self.hist.len() / 2;
        loop {
            let i0 = self.pos.floor();
            let fr = self.pos - i0;
            let mut ii = i0 as usize;
            let mut p = (fr * self.phases as f64 + 0.5) as usize;
            if p >= self.phases {
                p = 0;
                ii += 1;
            }
            if ii + half >= len {
                break;
            }
            let h = &self.bank[2 * p * n..2 * (p + 1) * n];
            let a = &self.hist[2 * (ii + 1 - half)..2 * (ii + 1 + half)];
            let (sr, si) = cdot(h, a);
            out.push(Complex32::new(sr, si));
            self.pos += self.ratio;
        }
        let drop = (self.pos.floor() as isize - half as isize + 1).max(0) as usize;
        let drop = drop.min(len);
        if drop > 0 {
            self.hist.drain(..2 * drop);
            self.pos -= drop as f64;
        }
    }
}

/// Root raised cosine matched filter at two samples per symbol with a bank of fractional delays, driven by a Gardner
/// timing loop. Output: one matched filter output per symbol, unit mean power.
#[derive(Clone, Debug)]
pub struct SymbolTimer {
    m: usize,
    phases: usize,
    /// Coefficients twice each, phase major.
    bank: Vec<f32>,
    /// Interleaved re, im.
    buf: Vec<f32>,
    t: f64,
    integ: f64,
    kp: f64,
    ki: f64,
    kd: f64,
    prev: Complex32,
    have_prev: bool,
    power: f32,
    inv_pow: f32,
    gain: f32,
    corr: f64,
    err_ms: f32,
    count: u64,
}

/// Front end configuration.
#[derive(Clone, Copy, Debug)]
pub struct FrontConfig {
    pub fs: f64,
    pub symbol_rate: f64,
    pub center_hz: f64,
    pub roll_off: f64,
}

/// Input samples at any rate -> matched filter output at one sample per symbol.
#[derive(Clone, Debug)]
pub struct Front {
    c: FrontConfig,
    fs1: f64,
    mix: MixDc,
    hb: Vec<Halfband>,
    rs: PolyResampler,
    /// The rate is already two samples per symbol: the timing loop's interpolator does all the work.
    bypass: bool,
    timer: SymbolTimer,
    a: Vec<Complex32>,
    b: Vec<Complex32>,
}

impl Front {
    pub fn new(c: FrontConfig) -> Self {
        let mut k = 0;
        while c.fs / (1u64 << (k + 1)) as f64 >= 3.0 * c.symbol_rate && k < 8 {
            k += 1;
        }
        let fs1 = c.fs / (1u64 << k) as f64;
        let hs = if c.roll_off >= 0.30 {
            6
        } else if c.roll_off >= 0.20 {
            8
        } else if c.roll_off >= 0.10 {
            10
        } else {
            12
        };
        // within 0.2 % of two samples per symbol the timing loop takes up the difference
        let bypass = (fs1 / (2.0 * c.symbol_rate) - 1.0).abs() < 2e-3;
        let mut c = c;
        if bypass {
            c.symbol_rate = fs1 / 2.0;
        }
        Front {
            c,
            fs1,
            mix: MixDc::new(c.fs, c.center_hz),
            hb: (0..k).map(|_| Halfband::new()).collect(),
            rs: PolyResampler::new(fs1 / (2.0 * c.symbol_rate)),
            bypass,
            timer: SymbolTimer::new(c.roll_off, hs),
            a: Vec::new(),
            b: Vec::new(),
        }
    }

    pub fn config(&self) -> &FrontConfig {
        &self.c
    }
    pub fn timer(&mut self) -> &mut SymbolTimer {
        &mut self.timer
    }
    pub fn timer_ref(&self) -> &SymbolTimer {
        &self.timer
    }

    /// The symbol rate the timing loop follows.
    pub fn symbol_rate_now(&self) -> f64 {
        self.c.symbol_rate * (1.0 + self.timer.rate_offset())
    }

    /// Folds the loop's rate offset into the resampler.
    pub fn recentre(&mut self) {
        if self.bypass {
            // the loop keeps the offset
            return;
        }
        let off = self.timer.rate_offset();
        self.c.symbol_rate *= 1.0 + off;
        self.rs.set_ratio(self.fs1 / (2.0 * self.c.symbol_rate));
        self.timer.shift_integrator(off);
    }

    pub fn process(&mut self, x: &[Complex32], out: &mut Vec<Complex32>) {
        for chunk in x.chunks(4096) {
            self.a.clear();
            self.mix.process(chunk, &mut self.a);
            for h in self.hb.iter_mut() {
                self.b.clear();
                h.process(&self.a, &mut self.b);
                std::mem::swap(&mut self.a, &mut self.b);
            }
            if self.bypass {
                self.timer.process(&self.a, out);
            } else {
                self.b.clear();
                self.rs.process(&self.a, &mut self.b);
                self.timer.process(&self.b, out);
            }
        }
    }
}

mod symbol_timer;
