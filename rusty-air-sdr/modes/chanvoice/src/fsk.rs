// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Shared pieces of the digital receivers and generators (2FSK / 4FSK / GMSK seen through an FM discriminator): the
//! frequency modulator of the test signals, the FM front end (channel filter, discriminator, symbol filter), a ring of the
//! filtered discriminator output, the frame sync correlator and the level fit. Adapted from the DMR crate's helpers, with any
//! symbol rate (a fractional number of samples per symbol is read by interpolation).

use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_dsp::Fir;
use rusty_air_sdr_dsp::fir::lowpass_taps;
use std::collections::VecDeque;
use std::f64::consts::PI;

/// Raised cosine taps (peak 1), `sps` samples per symbol, `span` symbols each side.
pub fn rc_taps(sps: f64, span: usize, alpha: f64) -> Vec<f32> {
    let half = (span as f64 * sps).round() as i64;
    (-half..=half)
        .map(|i| {
            let t = i as f64 / sps;
            let sinc = if t.abs() < 1e-9 {
                1.0
            } else {
                (PI * t).sin() / (PI * t)
            };
            let d = 1.0 - 4.0 * alpha * alpha * t * t;
            let c = if d.abs() < 1e-9 {
                PI / 4.0
            } else {
                (PI * alpha * t).cos() / d
            };
            (sinc * c) as f32
        })
        .collect()
}

/// Gaussian frequency pulse of GMSK (BT), normalised so that a run of equal symbols gives level 1.
pub fn gauss_taps(sps: f64, bt: f64) -> Vec<f32> {
    let half = (2.0 * sps).round() as i64;
    let sigma = (2f64.ln()).sqrt() / (2.0 * PI * bt);
    // a rectangle of one symbol convolved with a Gaussian of `sigma` symbols
    let g: Vec<f64> = (-half..=half)
        .map(|i| {
            let t = i as f64 / sps;
            let e = |x: f64| libm_erf(x / (2f64.sqrt() * sigma));
            0.5 * (e(t + 0.5) - e(t - 0.5))
        })
        .collect();
    g.iter().map(|&v| v as f32).collect()
}

/// erf (Abramowitz and Stegun 7.1.26, |error| < 1.5e-7).
fn libm_erf(x: f64) -> f64 {
    let s = x.signum();
    let x = x.abs();
    let t = 1.0 / (1.0 + 0.327_591_1 * x);
    let y = 1.0
        - (((((1.061_405_429 * t - 1.453_152_027) * t) + 1.421_413_741) * t - 0.284_496_736) * t
            + 0.254_829_592)
            * t
            * (-x * x).exp();
    s * y
}

/// Frequency modulator: symbol levels in (or `None` for no carrier), complex samples out, with a clock error and a carrier
/// offset. The frequency pulse is `shape` (taps at `sps` samples per symbol, sps rounded to whole samples).
pub struct FskMod {
    shape: Vec<f32>,
    sps: f64,
    unit_hz: f32,
    rate: f64,
    fq: VecDeque<f32>,
    acc: Vec<f32>,
    on: Vec<bool>,
    /// Fractional sample position of the next symbol.
    sym_pos: f64,
    pos: f64,
    phase: f64,
    step: f64,
    off_hz: f64,
    amp: f32,
}

impl FskMod {
    pub fn new(rate: f64, sps: f64, shape: Vec<f32>, unit_hz: f32, amp: f32) -> FskMod {
        FskMod {
            shape,
            sps,
            unit_hz,
            rate,
            fq: VecDeque::new(),
            acc: Vec::new(),
            on: Vec::new(),
            sym_pos: 0.0,
            pos: 0.0,
            phase: 0.0,
            step: 1.0,
            off_hz: 0.0,
            amp,
        }
    }
    pub fn set_errors(&mut self, ppm: f64, off_hz: f64) {
        self.step = 1.0 + ppm * 1e-6;
        self.off_hz = off_hz;
    }
    pub fn queued(&self) -> usize {
        self.fq.len().saturating_sub(self.pos as usize)
    }
    /// Queue symbols (levels such as +-1, +-3; `None` = silence).
    pub fn push(&mut self, syms: &[Option<f32>]) {
        let half = self.shape.len() / 2;
        let start = self.sym_pos;
        let end = start + syms.len() as f64 * self.sps;
        let n = end.floor() as usize - start.floor() as usize;
        let need = n + 2 * half + 2;
        if self.acc.len() < need {
            self.acc.resize(need, 0.0);
        }
        if self.on.len() < need {
            self.on.resize(need, false);
        }
        let base = start.floor();
        for (k, s) in syms.iter().enumerate() {
            let c = start + k as f64 * self.sps - base;
            let c0 = c.round() as usize;
            for j in 0..(self.sps.ceil() as usize) {
                if let Some(o) = self.on.get_mut(half + c0 + j) {
                    *o = s.is_some() || *o;
                }
            }
            if let Some(v) = s {
                for (j, &h) in self.shape.iter().enumerate() {
                    if let Some(a) = self.acc.get_mut(c0 + j) {
                        *a += v * self.unit_hz * h;
                    }
                }
            }
        }
        for i in 0..n {
            self.fq
                .push_back(if self.on[i] { self.acc[i] } else { f32::NAN });
        }
        self.on.drain(..n);
        self.acc.drain(..n);
        self.sym_pos = end - (base + n as f64);
    }
    /// Read samples; returns how many were written (fewer when the queue runs dry).
    pub fn read(&mut self, out: &mut [Complex32]) -> usize {
        let mut done = 0;
        for o in out.iter_mut() {
            if (self.pos as usize) + 2 >= self.fq.len() {
                break;
            }
            let k = self.pos as usize;
            let fr = (self.pos - k as f64) as f32;
            let (a, b) = (self.fq[k], self.fq[k + 1]);
            if a.is_nan() || b.is_nan() {
                *o = Complex32::new(0.0, 0.0);
            } else {
                let f = f64::from(a + (b - a) * fr) + self.off_hz;
                self.phase = (self.phase + 2.0 * PI * f / self.rate) % (2.0 * PI);
                *o = Complex32::new(
                    self.amp * self.phase.cos() as f32,
                    self.amp * self.phase.sin() as f32,
                );
            }
            self.pos += self.step;
            done += 1;
            let drop = self.pos as usize;
            if drop > 4096 {
                self.fq.drain(..drop);
                self.pos -= drop as f64;
            }
        }
        done
    }
}

/// Complex in, the discriminator output (Hz) through a symbol filter out; measures the channel power.
pub struct FmFront {
    rate: f32,
    chan: Fir<Complex32>,
    sym: Fir<f32>,
    prev: Complex32,
    pow_acc: f64,
    pow_n: u64,
    pub clip: f32,
}

impl FmFront {
    /// `chan_hz`: channel filter cut-off; `sym_hz`: symbol filter cut-off.
    pub fn new(rate: f64, chan_hz: f64, sym_hz: f64, clip: f32) -> FmFront {
        let r = rate as f32;
        let sym = if sym_hz > 0.0 {
            lowpass_taps(sym_hz as f32 / r, (sym_hz as f32 / r * 0.8).max(0.004))
        } else {
            vec![1.0]
        };
        FmFront {
            rate: r,
            chan: Fir::new(lowpass_taps(
                chan_hz as f32 / r,
                (chan_hz as f32 / r * 0.5).max(0.01),
            )),
            sym: Fir::new(sym),
            prev: Complex32::new(1.0, 0.0),
            pow_acc: 0.0,
            pow_n: 0,
            clip,
        }
    }
    pub fn reset(&mut self) {
        self.chan.reset();
        self.sym.reset();
        self.prev = Complex32::new(1.0, 0.0);
        self.pow_acc = 0.0;
        self.pow_n = 0;
    }
    pub fn push(&mut self, x: Complex32) -> f32 {
        let x = crate::common::clean(x);
        let y = self.chan.process_sample(x);
        self.pow_acc += f64::from(y.norm_sqr());
        self.pow_n += 1;
        let p = y * self.prev.conj();
        self.prev = y;
        let d = if p.norm_sqr() > 0.0 && p.re.is_finite() && p.im.is_finite() {
            p.im.atan2(p.re) * (self.rate / (2.0 * std::f32::consts::PI))
        } else {
            0.0
        };
        self.sym.process_sample(d.clamp(-self.clip, self.clip))
    }
    /// Delay of the symbol filter (samples).
    pub fn delay(&self) -> f64 {
        f64::from(self.sym.delay())
    }
    /// Mean channel power since the last call (dBFS).
    pub fn take_level_db(&mut self) -> Option<f32> {
        if self.pow_n == 0 {
            return None;
        }
        let p = self.pow_acc / self.pow_n as f64;
        self.pow_acc = 0.0;
        self.pow_n = 0;
        Some((10.0 * p.max(1e-20).log10()) as f32)
    }
}

/// Ring of filtered discriminator output with an absolute counter.
pub struct Ring {
    buf: Vec<f32>,
    mask: usize,
    pub n: u64,
}

impl Ring {
    pub fn new(bits: u32) -> Ring {
        let len = 1usize << bits;
        Ring {
            buf: vec![0.0; len],
            mask: len - 1,
            n: 0,
        }
    }
    pub fn push(&mut self, y: f32) {
        let i = self.n as usize & self.mask;
        self.buf[i] = y;
        self.n += 1;
    }
    pub fn clear(&mut self) {
        self.buf.iter_mut().for_each(|v| *v = 0.0);
        self.n = 0;
    }
    pub fn at(&self, i: i64) -> f32 {
        if i < 0 || i as u64 >= self.n || self.n - i as u64 > self.buf.len() as u64 {
            return 0.0;
        }
        self.buf[i as usize & self.mask]
    }
    /// Cubic interpolation at a fractional position.
    pub fn interp(&self, pos: f64) -> f32 {
        if !pos.is_finite() {
            return 0.0;
        }
        let i = pos.floor() as i64;
        let t = (pos - i as f64) as f32;
        let (a, b, c, d) = (self.at(i - 1), self.at(i), self.at(i + 1), self.at(i + 2));
        b + 0.5 * t * (c - a + t * (2.0 * a - 5.0 * b + 4.0 * c - d + t * (3.0 * (b - c) + d - a)))
    }
}

/// Received value = `a` * level + `b`.
#[derive(Clone, Copy, Debug)]
pub struct Cal {
    pub a: f32,
    pub b: f32,
}

impl Cal {
    pub fn level(&self, y: f32) -> f32 {
        if self.a.abs() < 1e-6 {
            0.0
        } else {
            (y - self.b) / self.a
        }
    }
}

/// Nearest 4FSK level.
pub fn hard4(v: f32) -> i32 {
    if v >= 2.0 {
        3
    } else if v >= 0.0 {
        1
    } else if v >= -2.0 {
        -1
    } else {
        -3
    }
}

mod sync;
pub use sync::*;

/// Bits (one per byte, MSB first) to a number.
pub fn bits_u32(b: &[u8]) -> u32 {
    b.iter().fold(0u32, |a, &x| (a << 1) | u32::from(x & 1))
}

/// Writes `v` as `n` bits MSB first.
pub fn put_bits(out: &mut Vec<u8>, v: u64, n: usize) {
    for i in (0..n).rev() {
        out.push(((v >> i) & 1) as u8);
    }
}

mod track;
pub use track::*;

/// Least-squares fit of values against decided levels.
pub fn fit_levels(v: &[f32], lv: &[f32]) -> Cal {
    let n = v.len().min(lv.len()) as f32;
    let (mut sy, mut st, mut stt, mut sty) = (0f32, 0f32, 0f32, 0f32);
    for (y, t) in v.iter().zip(lv) {
        sy += y;
        st += t;
        stt += t * t;
        sty += t * y;
    }
    let den = n * stt - st * st;
    let a = if den.abs() > 1e-9 {
        (n * sty - st * sy) / den
    } else {
        0.0
    };
    Cal {
        a,
        b: (sy - a * st) / n.max(1.0),
    }
}
