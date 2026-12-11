// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Small helpers shared by the modes of this crate: a deterministic noise source, input clean-up, filter design and
//! a looping test-signal generator.

use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use rusty_air_sdr_dsp::ComplexFir;
use rusty_air_sdr_dsp::fir::lowpass_taps;
use std::f64::consts::PI;

/// Deterministic Gaussian noise (xorshift64* and Box-Muller), for the generators and the tests.
#[derive(Clone)]
pub struct Noise {
    s: u64,
    spare: Option<f64>,
}

impl Noise {
    pub fn new(seed: u64) -> Noise {
        Noise {
            s: seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1,
            spare: None,
        }
    }
    pub fn next_u64(&mut self) -> u64 {
        self.s ^= self.s >> 12;
        self.s ^= self.s << 25;
        self.s ^= self.s >> 27;
        self.s.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    /// Uniform in (0, 1).
    pub fn uniform(&mut self) -> f64 {
        ((self.next_u64() >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }
    pub fn gauss(&mut self) -> f64 {
        if let Some(v) = self.spare.take() {
            return v;
        }
        let u1 = self.uniform();
        let u2 = self.uniform();
        let r = (-2.0 * u1.ln()).sqrt();
        let a = 2.0 * PI * u2;
        self.spare = Some(r * a.sin());
        r * a.cos()
    }
    /// Add complex noise of total variance `var` per sample.
    pub fn add(&mut self, out: &mut [Complex32], var: f64) {
        if var.is_nan() || var <= 0.0 {
            return;
        }
        let s = (var / 2.0).sqrt();
        for x in out.iter_mut() {
            x.re += (s * self.gauss()) as f32;
            x.im += (s * self.gauss()) as f32;
        }
    }
    /// Add noise for an SNR (dB) against a signal of power `sig`.
    pub fn add_snr(&mut self, out: &mut [Complex32], snr_db: f64, sig: f64) {
        self.add(out, sig / 10f64.powf(snr_db / 10.0));
    }
}

/// A finite, not absurdly large copy of a sample (NaN and infinity become 0).
#[inline]
pub fn clean(x: Complex32) -> Complex32 {
    if x.re.is_finite() && x.im.is_finite() && x.re.abs() < 1e12 && x.im.abs() < 1e12 {
        x
    } else {
        Complex32::new(0.0, 0.0)
    }
}

/// A low-pass for complex samples at `fs`: flat to `pass`, down from `stop` (Hz).
pub fn lowpass(fs: f64, pass: f64, stop: f64) -> ComplexFir {
    let stop = stop.min(fs * 0.5).max(pass + fs * 1e-3);
    let cut = (0.5 * (pass + stop) / fs) as f32;
    let tw = ((stop - pass) / fs) as f32;
    ComplexFir::new(lowpass_taps(cut, tw))
}

/// Mix a block by `hz` (in place), from phase `ph` (radians, updated).
pub fn mix(x: &mut [Complex32], hz: f64, fs: f64, ph: &mut f64) {
    let d = 2.0 * PI * hz / fs;
    for v in x.iter_mut() {
        *v *= Complex32::new(ph.cos() as f32, ph.sin() as f32);
        *ph += d;
        if *ph > PI {
            *ph -= 2.0 * PI;
        } else if *ph < -PI {
            *ph += 2.0 * PI;
        }
    }
}

/// dB of a power, floored.
#[inline]
pub fn db(p: f64) -> f32 {
    (10.0 * p.max(1e-14).log10()) as f32
}

/// A test-signal generator that plays a precomputed scene in a loop with a little noise on top.
pub struct LoopGen {
    id: ModeId,
    buf: Vec<Complex32>,
    pos: usize,
    noise: Noise,
    var: f64,
}

impl LoopGen {
    pub fn new(id: ModeId, buf: Vec<Complex32>, noise_var: f64) -> LoopGen {
        let buf = if buf.is_empty() {
            vec![Complex32::default(); 1]
        } else {
            buf
        };
        LoopGen {
            id,
            buf,
            pos: 0,
            noise: Noise::new(0x5EED),
            var: noise_var,
        }
    }
}

impl Generator for LoopGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            *o = self.buf[self.pos];
            self.pos += 1;
            if self.pos == self.buf.len() {
                self.pos = 0;
            }
        }
        self.noise.add(out, self.var);
    }
}

/// Feed `iq` to `f` in pieces of at most `n` samples.
/// Bytes from hex text (pairs that are not hex are skipped).
pub fn unhex(s: &str) -> Vec<u8> {
    let b = s.as_bytes();
    (0..b.len() / 2)
        .filter_map(|i| {
            std::str::from_utf8(&b[2 * i..2 * i + 2])
                .ok()
                .and_then(|t| u8::from_str_radix(t, 16).ok())
        })
        .collect()
}

/// Upper-case hex text of bytes.
pub fn hex(d: &[u8]) -> String {
    use std::fmt::Write;
    let mut s = String::with_capacity(d.len() * 2);
    for b in d {
        let _ = write!(s, "{b:02X}");
    }
    s
}

#[cfg(test)]
pub fn chunks<F: FnMut(&[Complex32])>(iq: &[Complex32], n: usize, mut f: F) {
    for c in iq.chunks(n.max(1)) {
        f(c);
    }
}
