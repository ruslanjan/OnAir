// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DTMB receiver front end: the square-root raised cosine matched filter and the conversion from the radio's sample rate to the
//! symbol rate in one polyphase filter whose sampling instants can be moved and whose spacing can be trimmed (timing recovery).

use crate::defs::srrc_pulse;
use rusty_air_sdr_core::Complex32;

const SPAN: f64 = 20.0; // symbols on each side of the pulse
const BETA: f64 = 5.0; // Kaiser window of the truncated pulse
const PHASES: usize = 512;
const ONE: f64 = 4_294_967_296.0; // positions are 32.32 fixed point, in input samples

fn bessel_i0(x: f64) -> f64 {
    let mut sum = 1.0;
    let mut term = 1.0;
    let h = x / 2.0;
    for k in 1..50 {
        term *= (h / k as f64) * (h / k as f64);
        sum += term;
        if term < 1e-12 * sum {
            break;
        }
    }
    sum
}

/// Sum of (re + j im)[k] h[k] with eight partial sums (so that the compiler can vectorise it).
#[inline]
pub fn dot_ri(re: &[f32], im: &[f32], h: &[f32]) -> (f32, f32) {
    let n = h.len().min(re.len()).min(im.len());
    let mut ar = [0f32; 8];
    let mut ai = [0f32; 8];
    let full = n / 8 * 8;
    for ((r, m), w) in re[..full]
        .chunks_exact(8)
        .zip(im[..full].chunks_exact(8))
        .zip(h[..full].chunks_exact(8))
    {
        for k in 0..8 {
            ar[k] += r[k] * w[k];
            ai[k] += m[k] * w[k];
        }
    }
    let mut sr: f32 = ar.iter().sum();
    let mut si: f32 = ai.iter().sum();
    for k in full..n {
        sr += re[k] * h[k];
        si += im[k] * h[k];
    }
    (sr, si)
}

#[derive(Default)]
pub struct SrrcResampler {
    in_rate: f64,
    ratio: f64,
    spacing: f64,
    pos: i64,
    step: i64,
    half: usize,
    taps: usize,
    bank: Vec<f32>,
    re: Vec<f32>,
    im: Vec<f32>,
    dc_re: f64,
    dc_im: f64,
    dc_count: u64,
}

/// Input samples kept after use, so that the receiver can take symbols again at other instants.
pub const HISTORY: i64 = 32768;

impl SrrcResampler {
    /// False when the input rate is too low (the roll-off of 0.05 has to fit).
    pub fn configure(&mut self, in_rate: f64, sym_rate: f64) -> bool {
        if !(in_rate.is_finite() && sym_rate > 0.0)
            || in_rate < sym_rate * 1.0516
            || in_rate > sym_rate * 20.0
        {
            self.taps = 0;
            return false;
        }
        self.in_rate = in_rate;
        self.ratio = in_rate / sym_rate;
        self.half = (SPAN * self.ratio).ceil() as usize;
        self.taps = 2 * self.half;
        self.bank = vec![0.0; (PHASES + 1) * self.taps];
        let i0b = bessel_i0(BETA);
        for p in 0..=PHASES {
            let f = p as f64 / PHASES as f64;
            for k in 0..self.taps {
                let d = (k as f64 - self.half as f64 + 1.0) - f;
                let t = d / self.ratio;
                let u = t / SPAN;
                let w = if u.abs() < 1.0 {
                    bessel_i0(BETA * (1.0 - u * u).sqrt()) / i0b
                } else {
                    0.0
                };
                self.bank[p * self.taps + k] = (srrc_pulse(t) * w / self.ratio) as f32;
            }
        }
        self.reset();
        true
    }

    pub fn reset(&mut self) {
        let n = self.half + 2;
        self.re = vec![0.0; n];
        self.im = vec![0.0; n];
        self.pos = (n as f64 * ONE) as i64;
        self.spacing = 0.0;
        self.step = (self.ratio * ONE).round() as i64;
        self.dc_re = 0.0;
        self.dc_im = 0.0;
        self.dc_count = 0;
    }

    pub fn ratio(&self) -> f64 {
        self.ratio
    }

    pub fn spacing(&self) -> f64 {
        self.spacing
    }

    /// Output spacing = one symbol * (1 + s).
    pub fn set_spacing(&mut self, s: f64) {
        let s = if s.is_finite() { s } else { 0.0 };
        self.step = (self.ratio * (1.0 + s) * ONE).round() as i64;
        self.spacing = s;
    }

    /// Moves the following sampling instants by `symbols` symbol periods (positive: later), never before the oldest stored input.
    pub fn shift(&mut self, symbols: f64) {
        if !symbols.is_finite() {
            return;
        }
        self.pos += (symbols * self.ratio * ONE).round() as i64;
        let lo = (self.half as i64) << 32;
        if self.pos < lo {
            self.pos = lo;
        }
    }

    /// Stores radio samples (with the DC offset removed).
    pub fn push(&mut self, x: &[Complex32]) {
        if x.is_empty() || self.taps == 0 {
            return;
        }
        let n = x.len();
        let (mut sr, mut si) = (0.0f64, 0.0f64);
        for v in x {
            sr += v.re as f64;
            si += v.im as f64;
        }
        let alpha = (n as f64 / (self.in_rate * 0.025))
            .max(n as f64 / (self.dc_count as f64 + n as f64))
            .min(1.0);
        self.dc_re += alpha * (sr / n as f64 - self.dc_re);
        self.dc_im += alpha * (si / n as f64 - self.dc_im);
        self.dc_count += n as u64;
        let (dr, di) = (self.dc_re as f32, self.dc_im as f32);
        self.re.extend(x.iter().map(|v| v.re - dr));
        self.im.extend(x.iter().map(|v| v.im - di));
    }

    /// Symbol-rate samples that `pull` could deliver now.
    pub fn available(&self) -> usize {
        if self.taps == 0 || self.step <= 0 {
            return 0;
        }
        let last = (self.re.len() as i64 - self.taps as i64 + self.half as i64 - 1) << 32;
        if last < self.pos {
            return 0;
        }
        ((last - self.pos) / self.step) as usize + 1
    }

    /// Appends up to `max_out` symbol-rate samples to `out`; returns how many.
    pub fn pull(&mut self, out: &mut Vec<Complex32>, max_out: usize) -> usize {
        if self.taps == 0 {
            return 0;
        }
        let n = self.available().min(max_out);
        let taps = self.taps;
        out.reserve(n);
        for _ in 0..n {
            let mut i0 = self.pos >> 32;
            let mut ph = (((self.pos & 0xFFFF_FFFF) + (1 << 22)) >> 23) as usize;
            if ph >= PHASES {
                ph = 0;
                i0 += 1;
            }
            let base = (i0 - (self.half as i64 - 1)).max(0) as usize;
            let h = &self.bank[ph * taps..(ph + 1) * taps];
            let (mut vr, mut vi) = (0f32, 0f32);
            if base + taps <= self.re.len() {
                (vr, vi) = dot_ri(&self.re[base..base + taps], &self.im[base..base + taps], h);
            }
            out.push(Complex32::new(vr, vi));
            self.pos += self.step;
        }
        let keep_from = (self.pos >> 32) - (self.half as i64 - 1) - 1 - HISTORY;
        if keep_from > 16384 && keep_from as usize > self.re.len() / 2 {
            let d = keep_from as usize;
            self.re.drain(..d);
            self.im.drain(..d);
            self.pos -= (d as i64) << 32;
        }
        n
    }
}
