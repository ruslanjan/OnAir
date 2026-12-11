// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Test signals of known modulation, rate, offset and SNR for the workbench.
//! Port of core/src/wb/wb_gen.cpp, with 16-QAM added and the SNR defined in
//! the signal's own band (Es / N0) instead of over the whole sample rate.

use super::Kind;
use crate::common::{Rng, rrc_taps};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

#[derive(Clone, Debug)]
pub struct GenSpec {
    pub kind: Kind,
    pub rate: f64,
    pub baud: f64,
    pub nbits: usize,
    /// Carrier offset from the centre, Hz.
    pub offset_hz: f64,
    /// Es / N0 in dB for digital kinds (signal power over the noise in a band
    /// of one symbol rate); for AM / FM over a 10 kHz band. 200: no noise.
    pub snr_db: f64,
    /// FSK deviation (0: 2-FSK 0.6 baud, 4-FSK 0.75 baud outer / 3, MSK baud / 4); FM peak deviation.
    pub dev_hz: f64,
    pub rolloff: f64,
    pub differential: bool,
    pub tone_hz: f64,
    pub depth: f64,
    pub gauss: f64,
    /// Symbol clock error, parts per million (the symbols come this much faster).
    pub clock_ppm: f64,
    pub seed: u64,
    pub lead_s: f64,
    pub tail_s: f64,
}

impl Default for GenSpec {
    fn default() -> Self {
        GenSpec {
            kind: Kind::Fsk2,
            rate: 48_000.0,
            baud: 1200.0,
            nbits: 2000,
            offset_hz: 0.0,
            snr_db: 40.0,
            dev_hz: 0.0,
            rolloff: 0.35,
            differential: false,
            tone_hz: 1000.0,
            depth: 0.8,
            gauss: 0.5,
            clock_ppm: 0.0,
            seed: 1,
            lead_s: 0.0,
            tail_s: 0.0,
        }
    }
}

pub struct GenResult {
    pub x: Vec<Complex32>,
    pub bits: Vec<u8>,
    pub rate: f64,
    pub signal_start: usize,
    pub signal_end: usize,
}

/// Bits per symbol of a kind.
pub fn bits_per_symbol(k: Kind) -> usize {
    match k {
        Kind::Qpsk | Kind::Fsk4 => 2,
        Kind::Psk8 => 3,
        Kind::Qam16 => 4,
        _ => 1,
    }
}

/// 16-QAM levels per axis from two Gray-coded bits: 00 -3, 01 -1, 11 +1, 10 +3.
pub fn qam_level(b1: u8, b0: u8) -> f32 {
    match (b1, b0) {
        (0, 0) => -3.0,
        (0, 1) => -1.0,
        (1, 1) => 1.0,
        _ => 3.0,
    }
}

pub fn generate(g: &GenSpec) -> GenResult {
    let rate = if g.rate.is_finite() && g.rate > 0.0 {
        g.rate
    } else {
        48_000.0
    };
    let baud = if g.baud.is_finite() && g.baud > 0.0 {
        g.baud
    } else {
        1200.0
    };
    let sps = rate / baud / (1.0 + g.clock_ppm * 1e-6);
    let mut rng = Rng::new(g.seed);
    let bps = bits_per_symbol(g.kind);
    let nb = (g.nbits.min(1 << 22) / bps) * bps;
    let bits: Vec<u8> = (0..nb).map(|_| (rng.next_u64() >> 40) as u8 & 1).collect();
    let nsym = nb / bps;
    let n = (nsym as f64 * sps).ceil() as usize + 1;
    let sym_at = |i: usize| ((i as f64 / sps) as usize).min(nsym.saturating_sub(1));
    let w0 = 2.0 * PI / rate;
    let mut x: Vec<Complex32> = match g.kind {
        Kind::Fsk2 | Kind::Fsk4 | Kind::Msk | Kind::Gmsk if nsym > 0 => {
            let mut lev: Vec<f32> = (0..n)
                .map(|i| {
                    let s = sym_at(i);
                    if g.kind == Kind::Fsk4 {
                        let (b1, b0) = (bits[2 * s], bits[2 * s + 1]);
                        // 01 +3, 00 +1, 10 -1, 11 -3
                        (match (b1, b0) {
                            (0, 1) => 3.0,
                            (0, 0) => 1.0,
                            (1, 0) => -1.0,
                            _ => -3.0,
                        }) / 3.0
                    } else if bits[s] == 1 {
                        1.0
                    } else {
                        -1.0
                    }
                })
                .collect();
            let dev = if g.dev_hz > 0.0 {
                g.dev_hz
            } else {
                match g.kind {
                    Kind::Msk | Kind::Gmsk => baud / 4.0,
                    Kind::Fsk4 => 0.75 * baud,
                    _ => 0.6 * baud,
                }
            };
            if g.kind == Kind::Gmsk {
                let sigma = (2f64.ln()).sqrt() / (2.0 * PI * g.gauss.max(0.1)) * sps;
                let hl = (3.0 * sigma) as i64 + 1;
                let gt: Vec<f64> = (-hl..=hl)
                    .map(|i| (-0.5 * (i * i) as f64 / (sigma * sigma)).exp())
                    .collect();
                let s: f64 = gt.iter().sum();
                let f: Vec<f32> = (0..n as i64)
                    .map(|i| {
                        let a: f64 = (-hl..=hl)
                            .map(|k| {
                                gt[(k + hl) as usize]
                                    * lev[(i + k).clamp(0, n as i64 - 1) as usize] as f64
                            })
                            .sum();
                        (a / s) as f32
                    })
                    .collect();
                lev = f;
            }
            let mut ph = 0.0f64;
            lev.iter()
                .map(|&l| {
                    let v = Complex32::new(ph.cos() as f32, ph.sin() as f32);
                    ph = (ph + w0 * dev * l as f64) % (2.0 * PI);
                    v
                })
                .collect()
        }
        Kind::Ask if nsym > 0 => {
            let a: Vec<f32> = (0..n)
                .map(|i| if bits[sym_at(i)] == 1 { 1.0 } else { 0.05 })
                .collect();
            let l = ((sps / 4.0) as usize).max(1);
            // a moving average over a quarter symbol (soft edges)
            let mut acc = 0f32;
            (0..n)
                .map(|i| {
                    acc += a[i];
                    if i >= l {
                        acc -= a[i - l];
                    }
                    Complex32::new(acc / l.min(i + 1) as f32, 0.0)
                })
                .collect()
        }
        Kind::Bpsk | Kind::Qpsk | Kind::Psk8 | Kind::Qam16 if nsym > 0 => {
            let m = match g.kind {
                Kind::Bpsk => 2,
                Kind::Qpsk => 4,
                Kind::Psk8 => 8,
                _ => 16,
            };
            let mut prev = 0usize;
            let sy: Vec<Complex32> = (0..nsym)
                .map(|s| {
                    let b = &bits[s * bps..(s + 1) * bps];
                    if m == 16 {
                        return Complex32::new(qam_level(b[0], b[1]), qam_level(b[2], b[3]));
                    }
                    let v = b.iter().fold(0usize, |a, &x| a << 1 | x as usize);
                    let mut idx = match m {
                        2 => 1 - v,
                        4 => [0, 3, 1, 2][v],
                        _ => {
                            let mut sec = 0;
                            let mut t = v;
                            while t > 0 {
                                sec ^= t;
                                t >>= 1;
                            }
                            sec
                        }
                    };
                    if g.differential {
                        idx = (prev + idx) % m;
                        prev = idx;
                    }
                    let ph = match m {
                        2 => idx as f64 * PI,
                        4 => idx as f64 * PI / 2.0 + PI / 4.0,
                        _ => idx as f64 * PI / 4.0,
                    };
                    Complex32::new(ph.cos() as f32, ph.sin() as f32)
                })
                .collect();
            let h = rrc_taps(g.rolloff.max(0.05), sps, 12);
            let t = h.len();
            let mut x = vec![Complex32::default(); n + t];
            for (s, v) in sy.iter().enumerate() {
                let pos = (s as f64 * sps).round() as usize;
                for k in 0..t {
                    if pos + k < x.len() {
                        x[pos + k] += v * h[k];
                    }
                }
            }
            x.drain(..t / 2);
            x.truncate(n);
            x
        }
        Kind::Am => (0..n)
            .map(|i| {
                let t = i as f64 / rate;
                Complex32::new(
                    (0.5 * (1.0 + g.depth * (2.0 * PI * g.tone_hz * t).cos())) as f32,
                    0.0,
                )
            })
            .collect(),
        Kind::Fm => {
            let dev = if g.dev_hz > 0.0 { g.dev_hz } else { 3000.0 };
            let mut ph = 0.0f64;
            (0..n)
                .map(|i| {
                    let v = Complex32::new(ph.cos() as f32, ph.sin() as f32);
                    ph = (ph + w0 * dev * (2.0 * PI * g.tone_hz * i as f64 / rate).cos())
                        % (2.0 * PI);
                    v
                })
                .collect()
        }
        _ => vec![Complex32::default(); n],
    };
    // power 0.5 (what is actually sent)
    let pw = x.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / x.len().max(1) as f64;
    let sc = (0.5 / pw.max(1e-12)).sqrt() as f32;
    for (i, v) in x.iter_mut().enumerate() {
        let ph = (w0 * g.offset_hz * i as f64) % (2.0 * PI);
        *v = *v * sc * Complex32::new(ph.cos() as f32, ph.sin() as f32);
    }
    let lead = (g.lead_s.clamp(0.0, 10.0) * rate) as usize;
    let tail = (g.tail_s.clamp(0.0, 10.0) * rate) as usize;
    let mut all = vec![Complex32::default(); lead + x.len() + tail];
    all[lead..lead + x.len()].copy_from_slice(&x);
    let ref_bw = match g.kind {
        Kind::Am | Kind::Fm => 10e3,
        _ => baud,
    };
    if g.snr_db < 200.0 {
        let np = 0.5 / 10f64.powf(g.snr_db / 10.0) * rate / ref_bw;
        let mut nr = Rng::new(g.seed.wrapping_mul(7919).wrapping_add(13));
        for v in all.iter_mut() {
            *v += nr.cnoise(np);
        }
    }
    GenResult {
        signal_start: lead,
        signal_end: lead + x.len(),
        x: all,
        bits,
        rate,
    }
}

/// The streaming test signal of the mode: one second of a modulation, looped.
pub struct WbGen {
    x: Vec<Complex32>,
    pos: usize,
}

impl WbGen {
    pub fn new(spec: GenSpec) -> WbGen {
        let nbits = (spec.baud * bits_per_symbol(spec.kind) as f64).clamp(64.0, 4e6) as usize;
        let r = generate(&GenSpec { nbits, ..spec });
        WbGen { x: r.x, pos: 0 }
    }
}

impl Generator for WbGen {
    fn mode(&self) -> ModeId {
        super::ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        if self.x.is_empty() {
            out.fill(Complex32::default());
            return;
        }
        for o in out.iter_mut() {
            *o = self.x[self.pos];
            self.pos = (self.pos + 1) % self.x.len();
        }
    }
}
