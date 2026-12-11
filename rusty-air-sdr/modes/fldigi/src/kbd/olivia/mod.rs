// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Olivia and Contestia: the modem of Pawel Jalocha as fldigi uses it (src/include/jalocha/pj_mfsk.h, GPL), after
//! core/src/hfdig/hfdig_kbd_olivia.cpp.
//!   symbol    2^n tones two FFT bins of Ns points apart, a Hann shaped symbol of Ns samples every Ns / 2
//!   block     n characters of 7 bits (Olivia, 64 symbols) or 6 bits (Contestia, 32), Walsh-Hadamard coded, scrambled,
//!             rotated into the n bit planes of the Gray coded tone numbers
//!   receiver  an FFT per two slices, a decoder for each slice and each of 2 * margin + 1 frequency offsets; the time phase and
//!             offset with the strongest integrated signal win, and the block decoded four blocks ago there is the output.

use super::dsp::{binary_code, fht, gray_code, ifht};
use super::{Engine, EngineOut, FS, Family, KbdConfig, Modulator, TextFilter, TextSrc};
use crate::common::FftC;
use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;

const SCR_OLIVIA: u64 = 0xE257_E6D0_2915_74EC;
const SCR_CONTESTIA: u64 = 0xEDB8_8320;

fn log2i(mut x: usize) -> usize {
    let mut y = 0;
    while x > 1 {
        x >>= 1;
        y += 1;
    }
    y
}

#[derive(Clone, Copy)]
struct Params {
    contestia: bool,
    tones: usize,
    bw: usize,
    bits: usize,
    sym_len: usize,
    sep: usize,
    spb: usize,
    first_carrier: usize,
}

impl Params {
    fn new(c: &KbdConfig, centre: f64) -> Self {
        let contestia = c.family == Family::Contestia;
        let mut tones = 2;
        while tones < c.tones && tones < 256 {
            tones *= 2;
        }
        let bits = log2i(tones);
        let b = c.bandwidth.clamp(125, 2000);
        let bw = 125 << log2i(b / 125);
        let sym_len = 1usize << (bits + 7).saturating_sub(log2i(bw / 125)).max(5);
        let bpc = if contestia { 6 } else { 7 };
        let fc_off = if contestia {
            bw as f64 / 2.0
        } else {
            bw as f64 * (1.0 - 0.5 / tones as f64) / 2.0
        };
        let mult = (centre - fc_off) / 500.0;
        let fc = ((sym_len / 16) as f64 * mult) as i64 + 1;
        Params {
            contestia,
            tones,
            bw,
            bits,
            sym_len,
            sep: sym_len / 2,
            spb: 1 << (bpc - 1),
            first_carrier: fc.max(1) as usize,
        }
    }
    fn shift_code(&self) -> (usize, u64) {
        if self.contestia {
            (5, SCR_CONTESTIA)
        } else {
            (13, SCR_OLIVIA)
        }
    }
}

fn contestia_code(mut ch: u32) -> u32 {
    if (b'a' as u32..=b'z' as u32).contains(&ch) {
        ch -= 32;
    }
    match ch {
        32 => 59,
        13 => 60,
        10 | 0 => 0,
        33..=90 => ch - 32,
        8 => 61,
        _ => b'?' as u32 - 32,
    }
}

pub struct OliviaMod {
    p: Params,
    cos_t: Vec<f32>,
    tap: Vec<f32>,
    blk: Vec<u8>,
    sym: usize,
    tp: usize,
    wrap: usize,
    phase: i64,
    first: bool,
    rnd: u32,
}

impl OliviaMod {
    pub fn new(c: &KbdConfig, centre: f64) -> Self {
        let p = Params::new(c, centre);
        OliviaMod {
            cos_t: (0..p.sym_len)
                .map(|i| (2.0 * PI * i as f64 / p.sym_len as f64).cos() as f32)
                .collect(),
            tap: vec![0.0; p.sym_len],
            blk: vec![0; p.spb],
            sym: 0,
            tp: 0,
            wrap: p.sym_len - 1,
            phase: 0,
            first: true,
            rnd: 12345,
            p,
        }
    }
    fn encode_block(&mut self, input: &[u32; 8]) {
        let p = self.p;
        self.blk.iter_mut().for_each(|v| *v = 0);
        let (nshift, code) = p.shift_code();
        let mut buf = vec![0i32; p.spb];
        for (fb, &inp) in input.iter().enumerate().take(p.bits) {
            let ch = if p.contestia {
                contestia_code(inp) as usize
            } else {
                inp as usize & ((p.spb << 1) - 1)
            };
            buf.iter_mut().for_each(|v| *v = 0);
            if ch < p.spb {
                buf[ch] = 1;
            } else {
                buf[ch - p.spb] = -1;
            }
            ifht(&mut buf);
            let mut cb = (fb * nshift) & (p.spb - 1);
            for v in buf.iter_mut() {
                if (code >> cb) & 1 != 0 {
                    *v = -*v;
                }
                cb = (cb + 1) & (p.spb - 1);
            }
            let mut rot = 0;
            for (t, &v) in buf.iter().enumerate() {
                if v < 0 {
                    let mut bit = fb + rot;
                    if bit >= p.bits {
                        bit -= p.bits;
                    }
                    self.blk[t] |= 1 << bit;
                }
                rot += 1;
                if rot >= p.bits {
                    rot -= p.bits;
                }
            }
        }
    }
    fn send(&mut self, sym: u32) {
        let p = self.p;
        let sym = gray_code(sym);
        let freq = (p.first_carrier + 2 * sym as usize) as i64;
        let wrap = self.wrap as i64;
        let ts = p.sep as i64 / 2 - p.sym_len as i64 / 2;
        self.phase = (self.phase + freq * ts) & wrap;
        let mut ph = self.phase;
        let mut tp = self.tp;
        for t in 0..p.sym_len {
            self.tap[tp] += self.cos_t[(ph & wrap) as usize] * (1.0 - self.cos_t[t]);
            ph = (ph + freq) & wrap;
            tp = (tp + 1) & self.wrap;
        }
        let ts = p.sep as i64 / 2 + p.sym_len as i64 / 2;
        self.phase = (self.phase + freq * ts) & wrap;
        let mut diff = p.sym_len as i64 / 4;
        self.rnd = self.rnd.wrapping_mul(1_103_515_245).wrapping_add(12345);
        if (self.rnd >> 16) & 1 != 0 {
            diff = -diff;
        }
        self.phase = (self.phase + diff) & wrap;
    }
}

impl Modulator for OliviaMod {
    fn next(&mut self, out: &mut Vec<f32>, src: &mut TextSrc) {
        if self.sym == 0 {
            let mut inp = [0u32; 8];
            for (i, v) in inp.iter_mut().enumerate().take(self.p.bits) {
                *v = if self.first && i == 0 {
                    0
                } else {
                    src.next_char()
                };
            }
            self.first = false;
            self.encode_block(&inp);
        }
        self.send(self.blk[self.sym] as u32);
        self.sym += 1;
        if self.sym >= self.p.spb {
            self.sym = 0;
        }
        for _ in 0..self.p.sep {
            out.push(self.tap[self.tp] * 0.5);
            self.tap[self.tp] = 0.0;
            self.tp = (self.tp + 1) & self.wrap;
        }
    }
}

const INTEG: usize = 4;
/// fldigi: 3.0; the C++ measured 3.5 over 300 s of noise per mode (3.0 locks on noise and prints characters).
const THR: f32 = 3.5;

pub struct OliviaEngine {
    cfg: KbdConfig,
    p: Params,
    st: EngineOut,
    inb: Vec<f32>,
    tap: Vec<f32>,
    tap_ptr: usize,
    shape: Vec<f32>,
    buf: Vec<Complex32>,
    fft: FftC,
    en: [Vec<f32>; 2],
    margin: usize,
    width: usize,
    noff: usize,
    nphases: usize,
    dec_in: Vec<f32>,
    dec_ptr: Vec<usize>,
    pipe: Vec<u64>,
    pipe_ptr: Vec<usize>,
    sig: Vec<f32>,
    noi: Vec<f32>,
    phase: usize,
    best_sig: f32,
    best_phase: usize,
    best_off: usize,
    snr: f32,
    fht_buf: Vec<f32>,
    tf: TextFilter,
}

mod engine;
