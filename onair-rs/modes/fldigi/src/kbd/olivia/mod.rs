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
use onair_core::Complex32;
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

impl OliviaEngine {
    pub fn new(c: &KbdConfig) -> Self {
        let p = Params::new(c, c.centre_hz);
        let mut e = OliviaEngine {
            cfg: *c,
            p,
            st: EngineOut::default(),
            inb: Vec::new(),
            tap: Vec::new(),
            tap_ptr: 0,
            shape: Vec::new(),
            buf: Vec::new(),
            fft: FftC::new(p.sym_len),
            en: [Vec::new(), Vec::new()],
            margin: 8,
            width: 0,
            noff: 17,
            nphases: 0,
            dec_in: Vec::new(),
            dec_ptr: Vec::new(),
            pipe: Vec::new(),
            pipe_ptr: Vec::new(),
            sig: Vec::new(),
            noi: Vec::new(),
            phase: 0,
            best_sig: 0.0,
            best_phase: 0,
            best_off: 0,
            snr: 0.0,
            fht_buf: Vec::new(),
            tf: TextFilter::default(),
        };
        e.build(c.centre_hz);
        e
    }

    fn build(&mut self, centre: f64) {
        self.cfg.centre_hz = centre;
        let p = Params::new(&self.cfg, centre);
        self.p = p;
        let n = p.sym_len;
        self.inb.clear();
        if self.fft.len() != n {
            self.fft = FftC::new(n);
        }
        self.tap = vec![0.0; n];
        self.tap_ptr = 0;
        self.shape = (0..n)
            .map(|t| ((1.0 - (2.0 * PI * t as f64 / n as f64).cos()) / n as f64) as f32)
            .collect();
        self.buf = vec![Complex32::default(); n];
        self.margin = 8.min(p.first_carrier);
        self.width = p.tones * 2 - 1 + 2 * self.margin;
        self.noff = 2 * self.margin + 1;
        self.en = [vec![0.0; self.width], vec![0.0; self.width]];
        self.nphases = 2 * p.spb;
        self.dec_in = vec![0.0; 2 * self.noff * p.spb * p.bits];
        self.dec_ptr = vec![0; 2 * self.noff];
        self.pipe = vec![0; self.nphases * INTEG * self.noff];
        self.pipe_ptr = vec![0; self.nphases];
        self.sig = vec![0.0; self.nphases * self.noff];
        self.noi = vec![0.0; self.nphases * self.noff];
        self.phase = 0;
        self.best_sig = 0.0;
        self.best_phase = 0;
        self.best_off = 0;
        self.snr = 0.0;
        self.fht_buf = vec![0.0; p.spb];
        self.st.locked = false;
        self.st.snr_db = 0.0;
        self.st.offset_hz = 0.0;
        self.tf = TextFilter::default();
    }

    fn symbol(&mut self) {
        let p = self.p;
        let n = p.sym_len;
        let q = n / 4;
        let wrap = n - 1;
        let mut ip = 0;
        for _ in 0..q {
            self.tap[self.tap_ptr] = self.inb[ip];
            ip += 1;
            self.tap_ptr = (self.tap_ptr + 1) & wrap;
        }
        for t in 0..n {
            self.buf[t] = Complex32::new(self.tap[self.tap_ptr] * self.shape[t], 0.0);
            self.tap_ptr = (self.tap_ptr + 1) & wrap;
        }
        for _ in 0..q {
            self.tap[self.tap_ptr] = self.inb[ip];
            ip += 1;
            self.tap_ptr = (self.tap_ptr + 1) & wrap;
        }
        for t in 0..n {
            self.buf[t].im = self.tap[self.tap_ptr] * self.shape[t];
            self.tap_ptr = (self.tap_ptr + 1) & wrap;
        }
        self.fft.forward(&mut self.buf);
        for i in 0..self.width {
            let k = p.first_carrier as i64 - self.margin as i64 + i as i64;
            if k <= 0 || k >= n as i64 / 2 {
                self.en[0][i] = 0.0;
                self.en[1][i] = 0.0;
                continue;
            }
            let a = self.buf[k as usize];
            let b = self.buf[n - k as usize].conj();
            let x0 = (a + b) * 0.5;
            let x1 = (a - b) * Complex32::new(0.0, -0.5);
            let (e0, e1) = (x0.norm_sqr(), x1.norm_sqr());
            self.en[0][i] = if e0.is_finite() { e0 } else { 0.0 };
            self.en[1][i] = if e1.is_finite() { e1 } else { 0.0 };
        }
        let (bits, spb, noff) = (p.bits, p.spb, self.noff);
        for sl in 0..2 {
            let ph = self.phase;
            let mut best_slice_off = 0;
            let mut best_slice_sig = 0.0f32;
            let pp = self.pipe_ptr[ph];
            for off in 0..noff {
                let di = sl * noff + off;
                let mut symb = [0.0f32; 8];
                self.soft_decode(&mut symb, sl, off);
                let base = di * spb * bits;
                let ptr = self.dec_ptr[di];
                self.dec_in[base + ptr..base + ptr + bits].copy_from_slice(&symb[..bits]);
                let mut np = ptr + bits;
                if np >= spb * bits {
                    np -= spb * bits;
                }
                self.dec_ptr[di] = np;
                let (packed, signal, noise) = self.decode_block(base, np);
                self.pipe[(ph * INTEG + pp) * noff + off] = packed;
                let ni = ph * noff + off;
                self.noi[ni] += (noise - self.noi[ni]) * (1.0 / INTEG as f32);
                self.sig[ni] += (signal - self.sig[ni]) * (1.0 / INTEG as f32);
                if !self.sig[ni].is_finite() || !self.noi[ni].is_finite() {
                    self.sig[ni] = 0.0;
                    self.noi[ni] = 0.0;
                }
                if self.sig[ni] > best_slice_sig {
                    best_slice_sig = self.sig[ni];
                    best_slice_off = off;
                }
            }
            self.pipe_ptr[ph] = (pp + 1) % INTEG;
            if ph == self.best_phase {
                self.best_sig = best_slice_sig;
                self.best_off = best_slice_off;
            } else if best_slice_sig > self.best_sig {
                self.best_sig = best_slice_sig;
                self.best_phase = ph;
                self.best_off = best_slice_off;
            }
            let dist = (ph + self.nphases - self.best_phase) % self.nphases;
            if dist == self.nphases / 2 {
                let bn = self.noi[ph * noff + self.best_off].max(0.0).sqrt();
                self.snr = if bn > 0.0 { self.best_sig / bn } else { 0.0 };
                self.st.locked = self.snr >= THR;
                self.st.snr_db = if self.snr > 0.0 {
                    20.0 * self.snr.log10()
                } else {
                    0.0
                };
                self.st.offset_hz =
                    (self.best_off as f64 - (noff / 2) as f64) * FS / p.sym_len as f64;
                if self.st.locked {
                    let bp = self.best_phase;
                    let mut blk =
                        self.pipe[(bp * INTEG + self.pipe_ptr[bp]) * noff + self.best_off];
                    for _ in 0..bits {
                        let ch = (blk & 0xFF) as u32;
                        blk >>= 8;
                        if ch != 0 {
                            self.tf.put(&mut self.st.out, ch);
                        }
                    }
                }
                if self.snr > 100.0 {
                    self.snr = 0.0;
                }
            }
            self.phase += 1;
            if self.phase >= self.nphases {
                self.phase -= self.nphases;
            }
        }
    }

    fn soft_decode(&self, sym: &mut [f32; 8], slice: usize, off: usize) {
        let p = self.p;
        // off = 0 .. noff: frequency offset off - noff / 2; the first tone at margin + offset
        let e = &self.en[slice][off..];
        let mut total = 0.0;
        for i in 0..p.tones {
            let s = binary_code(i as u32);
            let mut v = e[2 * i];
            v *= v;
            total += v;
            for (b, sb) in sym.iter_mut().enumerate().take(p.bits) {
                if (s >> b) & 1 != 0 {
                    *sb -= v;
                } else {
                    *sb += v;
                }
            }
        }
        if total > 0.0 {
            for sb in sym.iter_mut().take(p.bits) {
                *sb /= total;
            }
        }
    }

    /// The characters of the block whose oldest symbol is at `ptr0`, one per byte, and its signal and noise.
    fn decode_block(&mut self, base: usize, ptr0: usize) -> (u64, f32, f32) {
        let p = self.p;
        let (spb, bits) = (p.spb, p.bits);
        let len = spb * bits;
        let (nshift, code) = p.shift_code();
        let (mut signal, mut noise) = (0.0f32, 0.0f32);
        let mut packed = 0u64;
        for fb in (0..bits).rev() {
            let (mut ptr, mut rot, mut cb) = (ptr0, fb, (fb * nshift) & (spb - 1));
            for t in 0..spb {
                let mut bit = self.dec_in[base + ptr + rot];
                if (code >> cb) & 1 != 0 {
                    bit = -bit;
                }
                self.fht_buf[t] = bit;
                cb = (cb + 1) & (spb - 1);
                rot += 1;
                if rot >= bits {
                    rot -= bits;
                }
                ptr += bits;
                if ptr >= len {
                    ptr -= len;
                }
            }
            fht(&mut self.fht_buf);
            let (mut peak, mut sq, mut pos) = (0.0f32, 0.0f32, 0usize);
            for (t, &s) in self.fht_buf.iter().enumerate() {
                sq += s * s;
                if s.abs() > peak.abs() {
                    peak = s;
                    pos = t;
                }
            }
            let mut ch = pos as u32;
            if peak < 0.0 {
                ch += spb as u32;
            }
            sq -= peak * peak;
            if p.contestia && ch > 0 {
                ch = match ch {
                    59 => 32,
                    60 => 13,
                    61 => 8,
                    _ => ch + 32,
                };
            }
            packed = (packed << 8) | (ch & 0xFF) as u64;
            noise += sq / (spb - 1) as f32;
            signal += peak.abs();
        }
        (packed, signal / bits as f32, noise / bits as f32)
    }
}

impl Engine for OliviaEngine {
    fn feed(&mut self, x: &[f32]) {
        for &v in x {
            self.inb.push(if v.is_finite() {
                v.clamp(-1e3, 1e3)
            } else {
                0.0
            });
            if self.inb.len() >= self.p.sep {
                self.symbol();
                self.inb.clear();
            }
        }
    }
    fn reset(&mut self) {
        self.build(self.cfg.centre_hz);
    }
    fn set_centre(&mut self, hz: f64) {
        self.build(hz);
    }
    fn bandwidth(&self) -> f64 {
        self.p.bw as f64
    }
    fn st(&mut self) -> &mut EngineOut {
        &mut self.st
    }
    fn st_ref(&self) -> &EngineOut {
        &self.st
    }
}
