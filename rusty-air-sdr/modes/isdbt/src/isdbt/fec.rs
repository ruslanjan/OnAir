// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The outer and inner codes ISDB-T shares with DVB-T: Reed-Solomon (204,188), energy dispersal, the Forney byte
//! interleaver (I = 12, M = 17), the K = 7 (171, 133) convolutional code with its puncturing, and a soft Viterbi
//! decoder (same conventions as `rusty_air_sdr_fec::viterbi`: positive soft value = bit 0, punctured positions are 0).

use rusty_air_sdr_fec::rs::RsCode;

/// RS(204,188,t=8).
pub static RS: RsCode<16> = RsCode::new();

/// Energy dispersal 1 + x^14 + x^15, loaded with 100101010000000 (the DVB-T sequence: 03 F6 08 34 ...).
#[derive(Clone, Copy, Default)]
pub struct Prbs {
    r: u32,
}

impl Prbs {
    pub fn reset(&mut self) {
        self.r = 0x4A80;
    }
    pub fn bit(&mut self) -> u32 {
        let b = (self.r ^ (self.r >> 1)) & 1;
        self.r = (self.r >> 1) | (b << 14);
        b
    }
    pub fn byte(&mut self) -> u8 {
        let mut x = 0u32;
        for _ in 0..8 {
            x = (x << 1) | self.bit();
        }
        x as u8
    }
}

/// Forney convolutional interleaver, I = 12, M = 17 (the de-interleaver with `inverse`).
#[derive(Clone)]
pub struct ConvInterleaver {
    fifo: Vec<Vec<u8>>,
    pos: Vec<usize>,
    branch: usize,
}

impl ConvInterleaver {
    pub fn new(inverse: bool) -> Self {
        let fifo = (0..12)
            .map(|j| vec![0u8; 17 * if inverse { 11 - j } else { j }])
            .collect();
        ConvInterleaver {
            fifo,
            pos: vec![0; 12],
            branch: 0,
        }
    }
    #[inline]
    pub fn push(&mut self, b: u8) -> u8 {
        let j = self.branch;
        self.branch = if j == 11 { 0 } else { j + 1 };
        let f = &mut self.fifo[j];
        if f.is_empty() {
            return b;
        }
        let p = self.pos[j];
        let out = f[p];
        f[p] = b;
        self.pos[j] = if p + 1 == f.len() { 0 } else { p + 1 };
        out
    }
}

const PUNCT: [[u8; 7]; 5] = [
    [3, 0, 0, 0, 0, 0, 0],
    [3, 2, 0, 0, 0, 0, 0],
    [3, 2, 1, 0, 0, 0, 0],
    [3, 2, 1, 2, 1, 0, 0],
    [3, 2, 2, 2, 1, 2, 1],
];
const PUNCT_LEN: [usize; 5] = [1, 2, 3, 5, 7];

/// The convolutional code with puncturing (pattern restarted with `set_phase(0)`).
pub struct InnerEncoder {
    rate: usize,
    reg: u32,
    step: usize,
}

impl InnerEncoder {
    pub fn new(rate: u8) -> Self {
        InnerEncoder {
            rate: (rate as usize).min(4),
            reg: 0,
            step: 0,
        }
    }
    pub fn set_phase(&mut self, step: usize) {
        self.step = step;
    }
    /// Info bits (one per byte) -> punctured coded bits (appended).
    pub fn encode(&mut self, bits: &[u8], coded: &mut Vec<u8>) {
        let k = PUNCT_LEN[self.rate];
        for &b in bits {
            self.reg |= ((b & 1) as u32) << 7;
            self.reg >>= 1;
            let x = ((self.reg & 0x79).count_ones() & 1) as u8;
            let y = ((self.reg & 0x5B).count_ones() & 1) as u8;
            let pat = PUNCT[self.rate][self.step % k];
            self.step = (self.step + 1) % k;
            if pat & 1 != 0 {
                coded.push(x);
            }
            if pat & 2 != 0 {
                coded.push(y);
            }
        }
    }
}

/// Depuncture LLRs into soft pairs (x, y) per step, `llr * scale` rounded and limited to +-127. Only whole
/// periods are used; returns the LLRs consumed.
pub fn depuncture(llr: &[f32], rate: u8, scale: f32, soft: &mut Vec<i8>) -> usize {
    let r = (rate as usize).min(4);
    let k = PUNCT_LEN[r];
    let q = |v: f32| -> i8 {
        let x = v * scale;
        if x.is_finite() {
            x.round().clamp(-127.0, 127.0) as i8
        } else {
            0
        }
    };
    let mut i = 0;
    let mut step = 0;
    soft.clear();
    loop {
        let pat = PUNCT[r][step];
        let need = (pat & 1) as usize + ((pat >> 1) & 1) as usize;
        if i + need > llr.len() {
            break;
        }
        let (mut x, mut y) = (0, 0);
        if pat & 1 != 0 {
            x = q(llr[i]);
            i += 1;
        }
        if pat & 2 != 0 {
            y = q(llr[i]);
            i += 1;
        }
        soft.push(x);
        soft.push(y);
        step = (step + 1) % k;
    }
    i
}

const fn sig(j: usize, poly: u32) -> i16 {
    if ((2 * j) as u32 & poly).count_ones() & 1 == 1 {
        -1
    } else {
        1
    }
}
const SX: [i16; 32] = {
    let mut t = [0i16; 32];
    let mut j = 0;
    while j < 32 {
        t[j] = sig(j, 0x79);
        j += 1;
    }
    t
};
const SY: [i16; 32] = {
    let mut t = [0i16; 32];
    let mut j = 0;
    while j < 32 {
        t[j] = sig(j, 0x5B);
        j += 1;
    }
    t
};

#[inline(always)]
fn step(n: &[i16; 64], a: i16, b: i16, nn: &mut [i16; 64], d: &mut [u8; 64]) {
    let mut ev = [0i16; 32];
    let mut od = [0i16; 32];
    for j in 0..32 {
        ev[j] = n[2 * j];
        od[j] = n[2 * j + 1];
    }
    let mut lo = [0i16; 32];
    let mut hi = [0i16; 32];
    for j in 0..32 {
        let m = SX[j].wrapping_mul(a).wrapping_add(SY[j].wrapping_mul(b));
        let p0 = ev[j].wrapping_add(m);
        let p1 = od[j].wrapping_sub(m);
        let r0 = ev[j].wrapping_sub(m);
        let r1 = od[j].wrapping_add(m);
        let c0 = p1.wrapping_sub(p0) > 0;
        let c1 = r1.wrapping_sub(r0) > 0;
        lo[j] = if c0 { p1 } else { p0 };
        hi[j] = if c1 { r1 } else { r0 };
        d[j] = c0 as u8;
        d[j + 32] = c1 as u8;
    }
    nn[..32].copy_from_slice(&lo);
    nn[32..].copy_from_slice(&hi);
}

/// One chunk: the trace-back from the best final state. Returns the best metric. The i16 metrics wrap; their
/// spread stays far below 2^15, so the comparisons of differences are exact.
fn decode_chunk(soft: &[i8], bits: &mut [u8], dec: &mut Vec<[u8; 64]>) -> i64 {
    let steps = (soft.len() / 2).min(bits.len());
    dec.clear();
    dec.resize(steps, [0; 64]);
    let mut n = [0i16; 64];
    let mut nn = [0i16; 64];
    let mut off = 0i64;
    for t in 0..steps {
        step(
            &n,
            soft[2 * t] as i16,
            soft[2 * t + 1] as i16,
            &mut nn,
            &mut dec[t],
        );
        let r = nn[0];
        for (x, y) in n.iter_mut().zip(nn.iter()) {
            *x = y.wrapping_sub(r);
        }
        off += r as i64;
    }
    let mut state = 0usize;
    for s in 1..64 {
        if n[s].wrapping_sub(n[state]) > 0 {
            state = s;
        }
    }
    let best = off + n[state] as i64;
    for t in (0..steps).rev() {
        bits[t] = (state >> 5) as u8;
        state = ((state & 31) << 1) | dec[t][state] as usize;
    }
    best
}

/// Viterbi over `soft.len() / 2` steps, in chunks of 16384 steps with 192 steps of overlap each way, decoded in
/// parallel. Returns the summed best metrics.
pub fn viterbi(soft: &[i8], bits: &mut Vec<u8>) -> i64 {
    use rayon::prelude::*;
    const C: usize = 16384;
    const L: usize = 192;
    let steps = soft.len() / 2;
    bits.clear();
    bits.resize(steps, 0);
    if steps == 0 {
        return 0;
    }
    bits.par_chunks_mut(C)
        .enumerate()
        .map(|(ci, out)| {
            let a = ci * C;
            let b = a + out.len();
            let lo = a.saturating_sub(L);
            let hi = (b + L).min(steps);
            let mut tmp = vec![0u8; hi - lo];
            let mut dec = Vec::new();
            let m = decode_chunk(&soft[2 * lo..2 * hi], &mut tmp, &mut dec);
            out.copy_from_slice(&tmp[a - lo..b - lo]);
            m
        })
        .sum()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn code_round_trip() {
        for rate in 0..5u8 {
            let mut x = 12345u32;
            let bits: Vec<u8> = (0..3000)
                .map(|_| {
                    x = x.wrapping_mul(1664525).wrapping_add(1013904223);
                    (x >> 31) as u8
                })
                .collect();
            let mut enc = InnerEncoder::new(rate);
            let mut coded = Vec::new();
            enc.encode(&bits, &mut coded);
            let llr: Vec<f32> = coded
                .iter()
                .map(|&c| if c != 0 { -1.0 } else { 1.0 })
                .collect();
            let mut soft = Vec::new();
            depuncture(&llr, rate, 20.0, &mut soft);
            let mut out = Vec::new();
            viterbi(&soft, &mut out);
            assert_eq!(&out[..2900], &bits[..2900], "rate {rate}");
        }
    }

    #[test]
    fn prbs_start() {
        let mut p = Prbs::default();
        p.reset();
        let b: Vec<u8> = (0..4).map(|_| p.byte()).collect();
        assert_eq!(b, [0x03, 0xF6, 0x08, 0x34]);
    }
}
