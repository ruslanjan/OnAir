// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! TETRA downlink physical layer and lower MAC (port of core/src/tetra/tetra_phy.cpp, ETSI EN 300 392-2 clauses 8 and 9):
//! training sequences, the pi/4-DQPSK phase steps, CRC-16, the rate 2/3 punctured convolutional code (RCPC, encoder and
//! soft Viterbi), block interleaving, scrambling, Reed-Muller (30,14) of the access assignment, the logical channel
//! coding, the synchronisation and normal downlink bursts and a root raised cosine modulator (alpha 0.35, 4 samples per
//! symbol). Bits are one per byte, in transmission order; soft values are > 0 for a 1.

use onair_core::Complex32;
use std::collections::HashMap;
use std::f64::consts::PI;
use std::sync::OnceLock;

pub const SYM_RATE: f64 = 18_000.0;
pub const SPS: usize = 4;
pub const RATE: f64 = SYM_RATE * SPS as f64;
pub const SLOT_SYMS: usize = 255;
pub const SLOT_BITS: usize = 510;
pub const SLOT_SAMPLES: usize = SLOT_SYMS * SPS;

pub const TRAIN_N: [u8; 22] = [
    1, 1, 0, 1, 0, 0, 0, 0, 1, 1, 1, 0, 1, 0, 0, 1, 1, 1, 0, 1, 0, 0,
];
pub const TRAIN_P: [u8; 22] = [
    0, 1, 1, 1, 1, 0, 1, 0, 0, 1, 0, 0, 0, 0, 1, 1, 0, 1, 1, 1, 1, 0,
];
pub const TRAIN_Q: [u8; 22] = [
    1, 0, 1, 1, 0, 1, 1, 1, 0, 0, 0, 0, 0, 1, 1, 0, 1, 0, 1, 1, 0, 1,
];
pub const TRAIN_Y: [u8; 38] = [
    1, 1, 0, 0, 0, 0, 0, 1, 1, 0, 0, 1, 1, 1, 0, 0, 1, 1, 1, 0, 1, 0, 0, 1, 1, 1, 0, 0, 0, 0, 0, 1,
    1, 0, 0, 1, 1, 1,
];
pub const FREQ_CORR: [u8; 80] = {
    let mut f = [0u8; 80];
    let mut i = 0;
    while i < 8 {
        f[i] = 1;
        f[72 + i] = 1;
        i += 1;
    }
    f
};

/// Logical channel coding: type 1 bits, coded block length K, interleaver step a.
#[derive(Clone, Copy, Debug)]
pub struct ChanSpec {
    pub type1: usize,
    pub k: usize,
    pub a: usize,
}
pub const BSCH: ChanSpec = ChanSpec {
    type1: 60,
    k: 120,
    a: 11,
};
pub const SCH_HD: ChanSpec = ChanSpec {
    type1: 124,
    k: 216,
    a: 101,
};
pub const SCH_F: ChanSpec = ChanSpec {
    type1: 268,
    k: 432,
    a: 103,
};

pub const SB_SB: usize = 94;
pub const SB_BB: usize = 252;
pub const SB_BKN2: usize = 282;
pub const NB_BKN1: usize = 14;
pub const NB_BB1: usize = 230;
pub const NB_BB2: usize = 266;
pub const NB_BKN2: usize = 282;
pub const TRAIN_Y_AT: usize = 214;
pub const TRAIN_N_AT: usize = 244;

/// The phase step of a dibit in multiples of pi/4.
pub fn dibit_phase(b1: u8, b2: u8) -> i32 {
    match (b1 & 1, b2 & 1) {
        (0, 0) => 1,
        (0, 1) => 3,
        (1, 1) => -3,
        _ => -1,
    }
}

/// CRC-16 (CCITT polynomial, init and output complemented, MSB first) over bits.
pub fn crc16(b: &[u8]) -> u16 {
    let mut r: u16 = 0xFFFF;
    for &x in b {
        let fb = ((r >> 15) & 1) ^ u16::from(x & 1);
        r <<= 1;
        if fb != 0 {
            r ^= 0x1021;
        }
    }
    r ^ 0xFFFF
}

fn mother(u: u8, s: usize) -> [u8; 4] {
    let d1 = (s & 1) as u8;
    let d2 = ((s >> 1) & 1) as u8;
    let d3 = ((s >> 2) & 1) as u8;
    let d4 = ((s >> 3) & 1) as u8;
    [
        u ^ d1 ^ d4,
        u ^ d2 ^ d3 ^ d4,
        u ^ d1 ^ d2 ^ d4,
        u ^ d1 ^ d3 ^ d4,
    ]
}

fn punct23(j: usize) -> usize {
    const P: [usize; 3] = [1, 2, 5];
    8 * (j / 3) + P[j % 3] - 1
}

/// Rate 2/3 RCPC encoder (type 2 -> type 3 bits).
pub fn rcpc_encode23(t2: &[u8]) -> Vec<u8> {
    let n = t2.len();
    let mut m = vec![0u8; n * 4];
    let mut s = 0usize;
    for i in 0..n {
        let u = t2[i] & 1;
        m[4 * i..4 * i + 4].copy_from_slice(&mother(u, s));
        s = ((s << 1) | usize::from(u)) & 15;
    }
    (0..n * 3 / 2).map(|j| m[punct23(j)]).collect()
}

/// Soft Viterbi decoder of the rate 2/3 code; the tail ends in state 0.
#[allow(clippy::needless_range_loop)]
pub fn viterbi23(llr3: &[f32]) -> Vec<u8> {
    let n3 = llr3.len();
    let n = n3 * 2 / 3;
    let mut m = vec![0f32; n * 4];
    for (j, &l) in llr3.iter().enumerate() {
        let q = punct23(j);
        if q < m.len() {
            m[q] = if l.is_finite() {
                l.clamp(-100.0, 100.0)
            } else {
                0.0
            };
        }
    }
    let mut pm = [-1e30f32; 16];
    pm[0] = 0.0;
    let mut dec = vec![0u8; n * 16];
    for i in 0..n {
        let l = &m[4 * i..4 * i + 4];
        let mut nm = [-1e30f32; 16];
        for s in 0..16 {
            if pm[s] < -1e29 {
                continue;
            }
            for u in 0..2u8 {
                let o = mother(u, s);
                let mut bm = 0.0;
                for k in 0..4 {
                    bm += if o[k] != 0 { l[k] } else { -l[k] };
                }
                let ns = ((s << 1) | usize::from(u)) & 15;
                let v = pm[s] + bm;
                if v > nm[ns] {
                    nm[ns] = v;
                    dec[i * 16 + ns] = ((s >> 3) & 1) as u8;
                }
            }
        }
        pm = nm;
    }
    let mut t2 = vec![0u8; n];
    let mut s = 0usize;
    for i in (0..n).rev() {
        t2[i] = (s & 1) as u8;
        let old = usize::from(dec[i * 16 + s]);
        s = (s >> 1) | (old << 3);
    }
    t2
}

pub fn interleave(inp: &[u8], k: usize, a: usize) -> Vec<u8> {
    let mut out = vec![0u8; k];
    for i in 1..=k {
        out[(a * i) % k] = inp[i - 1];
    }
    out
}

pub fn deinterleave(inp: &[f32], k: usize, a: usize) -> Vec<f32> {
    (1..=k).map(|i| inp[(a * i) % k]).collect()
}

pub fn scrambler_init(mcc: i32, mnc: i32, cc: i32) -> u32 {
    let e = ((cc & 0x3F) as u32) | (((mnc & 0x3FFF) as u32) << 6) | (((mcc & 0x3FF) as u32) << 20);
    (e << 2) | 3
}

fn lfsr_next(r: &mut u32) -> u8 {
    let t = |y: u32| (*r >> (32 - y)) & 1;
    let b = (t(32)
        ^ t(26)
        ^ t(23)
        ^ t(22)
        ^ t(16)
        ^ t(12)
        ^ t(11)
        ^ t(10)
        ^ t(8)
        ^ t(7)
        ^ t(5)
        ^ t(4)
        ^ t(2)
        ^ t(1))
        & 1;
    *r = (*r >> 1) | (b << 31);
    b as u8
}

pub fn scramble(b: &mut [u8], init: u32) {
    let mut r = init;
    for x in b {
        *x ^= lfsr_next(&mut r);
    }
}

pub fn descramble(l: &mut [f32], init: u32) {
    let mut r = init;
    for x in l {
        if lfsr_next(&mut r) != 0 {
            *x = -*x;
        }
    }
}

const RM_GEN: [[u8; 16]; 14] = [
    [1, 0, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 0, 0, 0, 0],
    [0, 0, 1, 0, 1, 1, 0, 1, 1, 1, 1, 0, 0, 0, 0, 0],
    [1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0],
    [1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 0, 0],
    [1, 0, 0, 1, 1, 0, 0, 0, 0, 0, 1, 1, 1, 0, 1, 0],
    [0, 1, 0, 1, 0, 1, 0, 0, 0, 0, 1, 1, 0, 1, 1, 0],
    [0, 0, 1, 0, 1, 1, 0, 0, 0, 0, 1, 0, 1, 1, 1, 0],
    [1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1],
    [1, 0, 0, 0, 0, 0, 1, 1, 0, 0, 1, 1, 1, 0, 0, 1],
    [0, 1, 0, 0, 0, 0, 1, 0, 1, 0, 1, 1, 0, 1, 0, 1],
    [0, 0, 1, 0, 0, 0, 0, 1, 1, 0, 1, 0, 1, 1, 0, 1],
    [0, 0, 0, 1, 0, 0, 1, 0, 0, 1, 1, 1, 0, 0, 1, 1],
    [0, 0, 0, 0, 1, 0, 0, 1, 0, 1, 1, 0, 1, 0, 1, 1],
    [0, 0, 0, 0, 0, 1, 0, 0, 1, 1, 1, 0, 0, 1, 1, 1],
];

fn rm_parity(info: u16) -> u16 {
    let mut p = 0u16;
    for (i, row) in RM_GEN.iter().enumerate() {
        if (info >> (13 - i)) & 1 == 0 {
            continue;
        }
        p ^= row.iter().fold(0u16, |a, &b| (a << 1) | u16::from(b));
    }
    p
}

pub fn rm3014_encode(info: u16) -> u32 {
    let info = info & 0x3FFF;
    (u32::from(info) << 16) | u32::from(rm_parity(info))
}

fn rm_table() -> &'static HashMap<u16, u32> {
    static T: OnceLock<HashMap<u16, u32>> = OnceLock::new();
    T.get_or_init(|| {
        let mut m = HashMap::new();
        let mut add = |e: u32| {
            let s = ((e & 0xFFFF) as u16) ^ rm_parity((e >> 16) as u16);
            m.entry(s).or_insert(e);
        };
        add(0);
        for a in 0..30 {
            add(1 << a);
        }
        for a in 0..30 {
            for b in a + 1..30 {
                add((1 << a) | (1 << b));
            }
        }
        for a in 0..30 {
            for b in a + 1..30 {
                for c in b + 1..30 {
                    add((1 << a) | (1 << b) | (1 << c));
                }
            }
        }
        m
    })
}

/// Corrects up to three errors.
pub fn rm3014_decode(rx: u32) -> Option<u16> {
    let rx = rx & 0x3FFF_FFFF;
    let s = ((rx & 0xFFFF) as u16) ^ rm_parity((rx >> 16) as u16);
    let e = rm_table().get(&s)?;
    Some(((rx ^ e) >> 16) as u16)
}

pub fn encode_channel(t1: &[u8], c: ChanSpec, scr: u32) -> Vec<u8> {
    let mut t2 = t1.to_vec();
    t2.resize(c.type1, 0);
    let p = crc16(&t2);
    for i in (0..16).rev() {
        t2.push(((p >> i) & 1) as u8);
    }
    t2.extend_from_slice(&[0, 0, 0, 0]);
    let t3 = rcpc_encode23(&t2);
    let mut t5 = interleave(&t3, c.k, c.a);
    scramble(&mut t5, scr);
    t5
}

/// The type 1 bits when the CRC holds.
pub fn decode_channel(llr5: &[f32], c: ChanSpec, scr: u32) -> Option<Vec<u8>> {
    if llr5.len() < c.k {
        return None;
    }
    let mut a = llr5[..c.k].to_vec();
    descramble(&mut a, scr);
    let b = deinterleave(&a, c.k, c.a);
    let t2 = viterbi23(&b);
    if t2.len() < c.type1 + 20 {
        return None;
    }
    let p = crc16(&t2[..c.type1]);
    let got = t2[c.type1..c.type1 + 16]
        .iter()
        .fold(0u16, |a, &b| (a << 1) | u16::from(b));
    if p != got {
        return None;
    }
    Some(t2[..c.type1].to_vec())
}

pub fn encode_aach(aa: u16, scr: u32) -> Vec<u8> {
    let cw = rm3014_encode(aa);
    let mut b: Vec<u8> = (0..30).map(|i| ((cw >> (29 - i)) & 1) as u8).collect();
    scramble(&mut b, scr);
    b
}

pub fn decode_aach(llr30: &[f32], scr: u32) -> Option<u16> {
    let mut l = llr30[..30].to_vec();
    descramble(&mut l, scr);
    let cw = l.iter().fold(0u32, |a, &v| (a << 1) | u32::from(v > 0.0));
    rm3014_decode(cw)
}

fn phase_adjust(b: &mut [u8], at: usize, n1: usize, n2: usize) {
    let mut sum = 0;
    for n in n1..=n2 {
        sum += dibit_phase(b[2 * n - 2], b[2 * n - 1]);
    }
    let mut adj = -(sum % 8);
    if adj > 3 {
        adj -= 8;
    }
    if adj < -3 {
        adj += 8;
    }
    let (b1, b2) = match adj {
        3 => (0, 1),
        -3 => (1, 1),
        -1 => (1, 0),
        _ => (0, 0),
    };
    b[at] = b1;
    b[at + 1] = b2;
}

pub fn sync_burst(sb: &[u8], bb: &[u8], bkn2: &[u8]) -> Vec<u8> {
    let mut b = vec![0u8; SLOT_BITS];
    b[0..12].copy_from_slice(&TRAIN_Q[10..22]);
    b[14..94].copy_from_slice(&FREQ_CORR);
    b[SB_SB..SB_SB + 120].copy_from_slice(&sb[..120]);
    b[TRAIN_Y_AT..TRAIN_Y_AT + 38].copy_from_slice(&TRAIN_Y);
    b[SB_BB..SB_BB + 30].copy_from_slice(&bb[..30]);
    b[SB_BKN2..SB_BKN2 + 216].copy_from_slice(&bkn2[..216]);
    b[500..510].copy_from_slice(&TRAIN_Q[..10]);
    phase_adjust(&mut b, 12, 8, 108);
    phase_adjust(&mut b, 498, 109, 249);
    b
}

pub fn normal_burst(bkn1: &[u8], bb: &[u8], bkn2: &[u8], two: bool) -> Vec<u8> {
    let mut b = vec![0u8; SLOT_BITS];
    b[0..12].copy_from_slice(&TRAIN_Q[10..22]);
    b[NB_BKN1..NB_BKN1 + 216].copy_from_slice(&bkn1[..216]);
    b[NB_BB1..NB_BB1 + 14].copy_from_slice(&bb[..14]);
    b[TRAIN_N_AT..TRAIN_N_AT + 22].copy_from_slice(if two { &TRAIN_P } else { &TRAIN_N });
    b[NB_BB2..NB_BB2 + 16].copy_from_slice(&bb[14..30]);
    b[NB_BKN2..NB_BKN2 + 216].copy_from_slice(&bkn2[..216]);
    b[500..510].copy_from_slice(&TRAIN_Q[..10]);
    phase_adjust(&mut b, 12, 8, 122);
    phase_adjust(&mut b, 498, 123, 249);
    b
}

/// Root raised cosine (alpha 0.35): a symbol of unit power gives samples of unit mean power.
pub fn rrc(sps: usize, span: usize) -> Vec<f32> {
    let h = crate::common::rrc_taps(sps, span, 0.35);
    let e: f32 = h.iter().map(|v| v * v).sum();
    let g = 1.0 / (e / sps as f32).sqrt();
    h.iter().map(|v| v * g).collect()
}

/// pi/4-DQPSK modulator at 4 samples per symbol.
pub struct Modulator {
    h: Vec<f32>,
    hist: Vec<Complex32>,
    phase: i32,
}

const SPAN: usize = 8;

impl Default for Modulator {
    fn default() -> Self {
        Self::new()
    }
}

impl Modulator {
    pub fn new() -> Modulator {
        Modulator {
            h: rrc(SPS, SPAN),
            hist: vec![Complex32::new(0.0, 0.0); 2 * SPAN + 1],
            phase: 0,
        }
    }
    pub fn push(&mut self, bits: &[u8], out: &mut Vec<Complex32>) {
        for k in (0..bits.len().saturating_sub(1)).step_by(2) {
            self.phase = (self.phase + 2 * dibit_phase(bits[k], bits[k + 1]) + 16) & 15;
            self.symbol(out);
        }
    }
    fn symbol(&mut self, out: &mut Vec<Complex32>) {
        let l = 2 * SPAN + 1;
        let ph = f64::from(self.phase) * PI / 8.0;
        self.hist.rotate_left(1);
        self.hist[l - 1] = Complex32::new(ph.cos() as f32, ph.sin() as f32);
        for j in 0..SPS {
            let mut y = Complex32::new(0.0, 0.0);
            for m in -(SPAN as i64)..=(SPAN as i64) {
                let idx = -(SPS as i64) * m + j as i64 + (SPAN * SPS) as i64;
                if idx < 0 || idx >= self.h.len() as i64 {
                    continue;
                }
                y += self.hist[(SPAN as i64 + m) as usize] * self.h[idx as usize];
            }
            out.push(y);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn channel_round_trip() {
        let scr = scrambler_init(901, 1, 5);
        let t1: Vec<u8> = (0..268).map(|i| ((i * 7 + 3) % 5 == 0) as u8).collect();
        let t5 = encode_channel(&t1, SCH_F, scr);
        let llr: Vec<f32> = t5
            .iter()
            .map(|&b| if b != 0 { 1.0 } else { -1.0 })
            .collect();
        assert_eq!(decode_channel(&llr, SCH_F, scr).unwrap(), t1);
        let mut bad = llr.clone();
        for i in (0..bad.len()).step_by(72) {
            bad[i] = -bad[i];
        }
        assert_eq!(decode_channel(&bad, SCH_F, scr).unwrap(), t1);
        let aa = 0x1ABC & 0x3FFF;
        let b = encode_aach(aa, scr);
        let mut l: Vec<f32> = b.iter().map(|&b| if b != 0 { 1.0 } else { -1.0 }).collect();
        l[3] = -l[3];
        l[17] = -l[17];
        l[29] = -l[29];
        assert_eq!(decode_aach(&l, scr), Some(aa));
    }
}
