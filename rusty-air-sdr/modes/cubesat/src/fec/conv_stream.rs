// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Port of `core/src/cubesat/cubesat_proto.cpp`, `cubesat_more.cpp` and `core/src/mobitex/mobitex_fec.cpp` (after gr-satellites, Daniel
// Estevez EA4GPZ and contributors, GPL-3.0-or-later, and libfec's `encode_rs_ccsds`).

use super::*;

// ---------------------------------------------------------------- CCSDS randomiser

/// XORs the CCSDS pseudo random sequence (x^8 + x^7 + x^5 + x^3 + 1, all ones at the start: FF 48 0E C0 ...).
pub fn ccsds_randomize(d: &mut [u8]) {
    let mut s: u8 = 0xFF;
    for v in d.iter_mut() {
        let mut o = 0u8;
        for _ in 0..8 {
            let bit = s >> 7;
            o = (o << 1) | bit;
            let fb = ((s >> 7) ^ (s >> 4) ^ (s >> 2) ^ s) & 1;
            s = (s << 1) | fb;
        }
        *v ^= o;
    }
}

#[inline]
pub(super) fn conv_out(kind: ConvKind, reg: u32) -> u8 {
    let p79 = parity(reg & 79) as u8;
    let p109 = parity(reg & 109) as u8;
    match kind {
        ConvKind::Ccsds => p79 | ((p109 ^ 1) << 1),
        ConvKind::NasaDsn => (p109 ^ 1) | (p79 << 1),
        ConvKind::CcsdsUninv => p79 | (p109 << 1),
        ConvKind::NasaDsnUninv => p109 | (p79 << 1),
    }
}

pub(super) fn out_table(kind: ConvKind) -> [[u8; 2]; 64] {
    let mut t = [[0u8; 2]; 64];
    for (s, row) in t.iter_mut().enumerate() {
        for (b, v) in row.iter_mut().enumerate() {
            *v = conv_out(kind, ((s as u32) << 1 | b as u32) & 0x7F);
        }
    }
    t
}

/// Bits (0 / 1) to two symbols per bit (0 / 1); `state`: the encoder register (newest bit lowest), carried over.
pub fn conv_encode(bits: &[u8], kind: ConvKind, state: &mut u32) -> Vec<u8> {
    let mut s = *state;
    let mut out = Vec::with_capacity(bits.len() * 2);
    for &b in bits {
        let reg = ((s << 1) | (b as u32 & 1)) & 0x7F;
        let o = conv_out(kind, reg);
        out.push(o & 1);
        out.push(o >> 1);
        s = reg & 0x3F;
    }
    *state = s;
    out
}

/// Soft-decision Viterbi over a block of symbols (> 0 is a 1) from state 0; `terminated`: the path ends in state 0.
pub fn conv_viterbi(soft: &[f32], kind: ConvKind, terminated: bool) -> Option<Vec<u8>> {
    let nb = soft.len() / 2;
    if nb == 0 {
        return None;
    }
    let out = out_table(kind);
    const INF: f32 = 1e30;
    let mut pm = [INF; 64];
    let mut npm = [INF; 64];
    pm[0] = 0.0;
    let mut prev = vec![0u8; nb * 64];
    for t in 0..nb {
        let (s0, s1) = (clean(soft[2 * t]), clean(soft[2 * t + 1]));
        let c = [s0 + s1, -s0 + s1, s0 - s1, -s0 - s1];
        npm.fill(INF);
        for s in 0..64 {
            if pm[s] >= 1e29 {
                continue;
            }
            for b in 0..2 {
                let ns = ((s << 1) | b) & 0x3F;
                let v = pm[s] + c[out[s][b] as usize];
                if v < npm[ns] {
                    npm[ns] = v;
                    prev[t * 64 + ns] = s as u8;
                }
            }
        }
        std::mem::swap(&mut pm, &mut npm);
    }
    let mut st = 0usize;
    if !terminated {
        let mut best = INF;
        for (s, &v) in pm.iter().enumerate() {
            if v < best {
                best = v;
                st = s;
            }
        }
    }
    if pm[st] >= 1e29 {
        return None;
    }
    let mut bits = vec![0u8; nb];
    for t in (0..nb).rev() {
        bits[t] = (st & 1) as u8;
        st = prev[t * 64 + st] as usize;
    }
    Some(bits)
}

#[inline]
pub(super) fn clean(v: f32) -> f32 {
    if v.is_finite() {
        v.clamp(-1e6, 1e6)
    } else {
        0.0
    }
}

impl ConvStream {
    pub fn new(kind: ConvKind) -> Self {
        ConvStream {
            out_tab: out_table(kind),
            pm: [0.0; 64],
            dec: Vec::with_capacity(TB + CHUNK),
            out: Vec::new(),
        }
    }
    pub fn reset(&mut self) {
        self.pm = [0.0; 64];
        self.dec.clear();
        self.out.clear();
    }
    pub fn push(&mut self, s0: f32, s1: f32) {
        let (s0, s1) = (clean(s0), clean(s1));
        let c = [s0 + s1, -s0 + s1, s0 - s1, -s0 - s1];
        let mut npm = [0f32; 64];
        let mut d = 0u64;
        let mut mn = f32::INFINITY;
        for (ns, slot) in npm.iter_mut().enumerate() {
            let b = ns & 1;
            let p0 = ns >> 1;
            let p1 = p0 | 32;
            let v0 = self.pm[p0] + c[self.out_tab[p0][b] as usize];
            let v1 = self.pm[p1] + c[self.out_tab[p1][b] as usize];
            if v1 < v0 {
                *slot = v1;
                d |= 1 << ns;
            } else {
                *slot = v0;
            }
            mn = mn.min(*slot);
        }
        for (p, v) in self.pm.iter_mut().zip(npm) {
            *p = v - mn;
        }
        self.dec.push(d);
        if self.dec.len() >= TB + CHUNK {
            self.traceback(CHUNK);
        }
    }
    pub(super) fn traceback(&mut self, emit: usize) {
        let mut st = 0usize;
        let mut best = f32::INFINITY;
        for (s, &v) in self.pm.iter().enumerate() {
            if v < best {
                best = v;
                st = s;
            }
        }
        let n = self.dec.len();
        let mut b = vec![0u8; n];
        for t in (0..n).rev() {
            b[t] = (st & 1) as u8;
            st = (st >> 1) | ((((self.dec[t] >> st) & 1) as usize) << 5);
        }
        self.out.extend_from_slice(&b[..emit]);
        self.dec.drain(..emit);
    }
}

/// The 8 data bits in bits 11..4, the 4 parity bits in bits 3..0.
pub fn hamming12_encode(m: u8) -> u16 {
    let mut f = 0u16;
    for (i, &k) in FEC8.iter().enumerate() {
        f |= (parity((m & k) as u32) as u16) << (3 - i);
    }
    ((m as u16) << 4) | f
}

pub(super) fn syn12(cw: u16) -> u16 {
    let mut s = 0u16;
    for (i, &k) in FEC12.iter().enumerate() {
        s |= (parity((cw & k) as u32) as u16) << (3 - i);
    }
    s
}

/// The data byte and 0 (no error), 1 (one bit put right) or 2 (uncorrectable, the raw data bits).
pub fn hamming12_decode(cw: u16) -> (u8, u8) {
    let cw = cw & 0xFFF;
    let syn = syn12(cw);
    if syn == 0 {
        return ((cw >> 4) as u8, 0);
    }
    for pos in 0..12 {
        if syn12(1 << pos) == syn {
            return (((cw ^ (1 << pos)) >> 4) as u8, 1);
        }
    }
    ((cw >> 4) as u8, 2)
}

/// The 240 bit block interleaver: transmit bit i is sent at this position of the block.
pub fn interleave_index(i: usize) -> usize {
    (i % 12) * 20 + i / 12
}

// ---------------------------------------------------------------- CRCs, bits

/// CRC-16 CCITT X.25 (reflected 0x1021, start 0xFFFF, final XOR 0xFFFF).
pub fn crc16_x25(d: &[u8]) -> u16 {
    rusty_air_sdr_common::crc::crc16_x25(d)
}

/// CRC-16 XMODEM (0x1021, start 0, no reflection).
pub fn crc16_xmodem(d: &[u8]) -> u16 {
    rusty_air_sdr_common::crc::crc(rusty_air_sdr_common::crc::CRC16_XMODEM, d) as u16
}

/// Bytes to bits, MSB first.
pub fn bits_of(d: &[u8]) -> Vec<u8> {
    let mut b = Vec::with_capacity(d.len() * 8);
    for &v in d {
        for k in (0..8).rev() {
            b.push((v >> k) & 1);
        }
    }
    b
}

/// The first `nbits` bits (MSB first) packed into bytes.
pub fn pack_bits(b: &[u8], nbits: usize) -> Vec<u8> {
    let mut v = vec![0u8; nbits.div_ceil(8)];
    for (i, &x) in b.iter().take(nbits).enumerate() {
        if x != 0 {
            v[i >> 3] |= 0x80 >> (i & 7);
        }
    }
    v
}
