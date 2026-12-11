// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GSM-R (GSM downlink) physical layer of the broadcast control channel, written from 3GPP TS 45.001 / 45.002 / 45.003 /
//! 45.004: channel coding, burst formats, GMSK modulation (the test signal), FCCH search, and a maximum-likelihood
//! (max-log BCJR) equaliser. Bits are u8 0/1; soft values are LLRs, positive = bit 0 more likely. Streams are complex
//! baseband at four samples per symbol (1083.333 kHz) unless stated.

use crate::dsp::{Resampler, mix_down};
use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;
use std::sync::LazyLock;

pub type Bits = Vec<u8>;

pub const SYMBOL_RATE: f64 = 1_625_000.0 / 6.0;
pub const SPS: usize = 4;
pub const STREAM_RATE: f64 = SYMBOL_RATE * SPS as f64;
pub const BURST_SYMS: usize = 148;
pub const FRAME_SAMPLES: usize = 5000;

pub const SYNC: [u8; 64] = [
    1, 0, 1, 1, 1, 0, 0, 1, 0, 1, 1, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1,
    0, 0, 1, 0, 1, 1, 0, 1, 0, 1, 0, 0, 0, 1, 0, 1, 0, 1, 1, 1, 0, 1, 1, 0, 0, 0, 0, 1, 1, 0, 1, 1,
];
pub const TSC: [[u8; 26]; 8] = [
    [
        0, 0, 1, 0, 0, 1, 0, 1, 1, 1, 0, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 0, 1, 1, 1,
    ],
    [
        0, 0, 1, 0, 1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 1, 0, 0, 0, 1, 0, 0, 1, 0, 1, 1, 1,
    ],
    [
        0, 1, 0, 0, 0, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1, 0, 0, 1, 0, 0, 0, 0, 1, 1, 1, 0,
    ],
    [
        0, 1, 0, 0, 0, 1, 1, 1, 1, 0, 1, 1, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 1, 1, 1, 0,
    ],
    [
        0, 0, 0, 1, 1, 0, 1, 0, 1, 1, 1, 0, 0, 1, 0, 0, 0, 0, 0, 1, 1, 0, 1, 0, 1, 1,
    ],
    [
        0, 1, 0, 0, 1, 1, 1, 0, 1, 0, 1, 1, 0, 0, 0, 0, 0, 1, 0, 0, 1, 1, 1, 0, 1, 0,
    ],
    [
        1, 0, 1, 0, 0, 1, 1, 1, 1, 1, 0, 1, 1, 0, 0, 0, 1, 0, 1, 0, 0, 1, 1, 1, 1, 1,
    ],
    [
        1, 1, 1, 0, 1, 1, 1, 1, 0, 0, 0, 1, 0, 0, 1, 0, 1, 1, 1, 0, 1, 1, 1, 1, 0, 0,
    ],
];
pub const DUMMY: [u8; 148] = [
    0, 0, 0, 1, 1, 1, 1, 1, 0, 1, 1, 0, 1, 1, 1, 0, 1, 1, 0, 0, 0, 0, 0, 1, 0, 1, 0, 0, 1, 0, 0, 1,
    1, 1, 0, 0, 0, 0, 0, 1, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 0, 0, 0, 1, 1,
    1, 0, 0, 0, 1, 0, 1, 1, 1, 0, 0, 0, 1, 0, 1, 1, 1, 0, 0, 0, 1, 0, 1, 0, 1, 1, 1, 0, 1, 0, 0, 1,
    0, 1, 0, 0, 0, 1, 1, 0, 0, 1, 1, 0, 0, 1, 1, 1, 0, 0, 1, 1, 1, 1, 0, 1, 0, 0, 1, 1, 1, 1, 1, 0,
    0, 0, 1, 0, 0, 1, 0, 1, 1, 1, 1, 1, 0, 1, 0, 1, 0, 0, 0, 0,
];

// ---------------------------------------------------------------- channel coding

fn crc_rem(d: &[u8], poly: u64, w: u32) -> u64 {
    let mask = if w == 64 { u64::MAX } else { (1u64 << w) - 1 };
    let top = 1u64 << (w - 1);
    let mut r = 0u64;
    for &b in d {
        let fb = ((r & top) != 0) != (b != 0);
        r = (r << 1) & mask;
        if fb {
            r ^= poly;
        }
    }
    r
}

const FIRE_POLY: u64 = 0x00_0482_0009; // D^40 + D^26 + D^23 + D^17 + D^3 + 1
const SCH_POLY: u64 = 0x175; // D^10 + D^8 + D^6 + D^5 + D^4 + D^2 + 1

fn parity_bits(rem: u64, w: u32) -> Bits {
    (0..w)
        .map(|i| (((rem >> (w - 1 - i)) & 1) ^ 1) as u8)
        .collect()
}

pub fn fire_parity(d184: &[u8]) -> Bits {
    parity_bits(crc_rem(&d184[..184], FIRE_POLY, 40), 40)
}
pub fn sch_parity(d25: &[u8]) -> Bits {
    parity_bits(crc_rem(&d25[..25], SCH_POLY, 10), 10)
}

#[inline]
fn conv_out(s: usize, u: usize) -> (usize, usize) {
    let a = (s >> 2) & 1;
    let b = (s >> 3) & 1;
    (u ^ a ^ b, u ^ (s & 1) ^ a ^ b)
}

/// Rate 1/2, K = 5 (G0 = 1 + D^3 + D^4, G1 = 1 + D + D^3 + D^4), from state 0.
pub fn conv_encode(u: &[u8]) -> Bits {
    let mut c = Vec::with_capacity(u.len() * 2);
    let mut s = 0usize;
    for &b in u {
        let (c0, c1) = conv_out(s, b as usize);
        c.push(c0 as u8);
        c.push(c1 as u8);
        s = ((s << 1) | b as usize) & 15;
    }
    c
}

/// Soft Viterbi; `llr` holds 2 * nu values; the encoder ends in state 0.
pub fn conv_decode(llr: &[f32], nu: usize) -> Bits {
    const NEG: f32 = -1e30;
    let mut pm = [NEG; 16];
    pm[0] = 0.0;
    let mut from = vec![0u8; nu * 16];
    for k in 0..nu {
        let mut nx = [NEG; 16];
        let (l0, l1) = (llr[2 * k], llr[2 * k + 1]);
        for s in 0..16 {
            if pm[s] <= NEG {
                continue;
            }
            for u in 0..2 {
                let (c0, c1) = conv_out(s, u);
                let m = pm[s]
                    + if c0 != 0 { -l0 } else { l0 } * 0.5
                    + if c1 != 0 { -l1 } else { l1 } * 0.5;
                let ns = ((s << 1) | u) & 15;
                if m > nx[ns] {
                    nx[ns] = m;
                    from[k * 16 + ns] = (s >> 3) as u8;
                }
            }
        }
        pm = nx;
    }
    let mut u = vec![0u8; nu];
    let mut s = 0usize;
    for k in (0..nu).rev() {
        u[k] = (s & 1) as u8;
        s = (s >> 1) | ((from[k * 16 + s] as usize) << 3);
    }
    u
}

/// A 23-octet layer 2 frame -> 456 coded bits (octets least significant bit first).
pub fn xcch_encode(msg: &[u8; 23]) -> Bits {
    let mut u: Bits = (0..184).map(|i| (msg[i >> 3] >> (i & 7)) & 1).collect();
    let p = fire_parity(&u);
    u.extend_from_slice(&p);
    u.extend_from_slice(&[0; 4]);
    conv_encode(&u)
}

/// 45.003 4.1.4: coded bit k goes to burst k mod 4, position 2 * ((49 k) mod 57) + ((k mod 8) div 4).
#[inline]
fn ileave_pos(k: usize) -> usize {
    2 * ((49 * k) % 57) + ((k % 8) / 4)
}

pub fn xcch_interleave(c: &[u8]) -> [Bits; 4] {
    let mut out = [
        vec![0u8; 114],
        vec![0u8; 114],
        vec![0u8; 114],
        vec![0u8; 114],
    ];
    for k in 0..456 {
        out[k % 4][ileave_pos(k)] = c[k];
    }
    out
}

pub fn xcch_deinterleave(b: &[[f32; 114]; 4]) -> [f32; 456] {
    let mut l = [0f32; 456];
    for (k, v) in l.iter_mut().enumerate() {
        *v = b[k % 4][ileave_pos(k)];
    }
    l
}

pub fn xcch_decode(llr: &[f32; 456]) -> Option<[u8; 23]> {
    let u = conv_decode(llr, 228);
    if u[224..228].iter().any(|&b| b != 0) {
        return None;
    }
    if fire_parity(&u) != u[184..224] {
        return None;
    }
    let mut m = [0u8; 23];
    for i in 0..184 {
        if u[i] != 0 {
            m[i >> 3] |= 1 << (i & 7);
        }
    }
    Some(m)
}

pub fn frame_from_sch(t1: u32, t2: u32, t3: u32) -> u32 {
    let d = ((t3 as i64 - t2 as i64) % 26 + 26) % 26;
    (51 * d as u32) + t3 + 51 * 26 * t1
}

pub fn sch_encode(bsic: u32, fn_: u32) -> Bits {
    let t1 = fn_ / (26 * 51);
    let t2 = fn_ % 26;
    let t3 = fn_ % 51;
    let t3p = (t3.max(1) - 1) / 10;
    let sb = [
        ((bsic << 2) | (t1 >> 9)) as u8,
        (t1 >> 1) as u8,
        (((t1 & 1) << 7) | (t2 << 2) | (t3p >> 1)) as u8,
        (t3p & 1) as u8,
    ];
    let mut d: Bits = (0..25).map(|i| (sb[i >> 3] >> (i & 7)) & 1).collect();
    let p = sch_parity(&d);
    d.extend_from_slice(&p);
    d.extend_from_slice(&[0; 4]);
    conv_encode(&d)
}

/// The SCH: (BSIC, frame number) when the check passes.
pub fn sch_decode(llr78: &[f32; 78]) -> Option<(u32, u32)> {
    let u = conv_decode(llr78, 39);
    if u[35..39].iter().any(|&b| b != 0) || sch_parity(&u) != u[25..35] {
        return None;
    }
    let mut sb = [0u32; 4];
    for i in 0..25 {
        if u[i] != 0 {
            sb[i >> 3] |= 1 << (i & 7);
        }
    }
    let t1 = ((sb[0] & 3) << 9) | (sb[1] << 1) | (sb[2] >> 7);
    let t2 = (sb[2] >> 2) & 31;
    let t3p = ((sb[2] & 3) << 1) | (sb[3] & 1);
    if t3p > 4 || t2 > 25 {
        return None;
    }
    Some((sb[0] >> 2, frame_from_sch(t1, t2, 10 * t3p + 1)))
}

// ---------------------------------------------------------------- bursts

pub fn normal_burst(d: &[u8], tsc: usize, stealing: u8) -> Bits {
    let mut b = vec![0u8; 3];
    b.extend_from_slice(&d[..57]);
    b.push(stealing);
    b.extend_from_slice(&TSC[tsc & 7]);
    b.push(stealing);
    b.extend_from_slice(&d[57..114]);
    b.extend_from_slice(&[0; 3]);
    b
}

pub fn sync_burst(c: &[u8]) -> Bits {
    let mut b = vec![0u8; 3];
    b.extend_from_slice(&c[..39]);
    b.extend_from_slice(&SYNC);
    b.extend_from_slice(&c[39..78]);
    b.extend_from_slice(&[0; 3]);
    b
}

// ---------------------------------------------------------------- modulation

mod gmsk;
pub use gmsk::*;

mod fcch;
pub use fcch::*;

mod demod;
pub use demod::*;

#[cfg(test)]
mod tests;
