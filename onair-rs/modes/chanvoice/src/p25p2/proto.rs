// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! APCO P25 Phase 2 (TDMA) protocol pieces (a port of `p25p2_proto.cpp`). Receive only.
//!
//! The burst layer follows the decoder of XMC_SDR (P25_P2_Decode): 6000 symbols/s differential QPSK in 12.5 kHz through a 0.35 root
//! raised cosine, 180-dibit bursts of 30 ms, 12 to a 360 ms superframe, each starting with a 40-bit ISCH (the sync word or an
//! I-ISCH (40,9) code word). The DUID is an (8,4) code over dibits 20, 57, 142 and 179. The bursts are scrambled with a 44-bit LFSR
//! seeded from the WACN, system ID and NAC. 4V bursts carry four 72-bit AMBE+2 frames and a quarter of the ESS-B; 2V bursts two
//! frames and the ESS-A parity; the ESS is RS(44,16) over GF(64). The MAC PDUs of SACCH / FACCH bursts use the RS(63,35) code
//! shortened and punctured as read from OP25's p25p2_tdma.cc behaviour (GPL-3), with a CRC-12. The earlier private MAC layout of
//! the C++ program (RS(46,26) / RS(52,30) with a CCITT CRC) is not ported.

pub const SYMBOL_RATE: f64 = 6000.0;
pub const BURST: usize = 180;
pub const ISCH: usize = 20;
pub const SLOTS: usize = 12;
pub const SYNC_WORD: u64 = 0x57_5D57_F7FF;
pub const SCRAMBLE_DIBITS: usize = 10 + SLOTS * BURST;
pub const ROLL_OFF: f64 = 0.35;

pub const DUID_4V: i32 = 0;
pub const DUID_SACCH: i32 = 3;
pub const DUID_2V: i32 = 6;
pub const DUID_FACCH: i32 = 9;
pub const DUID_SACCH_CLEAR: i32 = 12;
pub const DUID_LCCH: i32 = 13;
pub const DUID_FACCH_CLEAR: i32 = 15;
pub const DUID_POS: [usize; 4] = [20, 57, 142, 179];
pub const VOICE_OFF: [usize; 4] = [2, 76, 172, 246];
pub const ESS_B_POS: usize = 94;
pub const ESS_A1_POS: usize = 94;
pub const ESS_A2_POS: usize = 143;
pub const PAYLOAD_DIBITS: usize = BURST - ISCH - 4;
pub const SACCH_AIR_BYTES: usize = 21;
pub const FACCH_AIR_BYTES: usize = 18;

pub fn dibit_step(d: u8) -> i32 {
    [1, 3, -1, -3][usize::from(d & 3)]
}
pub fn step_dibit(s: i32) -> u8 {
    match s {
        3 => 1,
        1 => 0,
        -1 => 2,
        _ => 3,
    }
}

pub fn rrc_impulse(t: f64, a: f64) -> f64 {
    use std::f64::consts::PI;
    let at = a * t;
    if t.abs() < 1e-9 {
        return 1.0 - a + 4.0 * a / PI;
    }
    let q = 1.0 / (4.0 * a);
    if (t - q).abs() < 1e-9 || (t + q).abs() < 1e-9 {
        let r = PI / (4.0 * a);
        return (a / std::f64::consts::SQRT_2)
            * ((1.0 + 2.0 / PI) * r.sin() + (1.0 - 2.0 / PI) * r.cos());
    }
    ((PI * t * (1.0 - a)).sin() + 4.0 * at * (PI * t * (1.0 + a)).cos())
        / (PI * t * (1.0 - 16.0 * at * at))
}

mod isch;
pub use isch::*;

/// The logical channel (0 or 1) of the burst in slot s of the superframe.
pub fn slot_channel(s: usize) -> usize {
    (s & 1) ^ usize::from(s > 9)
}

pub fn scramble_seq(wacn: u32, sys: u32, nac: u32) -> Vec<u8> {
    let mut s: u64 =
        (u64::from(wacn & 0xFFFFF) << 24) | (u64::from(sys & 0xFFF) << 12) | u64::from(nac & 0xFFF);
    let mut seq = vec![0u8; SCRAMBLE_DIBITS];
    for v in seq.iter_mut().skip(10) {
        let mut d = 0u8;
        for _ in 0..2 {
            d = (d << 1) | ((s >> 43) & 1) as u8;
            let b = ((s >> 33) ^ (s >> 19) ^ (s >> 14) ^ (s >> 8) ^ (s >> 3) ^ (s >> 43)) & 1;
            s = ((s << 1) | b) & ((1u64 << 44) - 1);
        }
        *v = d;
    }
    seq
}

pub fn duid_word(duid: i32) -> usize {
    let d = (duid & 15) as i8;
    (0..256)
        .find(|&v: &usize| {
            v >> 4 == d as usize
                && DUID_LOOKUP[v] == d
                && (0..8).all(|b| DUID_LOOKUP[v ^ (1 << b)] == d)
        })
        .unwrap_or(0)
}
pub fn duid_put(duid: i32, b: &mut [u8]) {
    let w = duid_word(duid);
    for (i, &p) in DUID_POS.iter().enumerate() {
        b[p] = ((w >> (6 - 2 * i)) & 3) as u8;
    }
}
pub fn duid_get(b: &[u8]) -> i32 {
    let v = DUID_POS
        .iter()
        .fold(0usize, |v, &p| (v << 2) | usize::from(b[p] & 3));
    i32::from(DUID_LOOKUP[v])
}
pub fn is_duid_pos(i: usize) -> bool {
    DUID_POS.contains(&i)
}

fn burst_bit(b: &[u8], pos: usize) -> u8 {
    let d = b[ISCH + pos / 2];
    if pos & 1 == 1 { d & 1 } else { (d >> 1) & 1 }
}
fn set_burst_bit(b: &mut [u8], pos: usize, v: u8) {
    let d = &mut b[ISCH + pos / 2];
    let m = if pos & 1 == 1 { 1 } else { 2 };
    if v & 1 == 1 {
        *d |= m;
    } else {
        *d &= !m;
    }
}
/// The 72 bits of a voice frame as sent (see [`ambe_frame`] for mbelib's code words).
pub fn voice_get(b: &[u8], off: usize) -> [u8; 72] {
    let mut v = [0u8; 72];
    for (i, x) in v.iter_mut().enumerate() {
        *x = burst_bit(b, off + i);
    }
    v
}
pub fn voice_put(v: &[u8; 72], off: usize, b: &mut [u8]) {
    for (i, &x) in v.iter().enumerate() {
        set_burst_bit(b, off + i, x);
    }
}

pub fn hexbits_put(hex: &[u8], d: &mut [u8]) {
    for (i, &h) in hex.iter().enumerate() {
        for j in 0..3 {
            d[i * 3 + j] = (h >> (4 - 2 * j)) & 3;
        }
    }
}
pub fn hexbits_get(d: &[u8], n: usize) -> Vec<u8> {
    (0..n)
        .map(|i| ((d[i * 3] & 3) << 4) | ((d[i * 3 + 1] & 3) << 2) | (d[i * 3 + 2] & 3))
        .collect()
}

pub const ALG_CLEAR: i32 = 0x80;

/// The ESS (algorithm, key ID, MI) as ESS-B (16 hexbits) and ESS-A (28 parity hexbits).
pub fn ess_encode(alg: i32, key: i32, mi: &[u8; 9]) -> ([u8; 16], [u8; 28]) {
    let mut bits = [0u8; 96];
    for i in 0..8 {
        bits[i] = ((alg >> (7 - i)) & 1) as u8;
    }
    for i in 0..16 {
        bits[8 + i] = ((key >> (15 - i)) & 1) as u8;
    }
    for i in 0..72 {
        bits[24 + i] = (mi[i >> 3] >> (7 - (i & 7))) & 1;
    }
    let mut sym = [0u8; 44];
    for i in 0..16 {
        sym[i] = (0..6).fold(0, |v, b| (v << 1) | bits[i * 6 + b]);
    }
    onair_p25::rs::encode(&mut sym, 44, 16);
    let mut b = [0u8; 16];
    let mut a = [0u8; 28];
    b.copy_from_slice(&sym[..16]);
    a.copy_from_slice(&sym[16..]);
    (b, a)
}

pub struct Ess {
    pub alg: i32,
    pub key: i32,
    pub mi: [u8; 9],
}

pub fn ess_decode(b: &[u8], a: &[u8]) -> Option<Ess> {
    if b.len() < 16 || a.len() < 28 {
        return None;
    }
    let mut sym = [0u8; 44];
    sym[..16].copy_from_slice(&b[..16]);
    sym[16..].copy_from_slice(&a[..28]);
    for s in sym.iter_mut() {
        *s &= 63;
    }
    let (ok, _) = onair_p25::rs::decode(&mut sym, 44, 16);
    if !ok {
        return None;
    }
    let e = &sym;
    let mut alg = (i32::from(e[0]) << 2) | (i32::from(e[1]) >> 4);
    if alg == 0 {
        alg = ALG_CLEAR;
    }
    let key = (i32::from(e[1] & 0x0F) << 12) | (i32::from(e[2]) << 6) | i32::from(e[3]);
    let mut mi = [0u8; 9];
    for g in 0..3 {
        let h = &e[4 + 4 * g..];
        mi[3 * g] = (h[0] << 2) | (h[1] >> 4);
        mi[3 * g + 1] = ((h[1] & 0x0F) << 4) | (h[2] >> 2);
        mi[3 * g + 2] = ((h[2] & 0x03) << 6) | h[3];
    }
    Some(Ess { alg, key, mi })
}

pub fn payload_put(d: &[u8], b: &mut [u8]) {
    let mut k = 0;
    for (i, v) in b.iter_mut().enumerate().take(BURST).skip(ISCH) {
        if k < d.len() && !is_duid_pos(i) {
            *v = d[k];
            k += 1;
        }
    }
}
pub fn payload_get(b: &[u8]) -> [u8; PAYLOAD_DIBITS] {
    let mut d = [0u8; PAYLOAD_DIBITS];
    let mut k = 0;
    for (i, &v) in b.iter().enumerate().take(BURST).skip(ISCH) {
        if !is_duid_pos(i) {
            d[k] = v;
            k += 1;
        }
    }
    d
}

// ------------------------------------------------------------------------------------------------ GF(64), RS(63,35)

mod rs;
pub use rs::*;

mod mac;
pub use mac::*;

mod build;
pub use build::*;

#[cfg(test)]
mod tests;
