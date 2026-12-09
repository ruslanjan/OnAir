// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Eurobalise telegram coding (UNISIG SUBSET-036 issue 4.0.0, clause 4.3 and Annex A / B2).
//!
//! - telegram: 1023 bits (long, 830 user bits) or 341 bits (short, 210 user bits), sent endlessly while the train passes;
//! - 83 / 21 words of 11 bits (10 scrambled user bits through a substitution table), 3 control bits, 12 scrambling bits,
//!   10 extra shaping bits and 85 check bits (g(x) of degree 75 and f(x) of degree 10 for the start position);
//! - the receiver (4.3.4.1) takes a window of n + r bits, requires the parity check, the repeat of the first r bits at
//!   its end, a start position from the f(x) syndrome, and 11-bit words that are all valid.
//!
//! Bit order: the first bit sent is b(n-1). Inversion of all bits is recognised. The SUBSET-026 header and packet
//! layouts are read from the openETCS XML transcription of chapter 7 (protocol reference, THIRD_PARTY.md).

use super::table::WORDS;
use std::sync::LazyLock;

pub const BIT_RATE: f64 = 564_480.0;
pub const FREQ_ZERO_HZ: f64 = 3.951e6;
pub const FREQ_ONE_HZ: f64 = 4.516e6;
pub const LONG: usize = 1023;
pub const SHORT: usize = 341;

/// 11-bit word -> 10-bit block, -1: not valid.
static INV: LazyLock<[i16; 2048]> = LazyLock::new(|| {
    let mut t = [-1i16; 2048];
    for (i, &w) in WORDS.iter().enumerate() {
        t[(w & 0x7FF) as usize] = i as i16;
    }
    t
});

/// Polynomials as u128, bit k = coefficient of x^k.
type Poly = u128;

const fn from_exp(e: &[u32]) -> Poly {
    let mut p = 0u128;
    let mut i = 0;
    while i < e.len() {
        p |= 1u128 << e[i];
        i += 1;
    }
    p
}

const F_LONG: Poly = from_exp(&[10, 9, 7, 6, 4, 3, 2, 1, 0]);
const F_SHORT: Poly = from_exp(&[10, 8, 7, 5, 3, 1, 0]);
const G_LONG: Poly = from_exp(&[
    75, 73, 72, 71, 67, 62, 61, 60, 57, 56, 55, 52, 51, 49, 46, 45, 44, 43, 41, 37, 35, 34, 33, 31,
    30, 28, 26, 24, 21, 17, 16, 15, 13, 12, 11, 9, 4, 1, 0,
]);
const G_SHORT: Poly = from_exp(&[
    75, 72, 71, 70, 69, 68, 66, 65, 64, 63, 60, 55, 54, 49, 47, 46, 45, 44, 43, 42, 41, 39, 38, 37,
    36, 34, 33, 32, 31, 30, 27, 25, 22, 19, 17, 13, 12, 11, 10, 6, 3, 1, 0,
]);

fn poly_f(lng: bool) -> Poly {
    if lng { F_LONG } else { F_SHORT }
}
fn poly_g(lng: bool) -> Poly {
    if lng { G_LONG } else { G_SHORT }
}
fn mul_poly(a: Poly, b: Poly) -> Poly {
    (0..128)
        .filter(|i| (a >> i) & 1 != 0)
        .fold(0, |r, i| r ^ (b << i))
}
fn degree(p: Poly) -> i32 {
    127 - p.leading_zeros() as i32
}
/// r = r * x mod m (deg m = dm).
#[inline]
fn mulx(r: &mut Poly, m: Poly, dm: u32) {
    *r <<= 1;
    if (*r >> dm) & 1 != 0 {
        *r ^= m;
    }
}
fn mod_poly(a: Poly, m: Poly) -> Poly {
    let mut r = a;
    let dm = degree(m);
    let mut i = degree(r);
    while i >= dm {
        r ^= m << (i - dm);
        i = degree(r);
    }
    r
}

fn scramble_seed(b: u16) -> u32 {
    (2_801_775_573u64.wrapping_mul(b as u64) & 0xFFFF_FFFF) as u32
}
const H: u32 = (1 << 31) | (1 << 30) | (1 << 29) | (1 << 27) | (1 << 25) | 1;

fn word_at(t: &[u8], at: usize) -> usize {
    t[at..at + 11]
        .iter()
        .fold(0usize, |w, &b| (w << 1) | (b & 1) as usize)
}

/// SUBSET-026 telegram header (the first 50 user bits) and the first packet id.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Header {
    pub valid: bool,
    pub q_updown: i32,
    pub m_version: i32,
    pub q_media: i32,
    pub n_pig: i32,
    pub n_total: i32,
    pub m_dup: i32,
    pub m_mcount: i32,
    pub nid_c: i32,
    pub nid_bg: i32,
    pub q_link: i32,
    pub first_packet: i32,
}

pub fn parse_header(u: &[u8]) -> Header {
    let mut h = Header {
        first_packet: -1,
        ..Header::default()
    };
    if u.len() < 58 {
        return h;
    }
    let mut p = 0;
    let mut get = |n: usize| {
        let v = u[p..p + n].iter().fold(0i32, |v, &b| (v << 1) | b as i32);
        p += n;
        v
    };
    h.q_updown = get(1);
    h.m_version = get(7);
    h.q_media = get(1);
    h.n_pig = get(3);
    h.n_total = get(3);
    h.m_dup = get(2);
    h.m_mcount = get(8);
    h.nid_c = get(10);
    h.nid_bg = get(14);
    h.q_link = get(1);
    h.first_packet = get(8);
    h.valid = true;
    h
}

mod packets;
pub use packets::*;

/// The header, then NID_PACKET 255 and zeros.
pub fn user_bits_from_header(h: &Header, total: usize) -> Vec<u8> {
    let mut u = Vec::new();
    let mut put = |v: i32, n: i32| {
        for i in (0..n).rev() {
            u.push(((v >> i) & 1) as u8);
        }
    };
    put(h.q_updown, 1);
    put(h.m_version, 7);
    put(h.q_media, 1);
    put(h.n_pig, 3);
    put(h.n_total, 3);
    put(h.m_dup, 2);
    put(h.m_mcount, 8);
    put(h.nid_c, 10);
    put(h.nid_bg, 14);
    put(h.q_link, 1);
    put(
        if h.first_packet >= 0 {
            h.first_packet
        } else {
            255
        },
        8,
    );
    u.resize(total, 0);
    u
}

/// Encoder (the test signal): 830 (long) or 210 (short) user bits; scrambling 0 .. 4095. Tries extra shaping bits until
/// the alphabet conditions hold. Returns n bits, the first sent first; empty when no shaping bits work.
pub fn encode(user: &[u8], lng: bool, scrambling: u16) -> Vec<u8> {
    let (n, m) = if lng { (LONG, 830) } else { (SHORT, 210) };
    let k = m / 10;
    if user.len() != m {
        return Vec::new();
    }
    let mut blk: Vec<i32> = (0..k)
        .map(|i| (0..10).fold(0, |v, j| (v << 1) | user[i * 10 + j] as i32))
        .collect();
    blk[0] = blk.iter().sum::<i32>() & 1023;
    let mut sig = scramble_seed(scrambling & 0xFFF);
    let mut s = vec![0u8; m];
    for i in 0..m {
        let u = (blk[i / 10] >> (9 - i % 10)) & 1;
        let f = (sig >> 31) as i32 ^ u;
        s[i] = f as u8;
        sig = (sig << 1) ^ if f != 0 { H } else { 0 };
    }
    let mut t = vec![0u8; n];
    for i in 0..k {
        let v = (0..10).fold(0usize, |v, j| (v << 1) | s[i * 10 + j] as usize);
        let w = WORDS[v];
        for j in 0..11 {
            t[i * 11 + j] = ((w >> (10 - j)) & 1) as u8;
        }
    }
    let base = n - 110;
    t[base] = 0;
    t[base + 1] = 0;
    t[base + 2] = 1;
    for j in 0..12 {
        t[base + 3 + j] = ((scrambling >> (11 - j)) & 1) as u8;
    }
    if INV[word_at(&t, base)] < 0 {
        return Vec::new();
    }
    let p = mul_poly(poly_f(lng), poly_g(lng));
    let g = poly_g(lng);
    for esb in 0..1024 {
        for j in 0..10 {
            t[base + 15 + j] = ((esb >> (9 - j)) & 1) as u8;
        }
        let mut r: Poly = 0;
        for &b in &t[..n - 85] {
            mulx(&mut r, p, 85);
            r ^= b as u128;
        }
        for _ in 0..85 {
            mulx(&mut r, p, 85);
        }
        r ^= g;
        for i in 0..85 {
            t[n - 85 + i] = ((r >> (84 - i)) & 1) as u8;
        }
        if (base..=n - 11)
            .step_by(11)
            .all(|w| INV[word_at(&t, w)] >= 0)
        {
            return t;
        }
    }
    Vec::new()
}

/// A decoded telegram.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Telegram {
    pub long_fmt: bool,
    pub inverted: bool,
    pub control_bits: i32,
    pub user_bits: Vec<u8>,
    pub scrambling: u16,
    pub shift: usize,
    pub header: Header,
    pub packets: Vec<Packet>,
    pub hex: String,
}

/// Decoder of one window of n + r bits as the receiver of 4.3.4.1 reads it. None when any check fails.
pub fn decode_window(bits: &[u8], lng: bool) -> Option<Telegram> {
    let (n, r0) = if lng { (LONG, 77) } else { (SHORT, 121) };
    if bits.len() < n + r0 {
        return None;
    }
    let r = bits.len() - n;
    let g = poly_g(lng);
    let mut rem: Poly = 0;
    for &b in &bits[..n] {
        mulx(&mut rem, g, 75);
        rem ^= (b & 1) as u128;
    }
    if rem != 0 {
        return None;
    }
    if (0..r).any(|i| bits[i] != bits[n + i]) {
        return None;
    }
    let f = poly_f(lng);
    let mut sy: Poly = 0;
    for &b in &bits[..n] {
        mulx(&mut sy, f, 10);
        sy ^= (b & 1) as u128;
    }
    let key = sy & 1023;
    let mut cur = mod_poly(g, f);
    let mut shift = None;
    for s in 0..n {
        if cur & 1023 == key {
            shift = Some(s);
            break;
        }
        mulx(&mut cur, f, 10);
    }
    let shift = (n - shift?) % n;
    let mut t: Vec<u8> = (0..n).map(|k| bits[(shift + k) % n] & 1).collect();
    if !(0..n / 11).all(|w| INV[word_at(&t, w * 11)] >= 0) {
        return None;
    }
    let base = n - 110;
    let mut out = Telegram {
        long_fmt: lng,
        shift,
        ..Telegram::default()
    };
    if t[base] != 0 {
        for b in t.iter_mut() {
            *b ^= 1;
        }
        out.inverted = true;
    }
    out.control_bits = ((t[base] as i32) << 2) | ((t[base + 1] as i32) << 1) | t[base + 2] as i32;
    if !(t[base + 1] == 0 && t[base + 2] == 1) {
        return None;
    }
    let b = (0..12).fold(0u16, |v, j| (v << 1) | t[base + 3 + j] as u16);
    out.scrambling = b;
    let k = if lng { 83 } else { 21 };
    let m = k * 10;
    let mut sc = vec![0u8; m];
    for i in 0..k {
        let blk = INV[word_at(&t, i * 11)];
        if blk < 0 {
            return None; // inverted words need not be valid
        }
        for j in 0..10 {
            sc[i * 10 + j] = ((blk >> (9 - j)) & 1) as u8;
        }
    }
    let mut sig = scramble_seed(b);
    let mut u = vec![0u8; m];
    for i in 0..m {
        let f1 = sc[i] as u32;
        u[i] = (f1 ^ (sig >> 31)) as u8;
        sig = (sig << 1) ^ if f1 != 0 { H } else { 0 };
    }
    let blocks: Vec<i32> = (0..k)
        .map(|i| (0..10).fold(0, |v, j| (v << 1) | u[i * 10 + j] as i32))
        .collect();
    let orig = (blocks[0] - blocks[1..].iter().sum::<i32>()) & 1023;
    for j in 0..10 {
        u[j] = ((orig >> (9 - j)) & 1) as u8;
    }
    out.header = parse_header(&u);
    out.packets = parse_packets(&u);
    out.hex = u
        .chunks(8)
        .map(|c| {
            let v = (0..8).fold(0u8, |v, j| (v << 1) | c.get(j).copied().unwrap_or(0));
            format!("{v:02X}")
        })
        .collect();
    out.user_bits = u;
    Some(out)
}

mod stream;
pub use stream::*;

#[cfg(test)]
mod tests;
