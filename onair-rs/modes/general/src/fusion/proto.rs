// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Yaesu System Fusion (C4FM) air interface (port of `core/src/fusion/fusion_proto.cpp`), written from Yaesu's public "Amateur Radio
//! Digital Specs" (revision 1.01): a frame is 100 ms = 960 bits = 480 dibits at 4800 symbols/s: the frame sync (40 bits, D471C9634D),
//! the FICH (200 bits) and a 720 bit payload. FICH: 32 bits + CRC-16 in four Golay (24,12) words, K=5 rate 1/2 code, dibit
//! interleaver. DCH units: 20 bytes in 360 bits or 10 bytes in 200 bits (V/D mode 2), PN9 whitening and CRC. V/D mode 2 voice:
//! 49 bits in 104 (the first 27 three times). The layout is bit-identical to what MMDVMHost writes (tested in the C++ app).

use std::sync::OnceLock;

pub const SYNC_WORD: u64 = 0xD4_71C9_634D;
pub const FRAME_BITS: usize = 960;
pub const FRAME_DIBITS: usize = 480;
pub const SYNC_DIBITS: usize = 20;

/// Dibit to symbol level (Table 3-1): 00 = +1, 01 = +3, 10 = -1, 11 = -3.
pub fn dibit_level(d: u8) -> i8 {
    match d & 3 {
        0 => 1,
        1 => 3,
        2 => -1,
        _ => -3,
    }
}
pub fn level_dibit(l: i8) -> u8 {
    match l {
        1 => 0,
        3 => 1,
        -1 => 2,
        _ => 3,
    }
}

pub fn sync_levels() -> [i8; SYNC_DIBITS] {
    let mut o = [0i8; SYNC_DIBITS];
    for (i, v) in o.iter_mut().enumerate() {
        *v = dibit_level(((SYNC_WORD >> (38 - 2 * i)) & 3) as u8);
    }
    o
}

/// Written in rows of `row_len` items of `unit` values, read by columns (or back).
fn ilv<T: Copy + Default>(inp: &[T], row_len: usize, unit: usize, inverse: bool) -> Vec<T> {
    let items = inp.len() / unit;
    if row_len == 0 || !items.is_multiple_of(row_len) {
        return inp.to_vec();
    }
    let depth = items / row_len;
    let mut out = vec![T::default(); inp.len()];
    for k in 0..items {
        let src = (k % depth) * row_len + k / depth;
        let (a, b) = if inverse { (k, src) } else { (src, k) };
        for u in 0..unit {
            out[b * unit + u] = inp[a * unit + u];
        }
    }
    out
}

fn put_bits(out: &mut Vec<u8>, v: u32, n: usize) {
    for b in (0..n).rev() {
        out.push(((v >> b) & 1) as u8);
    }
}
fn get_bits(p: &[u8]) -> u32 {
    p.iter().fold(0, |v, &b| (v << 1) | u32::from(b & 1))
}
fn bytes_to_bits(p: &[u8], out: &mut Vec<u8>) {
    for &x in p {
        for b in (0..8).rev() {
            out.push((x >> b) & 1);
        }
    }
}
fn bits_to_bytes(bits: &[u8], out: &mut [u8]) {
    out.iter_mut().for_each(|v| *v = 0);
    for (i, &b) in bits.iter().enumerate() {
        if b != 0 && i / 8 < out.len() {
            out[i / 8] |= 0x80 >> (i % 8);
        }
    }
}

/// x^16 + x^12 + x^5 + 1, start 0, MSB first, inverted.
pub fn crc16(bits: &[u8]) -> u16 {
    let mut c: u16 = 0;
    for &b in bits {
        let fb = ((c >> 15) & 1) ^ u16::from(b & 1);
        c <<= 1;
        if fb != 0 {
            c ^= 0x1021;
        }
    }
    !c
}

fn golay23(d: u16) -> u32 {
    let mut r = u32::from(d) << 11;
    for b in (11..=22).rev() {
        if r & (1 << b) != 0 {
            r ^= 0xC75 << (b - 11);
        }
    }
    (u32::from(d) << 11) | (r & 0x7FF)
}

pub fn golay24(d: u16) -> u32 {
    let c = golay23(d & 0xFFF);
    (c << 1) | (c.count_ones() & 1)
}

/// The nearest codeword within 3 errors: (data, errors).
pub fn golay24_decode(w: u32) -> Option<(u16, u32)> {
    static T: OnceLock<Vec<u32>> = OnceLock::new();
    let t = T.get_or_init(|| (0..4096u16).map(golay24).collect());
    let mut best = (99, 0usize);
    for (i, &c) in t.iter().enumerate() {
        let d = ((w ^ c) & 0xFF_FFFF).count_ones();
        if d < best.0 {
            best = (d, i);
        }
    }
    (best.0 <= 3).then_some((best.1 as u16, best.0))
}

/// Rate 1/2, K=5, G1 = 1 + x^3 + x^4, G2 = 1 + x + x^2 + x^4.
pub fn conv_encode(inp: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(inp.len() * 2);
    let mut h = [0u8; 5];
    for &b in inp {
        h[0] = b & 1;
        out.push(h[0] ^ h[3] ^ h[4]);
        out.push(h[0] ^ h[1] ^ h[2] ^ h[4]);
        for k in (1..5).rev() {
            h[k] = h[k - 1];
        }
    }
    out
}

/// Soft Viterbi (positive = a 1): the bits (tail included) and the coded bits that disagree with the re-encoded path.
pub fn conv_decode_soft(soft: &[f32]) -> (Vec<u8>, u32) {
    let n = soft.len() / 2;
    const INF: f32 = 1e30;
    let mut pm = [INF; 16];
    pm[0] = 0.0;
    let mut from = vec![[0u8; 16]; n];
    let mut inp = vec![[0u8; 16]; n];
    for t in 0..n {
        let mut npm = [INF; 16];
        let (a, b) = (soft[2 * t], soft[2 * t + 1]);
        for s in 0..16usize {
            if pm[s] >= INF {
                continue;
            }
            for u in 0..2usize {
                let (h1, h2, h3, h4) = (s & 1, (s >> 1) & 1, (s >> 2) & 1, (s >> 3) & 1);
                let o1 = u ^ h3 ^ h4;
                let o2 = u ^ h1 ^ h2 ^ h4;
                let m = pm[s] + if o1 != 0 { -a } else { a } + if o2 != 0 { -b } else { b };
                let ns = ((s << 1) | u) & 15;
                if m < npm[ns] {
                    npm[ns] = m;
                    from[t][ns] = s as u8;
                    inp[t][ns] = u as u8;
                }
            }
        }
        pm = npm;
    }
    let mut out = vec![0u8; n];
    let mut s = 0usize;
    for t in (0..n).rev() {
        out[t] = inp[t][s];
        s = from[t][s] as usize;
    }
    let re = conv_encode(&out);
    let err = re
        .iter()
        .zip(soft)
        .filter(|(r, s)| (**s > 0.0) != (**r != 0))
        .count() as u32;
    (out, err)
}

/// PN(9,5), register 111001001, restarted per unit.
pub fn whiten(bits: &mut [u8]) {
    let mut s = [1u8, 0, 0, 1, 0, 0, 1, 1, 1];
    for b in bits.iter_mut() {
        *b ^= s[0];
        let fb = s[0] ^ s[4];
        for k in 0..8 {
            s[k] = s[k + 1];
        }
        s[8] = fb;
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fich {
    /// Frame type: 0 header, 1 communication, 2 terminator, 3 test.
    pub fi: u8,
    /// Callsign information (2: callsigns 1, 2 and 3).
    pub cs: u8,
    /// Call mode: 0 group / CQ, 3 individual.
    pub cm: u8,
    pub bn: u8,
    pub bt: u8,
    pub fn_: u8,
    pub ft: u8,
    /// Message routing: 0 direct, 1 downlink (uplink idle), 2 downlink (uplink busy).
    pub mr: u8,
    pub voip: u8,
    /// Data type: 0 V/D mode 1, 1 data FR, 2 V/D mode 2, 3 voice FR.
    pub dt: u8,
    pub sql_off: u8,
    pub sql_code: u8,
}

impl Default for Fich {
    fn default() -> Self {
        Fich {
            fi: 1,
            cs: 2,
            cm: 0,
            bn: 0,
            bt: 0,
            fn_: 0,
            ft: 0,
            mr: 0,
            voip: 0,
            dt: 0,
            sql_off: 0,
            sql_code: 0,
        }
    }
}

pub fn fich_pack(f: &Fich) -> u32 {
    (u32::from(f.fi & 3) << 30)
        | (u32::from(f.cs & 3) << 28)
        | (u32::from(f.cm & 3) << 26)
        | (u32::from(f.bn & 3) << 24)
        | (u32::from(f.bt & 3) << 22)
        | (u32::from(f.fn_ & 7) << 19)
        | (u32::from(f.ft & 7) << 16)
        | (u32::from(f.mr & 7) << 11)
        | (u32::from(f.voip & 1) << 10)
        | (u32::from(f.dt & 3) << 8)
        | (u32::from(f.sql_off & 1) << 7)
        | u32::from(f.sql_code & 127)
}

pub fn fich_unpack(w: u32) -> Fich {
    Fich {
        fi: ((w >> 30) & 3) as u8,
        cs: ((w >> 28) & 3) as u8,
        cm: ((w >> 26) & 3) as u8,
        bn: ((w >> 24) & 3) as u8,
        bt: ((w >> 22) & 3) as u8,
        fn_: ((w >> 19) & 7) as u8,
        ft: ((w >> 16) & 7) as u8,
        mr: ((w >> 11) & 7) as u8,
        voip: ((w >> 10) & 1) as u8,
        dt: ((w >> 8) & 3) as u8,
        sql_off: ((w >> 7) & 1) as u8,
        sql_code: (w & 127) as u8,
    }
}

pub fn fich_encode(f: &Fich) -> Vec<u8> {
    let mut b = Vec::new();
    put_bits(&mut b, fich_pack(f), 32);
    let c = crc16(&b);
    put_bits(&mut b, u32::from(c), 16);
    let mut g = Vec::new();
    for i in 0..4 {
        put_bits(
            &mut g,
            golay24(get_bits(&b[12 * i..12 * i + 12]) as u16),
            24,
        );
    }
    g.extend_from_slice(&[0; 4]);
    ilv(&conv_encode(&g), 5, 2, false)
}

/// The FICH from 200 soft values; None when a Golay word or the CRC fails. Also the corrected bit count.
pub fn fich_decode(soft: &[f32]) -> Option<(Fich, u32)> {
    let (g, mut fixes) = conv_decode_soft(&ilv(&soft[..200], 5, 2, true));
    let mut d = Vec::new();
    for i in 0..4 {
        let (v, e) = golay24_decode(get_bits(&g[24 * i..24 * i + 24]))?;
        fixes += e;
        put_bits(&mut d, u32::from(v), 12);
    }
    if u32::from(crc16(&d[..32])) != get_bits(&d[32..48]) {
        return None;
    }
    Some((fich_unpack(get_bits(&d[..32])), fixes))
}

pub fn dch_encode(bytes: &[u8]) -> Vec<u8> {
    let mut b = Vec::new();
    bytes_to_bits(bytes, &mut b);
    whiten(&mut b);
    let c = crc16(&b);
    put_bits(&mut b, u32::from(c), 16);
    b.extend_from_slice(&[0; 4]);
    ilv(
        &conv_encode(&b),
        if bytes.len() == 20 { 9 } else { 5 },
        2,
        false,
    )
}

/// A DCH unit from its soft values (360 for 20 bytes, 200 for 10); None when the CRC fails.
pub fn dch_decode(soft: &[f32]) -> Option<Vec<u8>> {
    let nbytes = if soft.len() == 360 { 20 } else { 10 };
    let rows = if nbytes == 20 { 9 } else { 5 };
    let (d, _) = conv_decode_soft(&ilv(soft, rows, 2, true));
    let n = nbytes * 8;
    if d.len() < n + 16 || u32::from(crc16(&d[..n])) != get_bits(&d[n..n + 16]) {
        return None;
    }
    let mut w = d[..n].to_vec();
    whiten(&mut w);
    let mut out = vec![0u8; nbytes];
    bits_to_bytes(&w, &mut out);
    Some(out)
}

mod frame;
pub use frame::*;

mod text;
pub use text::*;

#[cfg(test)]
mod tests;
