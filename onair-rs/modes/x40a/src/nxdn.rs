// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The NXDN coded channels the DCR receiver needs (SACCH and FACCH1), the PN9 whitening and the frame sync word: a copy of the parts
//! of `rust/onair_nxdn` (chan.rs, crc.rs, lich.rs) that DCR shares with NXDN48, so this crate does not depend on the `rust/` workspace.
//! K = 5 convolutional code (G1 = 1 + D^3 + D^4, G2 = 1 + D + D^2 + D^4), puncturing, block interleaving, soft Viterbi, CRC check.

pub const FRAME_SYM: usize = 192;
pub const FSW_SYM: usize = 10;
pub const PAYLOAD_SYM: usize = 182;
/// The frame sync word 0xCDF59 as symbols.
pub const FSW: [i32; FSW_SYM] = [-3, 1, -3, 3, -3, -3, 3, 3, -1, 3];

/// A dibit as a symbol: 01 +3, 00 +1, 10 -1, 11 -3.
pub fn dibit_to_sym(d: u8) -> i8 {
    match d & 3 {
        1 => 3,
        0 => 1,
        2 => -1,
        _ => -3,
    }
}

/// The PN9 scrambler bits (x^9 + x^5 + 1, seed 0xE4).
pub fn pn9(out: &mut [u8]) {
    let mut r: u32 = 0xE4;
    for o in out.iter_mut() {
        *o = (r & 1) as u8;
        let b = ((r >> 4) ^ r) & 1;
        r = (r >> 1) | (b << 8);
    }
}

fn crc_gen(bits: &[u8], w: u32, poly: u32, init: u32) -> u32 {
    let mask = (1u32 << w) - 1;
    let mut c = init & mask;
    for &b in bits {
        let a = (b as u32 & 1) ^ (c >> (w - 1));
        c = (c << 1) & mask;
        if a != 0 {
            c ^= poly;
        }
    }
    c
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Ch {
    /// 26 bits + CRC-6
    Sacch,
    /// 80 bits + CRC-12
    Facch1,
}

struct Spec {
    info: usize,
    crc: usize,
    rows: usize,
    cols: usize,
    punct: &'static [u8],
}
const PUN_SACCH: [u8; 12] = [1, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1, 0];
const PUN_FACCH: [u8; 4] = [1, 0, 1, 1];
const MAXN: usize = 96;
const MAXL: usize = 144;

fn spec(c: Ch) -> Spec {
    match c {
        Ch::Sacch => Spec {
            info: 26,
            crc: 6,
            rows: 12,
            cols: 5,
            punct: &PUN_SACCH,
        },
        Ch::Facch1 => Spec {
            info: 80,
            crc: 12,
            rows: 16,
            cols: 9,
            punct: &PUN_FACCH,
        },
    }
}

fn crc_of(c: Ch, b: &[u8]) -> u32 {
    match c {
        Ch::Sacch => crc_gen(b, 6, 0x27, 0x3F),
        Ch::Facch1 => crc_gen(b, 12, 0x80F, 0xFFF),
    }
}

fn conv_encode(inp: &[u8], out: &mut [u8]) {
    let mut s: u32 = 0;
    for (i, &x) in inp.iter().enumerate() {
        let b = (x & 1) as u32;
        out[2 * i] = (b ^ ((s >> 2) & 1) ^ ((s >> 3) & 1)) as u8;
        out[2 * i + 1] = (b ^ (s & 1) ^ ((s >> 1) & 1) ^ ((s >> 3) & 1)) as u8;
        s = ((s << 1) | b) & 15;
    }
}

fn viterbi(soft: &[f32], out: &mut [u8]) {
    let n = out.len();
    let mut pm = [-1e9f32; 16];
    pm[0] = 0.0;
    let mut nm = [0f32; 16];
    let mut dec = [0u16; MAXN];
    for i in 0..n {
        let (a, b) = (soft[2 * i], soft[2 * i + 1]);
        let mut d: u16 = 0;
        for ns in 0..16usize {
            let bit = ns & 1;
            let (mut best, mut bp) = (-2e9f32, 0usize);
            for hi in 0..2usize {
                let s = (ns >> 1) | (hi << 3);
                let g1 = bit ^ ((s >> 2) & 1) ^ ((s >> 3) & 1);
                let g2 = bit ^ (s & 1) ^ ((s >> 1) & 1) ^ ((s >> 3) & 1);
                let m = pm[s] + if g1 != 0 { a } else { -a } + if g2 != 0 { b } else { -b };
                if m > best {
                    best = m;
                    bp = hi;
                }
            }
            nm[ns] = best;
            if bp != 0 {
                d |= 1 << ns;
            }
        }
        dec[i] = d;
        pm = nm;
    }
    let mut s = 0usize;
    for i in (0..n).rev() {
        out[i] = (s & 1) as u8;
        let hi = ((dec[i] >> s) & 1) as usize;
        s = (s >> 1) | (hi << 3);
    }
}

fn perm(p: &Spec, k: usize) -> usize {
    k / p.cols + p.rows * (k % p.cols)
}

/// `info` (26 or 80 bits, one per byte) -> `air` (60 or 144 bits). None when a buffer is too short.
pub fn encode(c: Ch, info: &[u8], air: &mut [u8]) -> Option<()> {
    let p = spec(c);
    let l = p.rows * p.cols;
    if info.len() < p.info || air.len() < l {
        return None;
    }
    let n = p.info + p.crc + 4;
    let mut u = [0u8; MAXN];
    let mut cod = [0u8; 2 * MAXN];
    let mut pun = [0u8; MAXL];
    for i in 0..p.info {
        u[i] = info[i] & 1;
    }
    let r = crc_of(c, &u[..p.info]);
    for i in 0..p.crc {
        u[p.info + i] = ((r >> (p.crc - 1 - i)) & 1) as u8;
    }
    conv_encode(&u[..n], &mut cod[..2 * n]);
    let mut j = 0;
    for i in 0..2 * n {
        if p.punct[i % p.punct.len()] != 0 {
            pun[j] = cod[i];
            j += 1;
        }
    }
    for (k, a) in air.iter_mut().enumerate().take(l) {
        *a = pun[perm(&p, k)];
    }
    Some(())
}

/// Soft values (positive = 1) -> `info`; Some(channel bit errors) when the CRC holds.
pub fn decode(c: Ch, soft: &[f32], info: &mut [u8]) -> Option<u32> {
    let p = spec(c);
    let l = p.rows * p.cols;
    if soft.len() < l || info.len() < p.info {
        return None;
    }
    let n = p.info + p.crc + 4;
    let mut pun = [0f32; MAXL];
    let mut cod = [0f32; 2 * MAXN];
    for (k, &s) in soft.iter().enumerate().take(l) {
        pun[perm(&p, k)] = s;
    }
    let mut j = 0;
    for i in 0..2 * n {
        if p.punct[i % p.punct.len()] != 0 {
            cod[i] = pun[j];
            j += 1;
        }
    }
    let mut u = [0u8; MAXN];
    viterbi(&cod[..2 * n], &mut u[..n]);
    let r = (0..p.crc).fold(0u32, |r, i| r << 1 | u[p.info + i] as u32);
    info[..p.info].copy_from_slice(&u[..p.info]);
    if crc_of(c, &u[..p.info]) != r {
        return None;
    }
    let mut air = [0u8; MAXL];
    encode(c, &u[..p.info], &mut air[..l])?;
    Some((0..l).filter(|&k| (soft[k] > 0.0) != (air[k] != 0)).count() as u32)
}
