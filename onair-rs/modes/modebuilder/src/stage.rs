// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The bit stages: bytes and bits, line codes (NRZ, NRZI, Manchester, differential Manchester,
//! Miller, 4b5b, 8b10b), the scramblers, the block interleaver, HDLC bit stuffing, Walsh coding,
//! the generic CRC and the coded frame body. Port of core/src/modebuilder/bits.cpp and the Walsh
//! part of ofdm.cpp.

use crate::def::{CrcModel, Definition, LenMode, Line, Scrambler};
use crate::fec;

pub fn bytes_to_bits(bytes: &[u8], lsb: bool) -> Vec<u8> {
    let mut b = Vec::with_capacity(bytes.len() * 8);
    for &v in bytes {
        for k in 0..8 {
            b.push((v >> if lsb { k } else { 7 - k }) & 1);
        }
    }
    b
}

/// Whole bytes only.
pub fn bits_to_bytes(bits: &[u8], lsb: bool) -> Vec<u8> {
    bits.chunks_exact(8)
        .map(|c| {
            let mut v = 0u8;
            for (k, &b) in c.iter().enumerate() {
                if b & 1 != 0 {
                    v |= 1 << if lsb { k } else { 7 - k };
                }
            }
            v
        })
        .collect()
}

// 4B5B (FDDI / 100BASE-TX) data codes, nibble 0..F, the leftmost bit sent first
const K4B5B: [u8; 16] = [
    0x1E, 0x09, 0x14, 0x15, 0x0A, 0x0B, 0x0E, 0x0F, 0x12, 0x13, 0x16, 0x17, 0x1A, 0x1B, 0x1C, 0x1D,
];
// 8b/10b (IEEE 802.3 clause 36) data codes: 5b/6b for RD- and RD+, abcdei with a the highest bit
const K6B_MINUS: [u8; 32] = [
    0x27, 0x1D, 0x2D, 0x31, 0x35, 0x29, 0x19, 0x38, 0x39, 0x25, 0x15, 0x34, 0x0D, 0x2C, 0x1C, 0x17,
    0x1B, 0x23, 0x13, 0x32, 0x0B, 0x2A, 0x1A, 0x3A, 0x33, 0x26, 0x16, 0x36, 0x0E, 0x2E, 0x1E, 0x2B,
];
const K6B_PLUS: [u8; 32] = [
    0x18, 0x22, 0x12, 0x31, 0x0A, 0x29, 0x19, 0x07, 0x06, 0x25, 0x15, 0x34, 0x0D, 0x2C, 0x1C, 0x28,
    0x24, 0x23, 0x13, 0x32, 0x0B, 0x2A, 0x1A, 0x05, 0x0C, 0x26, 0x16, 0x09, 0x0E, 0x11, 0x21, 0x14,
];
// 3b/4b, fghj with f the highest bit; index 8 is the alternate A7
const K4B_MINUS: [u8; 9] = [0x0B, 0x09, 0x05, 0x0C, 0x0D, 0x0A, 0x06, 0x0E, 0x07];
const K4B_PLUS: [u8; 9] = [0x04, 0x09, 0x05, 0x03, 0x02, 0x0A, 0x06, 0x01, 0x08];

struct Rev {
    six: [i8; 64],
    four: [i8; 16],
    five: [i8; 32],
}

const fn make_rev() -> Rev {
    let mut r = Rev {
        six: [-1; 64],
        four: [-1; 16],
        five: [-1; 32],
    };
    let mut i = 0;
    while i < 32 {
        r.six[K6B_MINUS[i] as usize] = i as i8;
        r.six[K6B_PLUS[i] as usize] = i as i8;
        i += 1;
    }
    let mut i = 0;
    while i < 9 {
        r.four[K4B_MINUS[i] as usize] = (i & 7) as i8;
        r.four[K4B_PLUS[i] as usize] = (i & 7) as i8;
        i += 1;
    }
    r.four[0x07] = 7;
    r.four[0x08] = 7;
    let mut i = 0;
    while i < 16 {
        r.five[K4B5B[i] as usize] = i as i8;
        i += 1;
    }
    r
}

static REV: Rev = make_rev();

fn push(out: &mut Vec<u8>, code: u32, n: u32) {
    for k in (0..n).rev() {
        out.push(((code >> k) & 1) as u8);
    }
}

fn take(c: &[u8], at: usize, n: usize) -> usize {
    c[at..at + n]
        .iter()
        .fold(0usize, |v, &b| (v << 1) | usize::from(b & 1))
}

pub fn line_encode(bits: &[u8], l: Line, toggle_on: u8) -> Vec<u8> {
    let mut o = Vec::with_capacity(bits.len() * 2);
    match l {
        Line::Nrz => return bits.to_vec(),
        Line::Nrzi => {
            let mut lv = 0u8;
            for &b in bits {
                if b & 1 == toggle_on {
                    lv ^= 1;
                }
                o.push(lv);
            }
        }
        Line::Manchester | Line::ManchesterThomas => {
            let inv = u8::from(l == Line::ManchesterThomas);
            for &b in bits {
                let x = (b & 1) ^ inv;
                o.push(1 - x);
                o.push(x);
            }
        }
        Line::DiffManchester => {
            let mut lv = 0u8;
            for &b in bits {
                if b & 1 == 0 {
                    lv ^= 1;
                }
                o.push(lv);
                lv ^= 1;
                o.push(lv);
            }
        }
        Line::Miller => {
            let mut lv = 0u8;
            let mut prev = 1u8;
            for &b in bits {
                if b & 1 != 0 {
                    o.push(lv);
                    lv ^= 1;
                    o.push(lv);
                } else {
                    if prev == 0 {
                        lv ^= 1;
                    }
                    o.push(lv);
                    o.push(lv);
                }
                prev = b & 1;
            }
        }
        Line::B4b5 => {
            for ch in bits.chunks(4) {
                let mut nib = 0usize;
                for k in 0..4 {
                    nib = (nib << 1) | usize::from(ch.get(k).copied().unwrap_or(0) & 1);
                }
                push(&mut o, u32::from(K4B5B[nib]), 5);
            }
        }
        Line::B8b10 => {
            let mut rd: i32 = -1;
            for ch in bits.chunks(8) {
                let mut v = 0usize; // the first bit is A (the least significant)
                for (k, &b) in ch.iter().enumerate() {
                    if b & 1 != 0 {
                        v |= 1 << k;
                    }
                }
                let x = v & 31;
                let y = v >> 5;
                let six = if rd < 0 { K6B_MINUS[x] } else { K6B_PLUS[x] };
                push(&mut o, u32::from(six), 6);
                if six.count_ones() != 3 {
                    rd = -rd;
                }
                let mut idx = y;
                if y == 7
                    && ((rd < 0 && matches!(x, 17 | 18 | 20))
                        || (rd > 0 && matches!(x, 11 | 13 | 14)))
                {
                    idx = 8;
                }
                let four = if rd < 0 {
                    K4B_MINUS[idx]
                } else {
                    K4B_PLUS[idx]
                };
                push(&mut o, u32::from(four), 4);
                if four.count_ones() != 2 {
                    rd = -rd;
                }
            }
        }
    }
    o
}

/// The alignments a decoder has to try.
pub fn line_phases(l: Line) -> usize {
    match l {
        Line::Nrz | Line::Nrzi => 1,
        Line::B4b5 => 5,
        Line::B8b10 => 10,
        _ => 2,
    }
}

/// Chips per bit.
pub fn line_expansion(l: Line) -> f64 {
    match l {
        Line::Nrz | Line::Nrzi => 1.0,
        Line::B4b5 | Line::B8b10 => 1.25,
        _ => 2.0,
    }
}

/// Decode chips from `phase` on; `pos[i]` is the chip index where decoded bit i starts.
pub fn line_decode(
    c: &[u8],
    l: Line,
    toggle_on: u8,
    phase: usize,
    pos: &mut Vec<usize>,
) -> Vec<u8> {
    let mut o = Vec::with_capacity(c.len());
    pos.clear();
    let ph = phase;
    match l {
        Line::Nrz => {
            for (i, &b) in c.iter().enumerate().skip(ph) {
                o.push(b & 1);
                pos.push(i);
            }
        }
        Line::Nrzi => {
            let mut prev = if ph > 0 && ph <= c.len() {
                c[ph - 1] & 1
            } else {
                0
            };
            for (i, &b) in c.iter().enumerate().skip(ph) {
                let cur = b & 1;
                o.push(if cur != prev {
                    toggle_on
                } else {
                    1 - toggle_on
                });
                prev = cur;
                pos.push(i);
            }
        }
        Line::Manchester | Line::ManchesterThomas => {
            let inv = u8::from(l == Line::ManchesterThomas);
            let mut i = ph;
            while i + 1 < c.len() {
                o.push((c[i + 1] & 1) ^ inv);
                pos.push(i);
                i += 2;
            }
        }
        Line::DiffManchester => {
            let mut i = ph;
            while i + 1 < c.len() {
                let p = if i > 0 { c[i - 1] & 1 } else { 0 };
                o.push(u8::from(c[i] & 1 == p));
                pos.push(i);
                i += 2;
            }
        }
        Line::Miller => {
            let mut i = ph;
            while i + 1 < c.len() {
                o.push(u8::from(c[i] & 1 != c[i + 1] & 1));
                pos.push(i);
                i += 2;
            }
        }
        Line::B4b5 => {
            let mut i = ph;
            while i + 5 <= c.len() {
                let nib = REV.five[take(c, i, 5)].max(0) as u8;
                for k in (0..4).rev() {
                    o.push((nib >> k) & 1);
                    pos.push(i);
                }
                i += 5;
            }
        }
        Line::B8b10 => {
            let mut i = ph;
            while i + 10 <= c.len() {
                let x = REV.six[take(c, i, 6)].max(0) as usize;
                let y = REV.four[take(c, i + 6, 4)].max(0) as usize;
                let v = x | (y << 5);
                for k in 0..8 {
                    o.push(((v >> k) & 1) as u8);
                    pos.push(i);
                }
                i += 10;
            }
        }
    }
    o
}

/// Scramble (or descramble) in place.
pub fn scramble(bits: &mut [u8], d: &Definition, encode: bool) {
    if d.scrambler == Scrambler::None || d.taps.is_empty() {
        return;
    }
    let len = d.taps.iter().copied().max().unwrap_or(1).min(63);
    let mask = (1u64 << len) - 1;
    let mut r = u64::from(d.seed) & mask;
    for b in bits.iter_mut() {
        let mut s = 0u64;
        for &t in &d.taps {
            s ^= (r >> (t - 1)) & 1;
        }
        let inp = u64::from(*b & 1);
        let out = inp ^ s;
        r = match d.scrambler {
            Scrambler::Additive => ((r << 1) | s) & mask,
            // self-synchronising: the register holds the scrambled bits
            _ => ((r << 1) | if encode { out } else { inp }) & mask,
        };
        *b = out as u8;
    }
}

/// Block interleaver: written row by row, sent column by column; a short last block is as it is.
pub fn interleave(bits: &mut [u8], rows: usize, cols: usize, forward: bool) {
    if rows == 0 || cols == 0 {
        return;
    }
    let blk = rows * cols;
    let mut t = vec![0u8; blk];
    for chunk in bits.chunks_exact_mut(blk) {
        for r in 0..rows {
            for c in 0..cols {
                if forward {
                    t[c * rows + r] = chunk[r * cols + c];
                } else {
                    t[r * cols + c] = chunk[c * rows + r];
                }
            }
        }
        chunk.copy_from_slice(&t);
    }
}

/// HDLC bit stuffing: a 0 after five 1s.
pub fn hdlc_stuff(bits: &[u8]) -> Vec<u8> {
    let mut o = Vec::with_capacity(bits.len() + bits.len() / 5 + 1);
    let mut run = 0;
    for &b in bits {
        o.push(b & 1);
        if b & 1 != 0 {
            run += 1;
            if run == 5 {
                o.push(0);
                run = 0;
            }
        } else {
            run = 0;
        }
    }
    o
}

/// k bits (zero padded) -> one of 2^k Walsh-Hadamard code words of 2^k chips.
pub fn walsh_encode(bits: &[u8], k: u32) -> Vec<u8> {
    let n = 1usize << k;
    let mut out = Vec::with_capacity((bits.len() / k as usize + 1) * n);
    for ch in bits.chunks(k as usize) {
        let mut v = 0usize;
        for i in 0..k as usize {
            v = (v << 1) | usize::from(ch.get(i).copied().unwrap_or(0) & 1);
        }
        for j in 0..n {
            out.push(((v & j).count_ones() & 1) as u8);
        }
    }
    out
}

/// The largest fast Walsh transform output per code word.
pub fn walsh_decode(chips: &[u8], k: u32, n_bits: usize) -> Vec<u8> {
    let n = 1usize << k;
    let mut out = Vec::with_capacity(n_bits + k as usize);
    let mut w = vec![0i32; n];
    for cw in chips.chunks_exact(n) {
        if out.len() >= n_bits {
            break;
        }
        for (j, &c) in cw.iter().enumerate() {
            w[j] = if c & 1 != 0 { -1 } else { 1 };
        }
        let mut h = 1;
        while h < n {
            let mut i = 0;
            while i < n {
                for j in i..i + h {
                    let (a, b) = (w[j], w[j + h]);
                    w[j] = a + b;
                    w[j + h] = a - b;
                }
                i += h << 1;
            }
            h <<= 1;
        }
        let mut best = 0;
        for v in 1..n {
            if w[v] > w[best] {
                best = v;
            }
        }
        for b in (0..k).rev() {
            out.push(((best >> b) & 1) as u8);
        }
    }
    out.resize(n_bits, 0);
    out
}

/// Coded bits for `data_bits` of frame.
pub fn coded_bits(d: &Definition, data_bits: usize) -> usize {
    fec::coded_bits(d, data_bits)
}

/// Channel bits after the Walsh stage (= coded bits when it is off).
pub fn chip_bits(d: &Definition, cb: usize) -> usize {
    if d.walsh_k < 2 {
        cb
    } else {
        cb.div_ceil(d.walsh_k as usize) << d.walsh_k
    }
}

/// The coded body of a frame as sent after the sync word.
pub fn frame_body(d: &Definition, frame: &[u8]) -> Vec<u8> {
    let bits = bytes_to_bits(frame, d.lsb_first);
    let mut body = if d.len_mode == LenMode::EndFlag {
        let mut b = if d.bit_stuffing {
            hdlc_stuff(&bits)
        } else {
            bits
        };
        b.extend(d.flag.to_bits());
        b
    } else {
        let mut b = fec::encode(d, &bits);
        interleave(&mut b, d.il_rows, d.il_cols, true);
        b
    };
    scramble(&mut body, d, true);
    if d.walsh_k >= 2 {
        body = walsh_encode(&body, d.walsh_k);
    }
    body
}

/// The generic CRC (any width 1..32, reflected or not).
pub fn crc_compute(m: &CrcModel, data: &[u8]) -> u32 {
    let w = m.width.clamp(1, 32);
    let mask: u64 = if w >= 32 {
        0xFFFF_FFFF
    } else {
        (1u64 << w) - 1
    };
    let mut crc = u64::from(m.init) & mask;
    for &b0 in data {
        let b = if m.refin { b0.reverse_bits() } else { b0 };
        for k in (0..8).rev() {
            let bit = u64::from((b >> k) & 1);
            let top = (crc >> (w - 1)) & 1;
            crc = (crc << 1) & mask;
            if top ^ bit != 0 {
                crc ^= u64::from(m.poly) & mask;
            }
        }
    }
    if m.refout {
        crc = (crc as u32).reverse_bits() as u64 >> (32 - w);
    }
    ((crc ^ u64::from(m.xorout)) & mask) as u32
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc_check_values() {
        let s = b"123456789";
        let chk = |n: &str, v: u32| {
            let m = crate::def::crc_preset(n).unwrap();
            assert_eq!(crc_compute(&m, s), v, "{n}");
        };
        chk("CRC-8", 0xF4);
        chk("CRC-8/MAXIM", 0xA1);
        chk("CRC-16/CCITT-FALSE", 0x29B1);
        chk("CRC-16/KERMIT", 0x2189);
        chk("CRC-16/X-25", 0x906E);
        chk("CRC-16/ARC", 0xBB3D);
        chk("CRC-16/MODBUS", 0x4B37);
        chk("CRC-16/DNP", 0xEA82);
        chk("CRC-24/OPENPGP", 0x21CF02);
        chk("CRC-32", 0xCBF43926);
        chk("CRC-32C", 0xE3069283);
        chk("CRC-32/BZIP2", 0xFC891918);
    }

    #[test]
    fn line_codes_round_trip() {
        let bits: Vec<u8> = (0..80u32)
            .map(|i| ((i * 7 + i / 3) % 3 == 0) as u8)
            .collect();
        for l in [
            Line::Nrz,
            Line::Nrzi,
            Line::Manchester,
            Line::ManchesterThomas,
            Line::DiffManchester,
            Line::Miller,
            Line::B4b5,
            Line::B8b10,
        ] {
            for t in 0..2 {
                let c = line_encode(&bits, l, t);
                let mut pos = Vec::new();
                let back = line_decode(&c, l, t, 0, &mut pos);
                // the first bit of NRZI / differential codes depends on the level before it
                let skip = usize::from(matches!(l, Line::Nrzi | Line::DiffManchester));
                assert_eq!(&back[skip..bits.len()], &bits[skip..], "{l:?}");
            }
        }
    }

    #[test]
    fn walsh_and_interleave() {
        let bits: Vec<u8> = (0..30).map(|i| (i % 3 == 1) as u8).collect();
        let mut c = walsh_encode(&bits, 3);
        c[5] ^= 1;
        assert_eq!(walsh_decode(&c, 3, 30), bits);
        let mut x = bits.clone();
        interleave(&mut x, 4, 7, true);
        interleave(&mut x, 4, 7, false);
        assert_eq!(x, bits);
    }
}
