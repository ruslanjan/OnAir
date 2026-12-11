// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Soft decision decoder of the BPTC (196,96): the rows and the columns of the matrix are decoded in turn, each from the
//! confidence of its bits and from what the other direction found (a turbo product decoder with the max-log rule). It
//! reads blocks that the hard decision decoder of `bptc196_decode` gives up on: about 2 dB weaker signals. The embedded
//! LC (Hamming rows, one parity bit per column) has the same kind of decoder.

use super::{bptc_index, bptc_info_positions};
use crate::bits::bits_to_bytes;
use crate::codes::{checksum5, hamming_parity, Hamming, HAM1393_WORDS, HAM15113_WORDS, HAM16114_WORDS};

/// For each bit of a Hamming word of `n` bits (`soft[0]` is the first bit, above zero for a 0): how much more likely a 0
/// is than a 1 over all the words of the code (the difference of the best word with a 0 there and the best with a 1).
fn word_soft(words: &[u32], n: usize, soft: &[f32; 16], out: &mut [f32; 16]) {
    // the cost of a word is the sum of the soft values of its 1 bits (the lowest cost is the most likely word); it is
    // looked up from the two halves of the word
    let lo_n = n.min(8);
    let hi_n = n - lo_n;
    let mut lo = [0f32; 256];
    let mut hi = [0f32; 256];
    for v in 1..(1usize << lo_n) {
        let b = v.trailing_zeros() as usize;
        lo[v] = lo[v & (v - 1)] + soft[n - 1 - b];
    }
    for v in 1..(1usize << hi_n) {
        let b = v.trailing_zeros() as usize;
        hi[v] = hi[v & (v - 1)] + soft[n - 1 - (b + 8)];
    }
    let mut m0 = [f32::MAX; 16];
    let mut m1 = [f32::MAX; 16];
    for &cw in words {
        let cost = hi[(cw >> 8) as usize] + lo[(cw & 255) as usize];
        for j in 0..n {
            let m = if (cw >> (n - 1 - j)) & 1 != 0 { &mut m1[j] } else { &mut m0[j] };
            if cost < *m {
                *m = cost;
            }
        }
    }
    for j in 0..n {
        out[j] = m1[j] - m0[j];
    }
}

/// True when the hard decisions of `m` are a word of the product code.
fn is_word(m: &[[u8; 15]; 13]) -> bool {
    for c in 0..15 {
        let mut w = 0u32;
        for row in m.iter() {
            w = (w << 1) | u32::from(row[c]);
        }
        if hamming_parity(Hamming::H1393, w >> 4) != (w & 15) {
            return false;
        }
    }
    for row in m.iter() {
        let mut w = 0u32;
        for &x in row.iter() {
            w = (w << 1) | u32::from(x);
        }
        if hamming_parity(Hamming::H15113, w >> 4) != (w & 15) {
            return false;
        }
    }
    true
}

/// How much of what one direction found is passed to the other, per pass (the max-log rule is too sure of itself).
const SHARE: [f32; 8] = [0.4, 0.5, 0.6, 0.7, 0.75, 0.8, 0.8, 0.8];

/// BPTC (196,96) soft decision decoder. `soft[i]` belongs to bit `i` in transmit order: above zero for a 0, below for a
/// 1, the size is the confidence (any scale). Returns the number of bits that differ from the hard decisions, or -1
/// when the passes do not end in a word of the code (`info96` untouched then).
///
/// Unlike the hard decision decoder, this one often finds a word in noise alone (a word is never far: about 30 bits).
/// The block needs a check of its own (a CRC, Reed-Solomon), or the caller takes only a small count of changed bits.
pub fn bptc196_decode_soft(soft: &[f32; 196], info96: &mut [u8; 96]) -> i32 {
    let mut ch = [[0f32; 15]; 13];
    let mut mean = 0.0f32;
    for r in 0..13 {
        for c in 0..15 {
            let v = soft[(bptc_index(r, c) * 181) % 196];
            ch[r][c] = if v.is_finite() { v } else { 0.0 };
            mean += ch[r][c].abs();
        }
    }
    mean /= 195.0;
    if mean <= 0.0 {
        return -1;
    }
    // the three reserved bits in front of the information are sent as 0
    for c in 0..3 {
        ch[0][c] += 4.0 * mean;
    }
    let mut from_rows = [[0f32; 15]; 13];
    let mut from_cols = [[0f32; 15]; 13];
    let mut m = [[0u8; 15]; 13];
    let mut input = [0f32; 16];
    let mut out = [0f32; 16];
    for share in SHARE {
        for c in 0..15 {
            for r in 0..13 {
                input[r] = ch[r][c] + from_rows[r][c];
            }
            word_soft(&HAM1393_WORDS, 13, &input, &mut out);
            for r in 0..13 {
                from_cols[r][c] = share * (out[r] - input[r]);
            }
        }
        for r in 0..13 {
            for c in 0..15 {
                input[c] = ch[r][c] + from_cols[r][c];
            }
            word_soft(&HAM15113_WORDS, 15, &input, &mut out);
            for c in 0..15 {
                from_rows[r][c] = share * (out[c] - input[c]);
            }
        }
        for r in 0..13 {
            for c in 0..15 {
                m[r][c] = u8::from(ch[r][c] + from_rows[r][c] + from_cols[r][c] < 0.0);
            }
        }
        if is_word(&m) {
            let pos = bptc_info_positions();
            for i in 0..96 {
                info96[i] = m[pos[i] / 15][pos[i] % 15];
            }
            let mut changed = 0;
            for r in 0..13 {
                for c in 0..15 {
                    if m[r][c] != u8::from(soft[(bptc_index(r, c) * 181) % 196] < 0.0) {
                        changed += 1;
                    }
                }
            }
            return changed;
        }
    }
    -1
}

/// Embedded LC soft decision decoder: `frag[f][i]` is the soft value of bit `i` of fragment `f` (above zero for a 0).
/// Returns the number of bits that differ from the hard decisions, -1 when the passes do not end in a word of the
/// code (`lc` untouched), -2 when the checksum is wrong (`lc` written). As [`bptc196_decode_soft`] it finds a word in
/// noise too, and the checksum has five bits only: the caller takes a result with many changed bits with care.
pub fn emb_lc_decode_soft(frag: &[[f32; 32]; 4], lc: &mut [u8; 9]) -> i32 {
    let mut ch = [[0f32; 16]; 8];
    for (f, fr) in frag.iter().enumerate() {
        for (i, &x) in fr.iter().enumerate() {
            let s = f * 32 + i;
            ch[s % 8][s / 8] = if x.is_finite() { x } else { 0.0 };
        }
    }
    let mut from_rows = [[0f32; 16]; 8];
    let mut from_cols = [[0f32; 16]; 8];
    let mut m = [[0u8; 16]; 8];
    let mut out = [0f32; 16];
    for share in SHARE {
        // columns: one parity bit over the eight rows (what the other seven say of a bit: the sign of their product,
        // the confidence of the weakest)
        for c in 0..16 {
            let mut neg = false;
            let (mut low, mut low2, mut at) = (f32::MAX, f32::MAX, 0);
            for r in 0..8 {
                let v = ch[r][c] + from_rows[r][c];
                neg ^= v < 0.0;
                if v.abs() < low {
                    low2 = low;
                    low = v.abs();
                    at = r;
                } else if v.abs() < low2 {
                    low2 = v.abs();
                }
            }
            for r in 0..8 {
                let v = ch[r][c] + from_rows[r][c];
                let size = if r == at { low2 } else { low };
                from_cols[r][c] = share * if neg ^ (v < 0.0) { -size } else { size };
            }
        }
        for r in 0..8 {
            let input: [f32; 16] = core::array::from_fn(|c| ch[r][c] + from_cols[r][c]);
            word_soft(&HAM16114_WORDS, 16, &input, &mut out);
            for c in 0..16 {
                from_rows[r][c] = share * (out[c] - input[c]);
            }
        }
        let mut word = true;
        for r in 0..8 {
            let mut w = 0u32;
            for c in 0..16 {
                m[r][c] = u8::from(ch[r][c] + from_rows[r][c] + from_cols[r][c] < 0.0);
                w = (w << 1) | u32::from(m[r][c]);
            }
            word &= hamming_parity(Hamming::H16114, w >> 5) == (w & 31);
        }
        for c in 0..16 {
            word &= (0..8).fold(0, |x, r| x ^ m[r][c]) == 0;
        }
        if !word {
            continue;
        }
        let mut bits = [0u8; 72];
        let mut n = 0;
        for (r, row) in m.iter().enumerate().take(7) {
            for &x in row.iter().take(if r < 2 { 11 } else { 10 }) {
                bits[n] = x;
                n += 1;
            }
        }
        bits_to_bytes(&bits, 0, 72, lc);
        let mut cs = 0u32;
        for row in m.iter().take(7).skip(2) {
            cs = (cs << 1) | u32::from(row[10]);
        }
        if cs != u32::from(checksum5(lc)) {
            return -2;
        }
        let mut changed = 0;
        for r in 0..8 {
            for c in 0..16 {
                changed += i32::from(m[r][c] != u8::from(ch[r][c] < 0.0));
            }
        }
        return changed;
    }
    -1
}
