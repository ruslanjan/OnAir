// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// The 1/4 code of 5.2.1 (generators 133 171 145 133, 6 tail bits): 4 (n + 6) code bits.
pub fn conv_encode(a: &[u8], x: &mut [u8]) {
    let n = a.len();
    let mut state = 0u32;
    for i in 0..n + 6 {
        let bit = if i < n { (a[i] & 1) as u32 } else { 0 };
        let o = conv_out(state, bit);
        if 4 * i + 3 < x.len() {
            x[4 * i..4 * i + 4].copy_from_slice(&o);
        }
        state = ((bit << 6) | state) >> 1;
    }
}

/// Soft Viterbi: llr[4 (n + 6)] (positive favours 0), returns the n information bits.
pub fn conv_decode(llr: &[f32], n: usize) -> Vec<u8> {
    let steps = n + 6;
    let mut metric = vec![f32::NEG_INFINITY; 64];
    metric[0] = 0.0;
    let mut dec: Vec<u64> = vec![0; steps];
    let mut outs = [[0u8; 4]; 128];
    for s in 0..64u32 {
        for b in 0..2u32 {
            outs[(s * 2 + b) as usize] = conv_out(s, b);
        }
    }
    for (i, d) in dec.iter_mut().enumerate() {
        let l: [f32; 4] = std::array::from_fn(|k| {
            let v = llr.get(4 * i + k).copied().unwrap_or(0.0);
            if v.is_finite() { v } else { 0.0 }
        });
        let mut next = vec![f32::NEG_INFINITY; 64];
        let mut bits = 0u64;
        for s in 0..64u32 {
            let m = metric[s as usize];
            if m == f32::NEG_INFINITY {
                continue;
            }
            let max_b = if i < n { 2 } else { 1 };
            for b in 0..max_b {
                let o = &outs[(s * 2 + b) as usize];
                let bm: f32 = (0..4)
                    .map(|k| if o[k] == 0 { l[k] } else { -l[k] })
                    .sum::<f32>()
                    * 0.5;
                let ns = ((b << 6) | s) >> 1;
                let v = m + bm;
                if v > next[ns as usize] {
                    next[ns as usize] = v;
                    // remember the dropped bit (s & 1) to go back
                    if s & 1 != 0 {
                        bits |= 1 << ns;
                    } else {
                        bits &= !(1 << ns);
                    }
                }
            }
        }
        *d = bits;
        metric = next;
    }
    // trace back from state 0
    let mut s = 0u32;
    let mut out = vec![0u8; steps];
    for i in (0..steps).rev() {
        let dropped = ((dec[i] >> s) & 1) as u32;
        out[i] = ((s >> 5) & 1) as u8; // the newest bit sits in bit 5 of the next state
        s = ((s << 1) & 0x3F) | dropped;
    }
    out.truncate(n);
    out
}

// ---------------------------------------------------------------- GY/T 268.2 Annex C CRCs

pub fn crc8(d: &[u8]) -> u8 {
    let mut r = 0xFFu8;
    for &byte in d {
        for b in (0..8).rev() {
            let inb = (byte >> b) & 1;
            let top = r >> 7;
            r <<= 1;
            if inb ^ top != 0 {
                r ^= 0x31;
            }
        }
    }
    !r
}

/// MSB-first CRC-32 (MPEG-2) with the final inversion.
pub fn crc32(d: &[u8]) -> u32 {
    let mut c = 0xFFFF_FFFFu32;
    for &byte in d {
        c ^= (byte as u32) << 24;
        for _ in 0..8 {
            c = if c & 0x8000_0000 != 0 {
                (c << 1) ^ 0x04C1_1DB7
            } else {
                c << 1
            };
        }
    }
    !c
}
