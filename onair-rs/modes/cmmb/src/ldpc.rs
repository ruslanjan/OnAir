// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CMMB (GY/T 220.1-2006): the LDPC codes of 5.2 with the tables of Annex C (COL_ORDER) and Annex D (H).
//!
//! The columns of H are the transmitted bit positions. Equation (10) puts the parity bit p_i at the
//! position COL_ORDER(i) (i < 9216-K) and the information bit s_j at COL_ORDER(9216-K+j). The C++ app
//! found on captured IQ that H must not be permuted again by COL_ORDER; this port keeps that convention.
//!
//! The encoder solves B p = A s once (B, the parity part of H, is invertible) and keeps B^-1. The decoder is
//! the normalised min-sum (factor 0.75) flooding schedule of the C++ app, with early termination.

use crate::defs::{LDPC_N, LdpcRate};
use crate::tables;
use std::sync::OnceLock;

/// The code of one rate, built once.
pub struct LdpcCode {
    pub rate: LdpcRate,
    k: usize,
    nsym: usize,
    words: usize,
    binv: Vec<u64>,
    row_info: Vec<u32>,
    row_start: Vec<u32>,
    col: &'static [u16; LDPC_N],
    /// Check rows (codeword positions), `deg` per row.
    checks: Vec<u16>,
    deg: usize,
    rows: usize,
    /// For every check entry: the edge index v*3 + slot.
    edge: Vec<u32>,
    /// True when every column has weight three (the decoder needs it).
    pub regular: bool,
}

impl LdpcCode {
    pub fn get(rate: LdpcRate) -> &'static LdpcCode {
        static H: OnceLock<LdpcCode> = OnceLock::new();
        static Q: OnceLock<LdpcCode> = OnceLock::new();
        match rate {
            LdpcRate::Half => H.get_or_init(|| LdpcCode::build(rate)),
            LdpcRate::ThreeQuarters => Q.get_or_init(|| LdpcCode::build(rate)),
        }
    }

    fn build(rate: LdpcRate) -> LdpcCode {
        let k = rate.info_bits();
        let nsym = LDPC_N - k;
        let (rows, deg, col): (usize, usize, &'static [u16; LDPC_N]) = match rate {
            LdpcRate::Half => (4608, 6, &tables::COL_ORDER_HALF),
            LdpcRate::ThreeQuarters => (2304, 12, &tables::COL_ORDER_3Q),
        };
        let row = |r: usize| -> &'static [u16] {
            match rate {
                LdpcRate::Half => &tables::H_HALF[r][..],
                LdpcRate::ThreeQuarters => &tables::H_3Q[r][..],
            }
        };
        // the role of every position: parity index (< nsym) or nsym + information index
        let mut role = vec![usize::MAX; LDPC_N];
        for (i, &c) in col.iter().enumerate() {
            role[c as usize] = i;
        }
        let w = nsym.div_ceil(64);
        let mut b = vec![0u64; rows * w];
        let mut inv = vec![0u64; rows * w];
        let mut row_info = Vec::new();
        let mut row_start = vec![0u32];
        let mut checks = Vec::with_capacity(rows * deg);
        let mut edge = Vec::with_capacity(rows * deg);
        let mut count = vec![0u8; LDPC_N];
        let mut regular = true;
        for r in 0..rows {
            for &v in row(r) {
                let v = v as usize;
                let rr = role[v];
                if rr < nsym {
                    b[r * w + rr / 64] ^= 1 << (rr % 64);
                } else if rr != usize::MAX {
                    row_info.push((rr - nsym) as u32);
                }
                checks.push(v as u16);
                let slot = count[v] as usize;
                if slot >= 3 {
                    regular = false;
                }
                count[v] = count[v].saturating_add(1);
                edge.push((v * 3 + slot.min(2)) as u32);
            }
            row_start.push(row_info.len() as u32);
            inv[r * w + r / 64] |= 1 << (r % 64);
        }
        regular &= count.iter().all(|&c| c == 3);
        // Gauss-Jordan on [B | I]
        for c in 0..nsym.min(rows) {
            let bit = |m: &[u64], r: usize| (m[r * w + c / 64] >> (c % 64)) & 1 == 1;
            let Some(piv) = (c..rows).find(|&r| bit(&b, r)) else {
                continue;
            };
            if piv != c {
                for x in 0..w {
                    b.swap(c * w + x, piv * w + x);
                    inv.swap(c * w + x, piv * w + x);
                }
            }
            let pb: Vec<u64> = b[c * w..(c + 1) * w].to_vec();
            let pi: Vec<u64> = inv[c * w..(c + 1) * w].to_vec();
            for r in 0..rows {
                if r != c && bit(&b, r) {
                    for x in 0..w {
                        b[r * w + x] ^= pb[x];
                        inv[r * w + x] ^= pi[x];
                    }
                }
            }
        }
        LdpcCode {
            rate,
            k,
            nsym,
            words: w,
            binv: inv,
            row_info,
            row_start,
            col,
            checks,
            deg,
            rows,
            edge,
            regular,
        }
    }

    /// Encodes `k` information bits (one per byte, 0/1) into 9216 bits in the transmitted order.
    pub fn encode(&self, info: &[u8], cw: &mut [u8]) {
        let w = self.words;
        let mut y = vec![0u64; w];
        for r in 0..self.rows {
            let mut v = 0u8;
            for &j in &self.row_info[self.row_start[r] as usize..self.row_start[r + 1] as usize] {
                v ^= info[j as usize] & 1;
            }
            if v != 0 {
                y[r / 64] |= 1 << (r % 64);
            }
        }
        for i in 0..self.nsym {
            let m = &self.binv[i * w..(i + 1) * w];
            let acc = m.iter().zip(&y).fold(0u64, |a, (x, z)| a ^ (x & z));
            cw[self.col[i] as usize] = (acc.count_ones() & 1) as u8;
        }
        for j in 0..self.k {
            cw[self.col[self.nsym + j] as usize] = info[j] & 1;
        }
    }

    /// The information bits of a codeword in the transmitted order.
    pub fn info_bit(&self, cw: &[u8], j: usize) -> u8 {
        cw[self.col[self.nsym + j] as usize]
    }

    /// The parity checks the hard bits break.
    pub fn syndrome_weight(&self, bits: &[u8]) -> usize {
        self.checks
            .chunks(self.deg)
            .filter(|c| c.iter().fold(0u8, |a, &v| a ^ bits[v as usize]) != 0)
            .count()
    }
}

/// The message buffers of one decoder (one per thread).
pub struct LdpcDecoder {
    v2c: Vec<f32>,
    c2v: Vec<f32>,
    pub iterations: usize,
}

impl Default for LdpcDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl LdpcDecoder {
    pub fn new() -> Self {
        LdpcDecoder {
            v2c: vec![0.0; LDPC_N * 3],
            c2v: vec![0.0; LDPC_N * 3],
            iterations: 0,
        }
    }

    /// Soft bits in the transmitted order (positive: a zero bit) into hard bits; true when every parity
    /// check holds.
    pub fn decode(
        &mut self,
        code: &LdpcCode,
        llr: &[f32],
        out: &mut [u8],
        max_iter: usize,
    ) -> bool {
        const ALPHA: f32 = 0.75;
        const CLIP: f32 = 1000.0;
        if llr.len() < LDPC_N || out.len() < LDPC_N || !code.regular {
            return false;
        }
        let llr = &llr[..LDPC_N];
        self.c2v.fill(0.0);
        for (v, &l) in llr.iter().enumerate() {
            let l = if l.is_finite() {
                l.clamp(-CLIP, CLIP)
            } else {
                0.0
            };
            out[v] = (l < 0.0) as u8;
            self.v2c[v * 3..v * 3 + 3].fill(l);
        }
        let deg = code.deg;
        self.iterations = 0;
        for iter in 1..=max_iter.max(1) {
            self.iterations = iter;
            if code.syndrome_weight(out) == 0 {
                return true;
            }
            if iter == max_iter {
                break;
            }
            // the variable nodes
            for v in 0..LDPC_N {
                let c = &self.c2v[v * 3..v * 3 + 3];
                let l = llr[v];
                let l = if l.is_finite() {
                    l.clamp(-CLIP, CLIP)
                } else {
                    0.0
                };
                let t = l + c[0] + c[1] + c[2];
                for j in 0..3 {
                    self.v2c[v * 3 + j] = (t - c[j]).clamp(-CLIP, CLIP);
                }
                out[v] = (t < 0.0) as u8;
            }
            // the check nodes: the normalised min-sum rule
            for r in 0..code.rows {
                let e = &code.edge[r * deg..(r + 1) * deg];
                let (mut min1, mut min2, mut neg) = (f32::MAX, f32::MAX, false);
                let mut idx = 0;
                for (i, &ed) in e.iter().enumerate() {
                    let m = self.v2c[ed as usize];
                    neg ^= m < 0.0;
                    let a = m.abs();
                    if a < min1 {
                        min2 = min1;
                        min1 = a;
                        idx = i;
                    } else if a < min2 {
                        min2 = a;
                    }
                }
                for (i, &ed) in e.iter().enumerate() {
                    let m = self.v2c[ed as usize];
                    let mag = if i == idx { min2 } else { min1 };
                    let s = neg ^ (m < 0.0);
                    let y = if s { -mag } else { mag } * ALPHA;
                    self.c2v[ed as usize] = y.clamp(-CLIP, CLIP);
                }
            }
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rnd_bits(n: usize, mut s: u32) -> Vec<u8> {
        (0..n)
            .map(|_| {
                s ^= s << 13;
                s ^= s >> 17;
                s ^= s << 5;
                (s >> 7) as u8 & 1
            })
            .collect()
    }

    #[test]
    fn encode_satisfies_h_and_decodes() {
        for rate in [LdpcRate::Half, LdpcRate::ThreeQuarters] {
            let code = LdpcCode::get(rate);
            assert!(code.regular);
            let info = rnd_bits(rate.info_bits(), 99);
            let mut cw = vec![0u8; LDPC_N];
            code.encode(&info, &mut cw);
            assert_eq!(code.syndrome_weight(&cw), 0, "{rate:?}");
            for j in 0..rate.info_bits() {
                assert_eq!(code.info_bit(&cw, j), info[j]);
            }
            // flip 3 % of the bits with weak soft values
            let noise = rnd_bits(LDPC_N * 5, 5);
            let llr: Vec<f32> = (0..LDPC_N)
                .map(|i| {
                    let s = if cw[i] == 1 { -1.0 } else { 1.0 };
                    let flip = noise[i * 5..i * 5 + 5].iter().all(|&b| b == 1);
                    if flip { -0.5 * s } else { 2.0 * s }
                })
                .collect();
            let mut out = vec![0u8; LDPC_N];
            let mut d = LdpcDecoder::new();
            assert!(d.decode(code, &llr, &mut out, 30), "{rate:?}");
            assert_eq!(out, cw);
        }
    }
}
