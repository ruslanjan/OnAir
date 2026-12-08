// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CDR (GY/T 268.1-2013) LDPC codes of the service data: code words of 9216 bits, rates 1/4, 1/3, 1/2 and 3/4 (5.2.2, Annex D). The
//! code word is the information bits followed by the parity bits. Port of `core/src/cdr/cdr_ldpc.cpp`.
//!
//! The encoder inverts the parity part of H in the ring of 256 x 256 circulants (polynomials modulo x^256 + 1): that ring is local, so
//! the matrix is invertible exactly when every pivot can be chosen with an odd number of terms. The decoder is a layered normalised
//! min-sum.

use super::ldpc_tables::{blocks, holes};
use std::sync::OnceLock;

pub const Z: usize = 256;
pub const N: usize = 9216;

/// Information bits per rate index (0 1/4, 1 1/3, 2 1/2, 3 3/4).
pub fn info_bits(rate: usize) -> usize {
    [2304, 3072, 4608, 6912].get(rate).copied().unwrap_or(0)
}

pub fn rate_text(rate: i32) -> &'static str {
    match rate {
        0 => "1/4",
        1 => "1/3",
        2 => "1/2",
        3 => "3/4",
        _ => "-",
    }
}

/// A polynomial modulo x^256 + 1 over GF(2): bit t is the coefficient of x^t.
#[derive(Clone, Copy, Default, PartialEq)]
struct Poly([u64; 4]);

impl Poly {
    fn zero(&self) -> bool {
        self.0.iter().all(|&w| w == 0)
    }
    fn odd(&self) -> bool {
        self.0.iter().map(|w| w.count_ones()).sum::<u32>() & 1 == 1
    }
    fn bit(&self, t: usize) -> bool {
        (self.0[t >> 6] >> (t & 63)) & 1 == 1
    }
    fn flip(&mut self, t: usize) {
        self.0[t >> 6] ^= 1 << (t & 63);
    }
    fn monomial(t: i64) -> Poly {
        let mut p = Poly::default();
        p.flip(t.rem_euclid(256) as usize);
        p
    }
    /// p * x^t
    fn rotl(&self, t: usize) -> Poly {
        let t = t & 255;
        if t == 0 {
            return *self;
        }
        let (ws, bs) = (t >> 6, t & 63);
        let mut r = Poly::default();
        for i in 0..4 {
            let v = self.0[i];
            let d = (i + ws) & 3;
            r.0[d] ^= if bs != 0 { v << bs } else { v };
            if bs != 0 {
                r.0[(d + 1) & 3] ^= v >> (64 - bs);
            }
        }
        r
    }
    fn add(&mut self, b: &Poly) {
        for i in 0..4 {
            self.0[i] ^= b.0[i];
        }
    }
    fn mul(&self, b: &Poly) -> Poly {
        let mut r = Poly::default();
        for i in 0..4 {
            let mut v = self.0[i];
            while v != 0 {
                let t = v.trailing_zeros() as usize;
                v &= v - 1;
                r.add(&b.rotl(i * 64 + t));
            }
        }
        r
    }
    fn square(&self) -> Poly {
        let mut r = Poly::default();
        for t in 0..256 {
            if self.bit(t) {
                r.flip((2 * t) & 255);
            }
        }
        r
    }
    /// The units form a group of order 2^255: u^-1 = u^(2^255 - 1) = product of u^(2^i), i = 0 .. 254.
    fn inverse(&self) -> Poly {
        let mut r = Poly::monomial(0);
        let mut s = *self;
        for _ in 0..255 {
            r = r.mul(&s);
            s = s.square();
        }
        r
    }
}

pub struct Ldpc {
    rate: usize,
    k: usize,
    m: usize,
    row_start: Vec<usize>,
    row_var: Vec<u32>,
    gen_m: Vec<u64>,
    gen_words: usize,
    enc_ok: bool,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct LdpcResult {
    pub ok: bool,
    pub iterations: usize,
}

impl Ldpc {
    pub fn new(rate: usize) -> Self {
        let rate = rate.min(3);
        let k = info_bits(rate);
        let m = N - k;
        let b = blocks(rate);
        let h = holes(rate);
        let mut rows: Vec<Vec<u32>> = vec![Vec::new(); m];
        for &(row, col, shift) in b {
            for i in 0..Z {
                let hole = h.iter().any(|&(hr, hc, hs, first, count)| {
                    hr == row
                        && hc == col
                        && hs == shift
                        && i >= first as usize
                        && i < (first + count) as usize
                });
                if hole {
                    continue;
                }
                if let Some(r) = rows.get_mut(row as usize * Z + i) {
                    r.push((col as usize * Z + (i + shift as usize) % Z) as u32);
                }
            }
        }
        let mut row_start = vec![0usize; m + 1];
        let mut row_var = Vec::new();
        for (r, v) in rows.iter_mut().enumerate() {
            v.sort_unstable();
            row_start[r + 1] = row_start[r] + v.len();
            row_var.extend_from_slice(v);
        }
        let mut l = Ldpc {
            rate,
            k,
            m,
            row_start,
            row_var,
            gen_m: Vec::new(),
            gen_words: 0,
            enc_ok: false,
        };
        l.build_encoder();
        l
    }

    pub fn k(&self) -> usize {
        self.k
    }
    pub fn encoder_ready(&self) -> bool {
        self.enc_ok
    }

    fn build_encoder(&mut self) {
        let (mb, kb) = (self.m / Z, self.k / Z);
        // A (parity part) as polynomials: a circulant with shift s maps v(x) to x^-s v(x)
        let mut a = vec![vec![Poly::default(); 2 * mb]; mb];
        for &(row, col, shift) in blocks(self.rate) {
            if (col as usize) >= kb {
                a[row as usize][col as usize - kb].add(&Poly::monomial(Z as i64 - shift as i64));
            }
        }
        for (i, r) in a.iter_mut().enumerate() {
            r[mb + i] = Poly::monomial(0);
        }
        // Gauss-Jordan with unit pivots
        for c in 0..mb {
            let Some(p) = (c..mb).find(|&r| a[r][c].odd()) else {
                return;
            };
            a.swap(c, p);
            let inv = a[c][c].inverse();
            for x in a[c].iter_mut() {
                if !x.zero() {
                    *x = inv.mul(x);
                }
            }
            let pivot = a[c].clone();
            for (r, row) in a.iter_mut().enumerate() {
                if r == c || row[c].zero() {
                    continue;
                }
                let f = row[c];
                for (j, pj) in pivot.iter().enumerate() {
                    if !pj.zero() {
                        row[j].add(&f.mul(pj));
                    }
                }
            }
        }
        // information variable -> checks
        let mut cols: Vec<Vec<usize>> = vec![Vec::new(); self.k];
        for r in 0..self.m {
            for &v in &self.row_var[self.row_start[r]..self.row_start[r + 1]] {
                if (v as usize) < self.k {
                    cols[v as usize].push(r);
                }
            }
        }
        // parity bits of every single information bit: P = A^-1 S
        self.gen_words = self.m / 64;
        self.gen_m = vec![0; self.k * self.gen_words];
        for (v, chks) in cols.iter().enumerate() {
            let g = &mut self.gen_m[v * self.gen_words..(v + 1) * self.gen_words];
            for (i, ai) in a.iter().enumerate() {
                let mut acc = Poly::default();
                for &chk in chks {
                    acc.add(&ai[mb + chk / Z].rotl(chk % Z));
                }
                g[i * 4..i * 4 + 4].copy_from_slice(&acc.0);
            }
        }
        self.enc_ok = true;
    }

    /// info: k bits (one per byte); word receives 9216 bits (information, then parity).
    pub fn encode(&self, info: &[u8], word: &mut [u8]) {
        if info.len() < self.k || word.len() < N {
            return;
        }
        let mut par = vec![0u64; self.gen_words];
        for v in 0..self.k {
            word[v] = info[v] & 1;
            if word[v] == 0 {
                continue;
            }
            let g = &self.gen_m[v * self.gen_words..(v + 1) * self.gen_words];
            for (p, &x) in par.iter_mut().zip(g) {
                *p ^= x;
            }
        }
        for t in 0..self.m {
            word[self.k + t] = ((par[t >> 6] >> (t & 63)) & 1) as u8;
        }
    }

    pub fn syndrome_weight(&self, word: &[u8]) -> usize {
        (0..self.m)
            .filter(|&r| {
                self.row_var[self.row_start[r]..self.row_start[r + 1]]
                    .iter()
                    .fold(0u8, |s, &v| s ^ (word[v as usize] & 1))
                    != 0
            })
            .count()
    }

    fn satisfied(&self, l: &[f32]) -> bool {
        (0..self.m).all(|r| {
            !self.row_var[self.row_start[r]..self.row_start[r + 1]]
                .iter()
                .fold(false, |s, &v| s ^ (l[v as usize] < 0.0))
        })
    }

    /// Layered normalised min-sum. llr: 9216 values, positive favours 0. info receives the k information bits (the hard decision even
    /// when it fails).
    pub fn decode(&self, llr: &[f32], info: &mut [u8], max_iter: usize) -> LdpcResult {
        let mut res = LdpcResult::default();
        if llr.len() < N || info.len() < self.k {
            return res;
        }
        let mut l: Vec<f32> = llr[..N]
            .iter()
            .map(|&v| {
                if v.is_finite() {
                    v.clamp(-1e4, 1e4)
                } else {
                    0.0
                }
            })
            .collect();
        let mut rr = vec![0f32; self.row_var.len()];
        let alpha = [0.9f32, 0.85, 0.8, 0.75][self.rate];
        res.ok = self.satisfied(&l);
        let mut q = [0f32; 32];
        let mut it = 0;
        while it < max_iter && !res.ok {
            for r in 0..self.m {
                let (e0, e1) = (self.row_start[r], self.row_start[r + 1]);
                let d = (e1 - e0).min(32);
                let (mut m1, mut m2, mut pos, mut sgn) = (f32::MAX, f32::MAX, usize::MAX, false);
                for i in 0..d {
                    let v = l[self.row_var[e0 + i] as usize] - rr[e0 + i];
                    q[i] = v;
                    let av = v.abs();
                    sgn ^= v < 0.0;
                    if av < m1 {
                        m2 = m1;
                        m1 = av;
                        pos = i;
                    } else if av < m2 {
                        m2 = av;
                    }
                }
                for i in 0..d {
                    let mag = alpha * if i == pos { m2 } else { m1 };
                    let nr = if sgn ^ (q[i] < 0.0) { -mag } else { mag };
                    rr[e0 + i] = nr;
                    l[self.row_var[e0 + i] as usize] = q[i] + nr;
                }
            }
            it += 1;
            res.iterations = it;
            res.ok = self.satisfied(&l);
        }
        for (o, &v) in info.iter_mut().zip(&l[..self.k]) {
            *o = (v < 0.0) as u8;
        }
        res
    }
}

/// Shared, built on first use.
pub fn ldpc(rate: usize) -> &'static Ldpc {
    static CODES: [OnceLock<Ldpc>; 4] = [
        OnceLock::new(),
        OnceLock::new(),
        OnceLock::new(),
        OnceLock::new(),
    ];
    let r = rate.min(3);
    CODES[r].get_or_init(|| Ldpc::new(r))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::Noise;

    #[test]
    fn all_rates_encode_and_decode() {
        let mut n = Noise::new(4);
        for rate in 0..4 {
            let c = ldpc(rate);
            assert!(c.encoder_ready(), "rate {rate}");
            let info: Vec<u8> = (0..c.k()).map(|_| n.byte() & 1).collect();
            let mut w = vec![0u8; N];
            c.encode(&info, &mut w);
            assert_eq!(c.syndrome_weight(&w), 0, "rate {rate}");
            // BPSK through noise
            let sigma = 0.6f32;
            let llr: Vec<f32> = w
                .iter()
                .map(|&b| (1.0 - 2.0 * b as f32 + sigma * n.gauss()) * 2.0 / (sigma * sigma))
                .collect();
            let mut out = vec![0u8; c.k()];
            let r = c.decode(&llr, &mut out, 40);
            assert!(r.ok, "rate {rate}");
            assert_eq!(out, info);
        }
    }
}
