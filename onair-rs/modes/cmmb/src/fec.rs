// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CMMB (GY/T 220.1-2006): the RS(240,K) codes of 5.1 and Annex B, the byte interleaver of 5.1 and the
//! bit interleaver of 5.3.
//!
//! RS over GF(256) with x^8 + x^4 + x^3 + x^2 + 1, shortened from RS(255, K+15); the generator has the
//! roots alpha^1 .. alpha^(240-K) (the C++ app checked them against the coefficients of Annex B). The parity
//! is at the end of the codeword.
//!
//! The byte interleaver has 240 columns and MI rows: every row is one RS codeword, and the block leaves
//! column by column: `out[k*MI + r] = in[r*240 + k]`.

use crate::defs::{BIT_IL_COLS, BIT_IL_ROWS, RsCode};
use std::sync::OnceLock;

struct Gf {
    exp: [u8; 512],
    log: [u8; 256],
}

fn gf() -> &'static Gf {
    static G: OnceLock<Gf> = OnceLock::new();
    G.get_or_init(|| {
        let mut g = Gf {
            exp: [0; 512],
            log: [0; 256],
        };
        let mut x: u16 = 1;
        for i in 0..255 {
            g.exp[i] = x as u8;
            g.log[x as usize] = i as u8;
            x <<= 1;
            if x & 0x100 != 0 {
                x ^= 0x11D;
            }
        }
        for i in 255..512 {
            g.exp[i] = g.exp[i - 255];
        }
        g
    })
}

impl Gf {
    fn mul(&self, a: u8, b: u8) -> u8 {
        if a == 0 || b == 0 {
            0
        } else {
            self.exp[self.log[a as usize] as usize + self.log[b as usize] as usize]
        }
    }
    fn div(&self, a: u8, b: u8) -> u8 {
        if a == 0 || b == 0 {
            0
        } else {
            self.exp[(self.log[a as usize] as usize + 255 - self.log[b as usize] as usize) % 255]
        }
    }
}

/// The generator of a code: coefficients g_0 (constant) .. g_nsym (= 1).
fn generator(code: RsCode) -> &'static [u8] {
    static G: [OnceLock<Vec<u8>>; 4] = [const { OnceLock::new() }; 4];
    let idx = code as usize;
    G[idx].get_or_init(|| {
        let g = gf();
        let nsym = 240 - code.info_bytes();
        let mut p = vec![1u8];
        for j in 0..nsym {
            // multiply by (x + alpha^(1+j))
            let root = g.exp[1 + j];
            let mut q = vec![0u8; p.len() + 1];
            for (i, &c) in p.iter().enumerate() {
                q[i + 1] ^= c;
                q[i] ^= g.mul(c, root);
            }
            p = q;
        }
        p
    })
}

/// Encodes K information bytes into a 240 byte codeword.
pub fn rs_encode(code: RsCode, info: &[u8], cw: &mut [u8; 240]) {
    let k = code.info_bytes();
    let nsym = 240 - k;
    cw.fill(0);
    cw[..k].copy_from_slice(&info[..k]);
    if nsym == 0 {
        return;
    }
    let g = gf();
    let gen_ = generator(code);
    let mut d = *cw;
    for i in 0..k {
        let c = d[i];
        if c == 0 {
            continue;
        }
        for j in 0..=nsym {
            d[i + j] ^= g.mul(gen_[nsym - j], c);
        }
    }
    cw[k..].copy_from_slice(&d[k..]);
}

fn syndromes(cw: &[u8; 240], nsym: usize, s: &mut [u8; 64]) -> bool {
    let g = gf();
    let mut clean = true;
    for (j, sj) in s.iter_mut().enumerate().take(nsym) {
        let x = g.exp[1 + j];
        let mut v = 0u8;
        for &c in cw.iter() {
            v = g.mul(v, x) ^ c;
        }
        *sj = v;
        clean &= v == 0;
    }
    clean
}

fn eval(c: &[u8], deg: usize, x: u8) -> u8 {
    let g = gf();
    let mut v = 0u8;
    for i in (0..=deg).rev() {
        v = g.mul(v, x) ^ c[i];
    }
    v
}

/// Corrects a 240 byte codeword in place (Berlekamp-Massey, Chien, Forney). Returns the number of
/// corrected bytes, or None when the word cannot be corrected.
pub fn rs_decode(code: RsCode, cw: &mut [u8; 240]) -> Option<usize> {
    let nsym = 240 - code.info_bytes();
    if nsym == 0 {
        return Some(0);
    }
    let g = gf();
    let mut s = [0u8; 64];
    if syndromes(cw, nsym, &mut s) {
        return Some(0);
    }
    let mut lambda = [0u8; 66];
    let mut prev = [0u8; 66];
    lambda[0] = 1;
    prev[0] = 1;
    let (mut l, mut shift, mut delta) = (0usize, 1usize, 1u8);
    for n in 0..nsym {
        let mut d = s[n];
        for i in 1..=l {
            d ^= g.mul(lambda[i], s[n - i]);
        }
        if d == 0 {
            shift += 1;
            continue;
        }
        let scale = g.div(d, delta);
        let mut next = lambda;
        for i in 0..lambda.len() {
            if i + shift < next.len() && prev[i] != 0 {
                next[i + shift] ^= g.mul(scale, prev[i]);
            }
        }
        if 2 * l <= n {
            prev = lambda;
            lambda = next;
            l = n + 1 - l;
            delta = d;
            shift = 1;
        } else {
            lambda = next;
            shift += 1;
        }
    }
    if 2 * l > nsym {
        return None;
    }
    let mut omega = [0u8; 66];
    for i in 0..=l {
        if lambda[i] == 0 {
            continue;
        }
        for j in 0..nsym.saturating_sub(i) {
            omega[i + j] ^= g.mul(lambda[i], s[j]);
        }
    }
    let mut found = 0;
    for u in 0..240usize {
        let xinv = g.exp[(255 - (u % 255)) % 255];
        if eval(&lambda, l, xinv) != 0 {
            continue;
        }
        found += 1;
        let x2 = g.mul(xinv, xinv);
        let mut dv = 0u8;
        let mut k = if l & 1 == 1 {
            l as isize
        } else {
            l as isize - 1
        };
        while k >= 1 {
            dv = g.mul(dv, x2) ^ lambda[k as usize];
            k -= 2;
        }
        if dv == 0 {
            return None;
        }
        let e = g.div(eval(&omega, l.saturating_sub(1), xinv), dv);
        cw[239 - u] ^= e;
    }
    if found != l {
        return None;
    }
    if !syndromes(cw, nsym, &mut s) {
        return None;
    }
    Some(l)
}

/// 5.1: rows (MI codewords back to back) to the transmitted order.
pub fn byte_interleave(mi: usize, rows: &[u8], out: &mut [u8]) {
    for k in 0..240 {
        for r in 0..mi {
            out[k * mi + r] = rows[r * 240 + k];
        }
    }
}

pub fn byte_deinterleave(mi: usize, input: &[u8], rows: &mut [u8]) {
    for k in 0..240 {
        for r in 0..mi {
            rows[r * 240 + k] = input[k * mi + r];
        }
    }
}

/// 5.3: the transmitted position of the bit `i` of a 384 x 360 block (written by rows, read by columns).
#[inline]
pub fn bit_il_pos(i: usize) -> usize {
    let (row, col) = (i / BIT_IL_COLS, i % BIT_IL_COLS);
    col * BIT_IL_ROWS + row
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn annex_b_generators() {
        // Annex B, RS(240,224): 79, 44, 81, 100, ... 118, 1
        let g = generator(RsCode::R224);
        assert_eq!(&g[..4], &[79, 44, 81, 100]);
        assert_eq!(g[15], 118);
        assert_eq!(g[16], 1);
        assert_eq!(&generator(RsCode::R192)[..3], &[228, 231, 214]);
        assert_eq!(&generator(RsCode::R176)[..3], &[106, 117, 43]);
    }

    #[test]
    fn rs_corrects() {
        let mut seed = 7u32;
        let mut rnd = || {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            seed
        };
        for code in RsCode::ALL {
            let k = code.info_bytes();
            let t = (240 - k) / 2;
            let info: Vec<u8> = (0..k).map(|_| rnd() as u8).collect();
            let mut cw = [0u8; 240];
            rs_encode(code, &info, &mut cw);
            let clean = cw;
            for e in 0..t {
                let p = rnd() as usize % 240;
                cw[p] ^= (rnd() as u8) | 1;
                let _ = e;
            }
            let r = rs_decode(code, &mut cw);
            assert!(r.is_some(), "{code:?}");
            assert_eq!(cw, clean);
            if t > 0 {
                // too many errors: refused (almost surely)
                let mut bad = clean;
                for p in 0..(t + 4) {
                    bad[(p * 7) % 240] ^= 0x5A;
                }
                let r = rs_decode(code, &mut bad);
                assert!(r.is_none() || bad != clean);
            }
        }
    }

    #[test]
    fn interleavers_invert() {
        let mi = 144;
        let a: Vec<u8> = (0..mi * 240).map(|i| (i * 31 % 251) as u8).collect();
        let mut b = vec![0; a.len()];
        let mut c = vec![0; a.len()];
        byte_interleave(mi, &a, &mut b);
        byte_deinterleave(mi, &b, &mut c);
        assert_eq!(a, c);
        let mut seen = vec![false; BIT_IL_ROWS * BIT_IL_COLS];
        for i in 0..seen.len() {
            seen[bit_il_pos(i)] = true;
        }
        assert!(seen.iter().all(|&s| s));
    }
}
