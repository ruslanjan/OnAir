// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Port of `core/src/cubesat/cubesat_proto.cpp`, `cubesat_more.cpp` and `core/src/mobitex/mobitex_fec.cpp` (after gr-satellites, Daniel
// Estevez EA4GPZ and contributors, GPL-3.0-or-later, and libfec's `encode_rs_ccsds`).

use super::*;

pub(super) const fn build_gf() -> Gf {
    let mut g = Gf {
        exp: [0; 512],
        log: [0; 256],
        tal: [0; 256],
        tal1: [0; 256],
    };
    let mut x: u32 = 1;
    let mut i = 0;
    while i < 255 {
        g.exp[i] = x as u8;
        g.log[x as usize] = i as u8;
        x <<= 1;
        if x & 0x100 != 0 {
            x ^= 0x187;
        }
        i += 1;
    }
    while i < 512 {
        g.exp[i] = g.exp[i - 255];
        i += 1;
    }
    let t: [u8; 8] = [0x8d, 0xef, 0xec, 0x86, 0xfa, 0x99, 0xaf, 0x7b];
    let mut v = 0;
    while v < 256 {
        let mut o = 0u8;
        let mut j = 0;
        while j < 8 {
            if v & (1 << j) != 0 {
                o ^= t[7 - j];
            }
            j += 1;
        }
        g.tal[v] = o;
        g.tal1[o as usize] = v as u8;
        v += 1;
    }
    g
}

#[inline]
pub(super) fn mul(a: u8, b: u8) -> u8 {
    if a == 0 || b == 0 {
        0
    } else {
        GF.exp[GF.log[a as usize] as usize + GF.log[b as usize] as usize]
    }
}

#[inline]
pub(super) fn div(a: u8, b: u8) -> u8 {
    if a == 0 || b == 0 {
        0
    } else {
        GF.exp[(GF.log[a as usize] as usize + 255 - GF.log[b as usize] as usize) % 255]
    }
}

#[inline]
pub(super) fn pw(e: i64) -> u8 {
    GF.exp[e.rem_euclid(255) as usize]
}

pub(super) fn gen_poly(nroots: usize) -> Vec<u8> {
    let mut g = vec![1u8];
    for i in 0..nroots {
        let r = pw(11 * (112 + i as i64));
        let mut n = vec![0u8; g.len() + 1];
        for (j, &c) in g.iter().enumerate() {
            n[j] ^= c;
            n[j + 1] ^= mul(c, r);
        }
        g = n;
    }
    g
}

pub(super) fn gen32() -> &'static [u8] {
    static G: OnceLock<Vec<u8>> = OnceLock::new();
    G.get_or_init(|| gen_poly(32))
}

/// The `nroots` parity bytes of `data` (shortened code: the data padded with zeros in front).
pub fn rs_parity_n(data: &[u8], nroots: usize) -> Vec<u8> {
    let local;
    let g: &[u8] = if nroots == 32 {
        gen32()
    } else {
        local = gen_poly(nroots);
        &local
    };
    let mut r = vec![0u8; nroots];
    if nroots == 0 {
        return r;
    }
    for &d in data {
        let fb = d ^ r[0];
        r.copy_within(1.., 0);
        r[nroots - 1] = 0;
        if fb != 0 {
            for j in 0..nroots {
                r[j] ^= mul(fb, g[j + 1]);
            }
        }
    }
    r
}

pub(super) fn syndromes(c: &[u8], nr: usize) -> (Vec<u8>, bool) {
    let mut s = vec![0u8; nr];
    let mut any = false;
    for (i, v) in s.iter_mut().enumerate() {
        let r = pw(11 * (112 + i as i64));
        let mut a = 0u8;
        for &b in c {
            a = mul(a, r) ^ b;
        }
        *v = a;
        any |= a != 0;
    }
    (s, any)
}

/// Decodes `block` (data then `nr` parity bytes, at most 255 bytes) in place. The byte errors put right, or None (the block is left as it
/// was).
pub fn rs_decode_n(block: &mut [u8], nr: usize) -> Option<usize> {
    let n = block.len();
    if !(2..=64).contains(&nr) || n <= nr || n > 255 {
        return None;
    }
    let (s, any) = syndromes(block, nr);
    if !any {
        return Some(0);
    }
    // Berlekamp-Massey
    let mut c = vec![0u8; nr + 1];
    let mut b = vec![0u8; nr + 1];
    c[0] = 1;
    b[0] = 1;
    let (mut l, mut m) = (0usize, 1usize);
    let mut bb = 1u8;
    for k in 0..nr {
        let mut d = s[k];
        for i in 1..=l {
            d ^= mul(c[i], s[k - i]);
        }
        if d == 0 {
            m += 1;
            continue;
        }
        let t = c.clone();
        let coef = div(d, bb);
        for i in 0..=nr {
            if i + m > nr {
                break;
            }
            c[i + m] ^= mul(coef, b[i]);
        }
        if 2 * l <= k {
            l = k + 1 - l;
            b = t;
            bb = d;
            m = 1;
        } else {
            m += 1;
        }
    }
    if l > nr / 2 {
        return None;
    }
    let mut om = vec![0u8; nr];
    for (i, o) in om.iter_mut().enumerate() {
        for j in 0..=i.min(l) {
            *o ^= mul(c[j], s[i - j]);
        }
    }
    let mut out = block.to_vec();
    let mut found = 0;
    for (j, byte) in out.iter_mut().enumerate() {
        let e = (n - 1 - j) as i64;
        let xi = (255 - (11 * e) % 255) % 255;
        let xv = GF.exp[xi as usize];
        let mut v = 0u8;
        for i in (0..=l).rev() {
            v = mul(v, xv) ^ c[i];
        }
        if v != 0 {
            continue;
        }
        let mut o = 0u8;
        for i in (0..nr).rev() {
            o = mul(o, xv) ^ om[i];
        }
        let mut dl = 0u8;
        let mut i = 1;
        while i <= l {
            dl ^= mul(c[i], pw(xi * (i as i64 - 1)));
            i += 2;
        }
        if dl == 0 {
            return None;
        }
        *byte ^= mul(pw(11 * e * (1 - 112)), div(o, dl));
        found += 1;
    }
    if found != l || syndromes(&out, nr).1 {
        return None;
    }
    block.copy_from_slice(&out);
    Some(found)
}

/// RS(255,223) parity, conventional basis.
pub fn rs_parity(data: &[u8]) -> Vec<u8> {
    rs_parity_n(data, 32)
}

/// RS(255,223) decoding, conventional basis.
pub fn rs_decode(block: &mut [u8]) -> Option<usize> {
    rs_decode_n(block, 32)
}

/// RS(255,223) parity in the CCSDS dual basis.
pub fn rs_parity_dual(data: &[u8]) -> Vec<u8> {
    let d: Vec<u8> = data.iter().map(|&v| GF.tal1[v as usize]).collect();
    rs_parity(&d)
        .into_iter()
        .map(|v| GF.tal[v as usize])
        .collect()
}

/// RS(255,223) decoding in the CCSDS dual basis.
pub fn rs_decode_dual(block: &mut [u8]) -> Option<usize> {
    let mut d: Vec<u8> = block.iter().map(|&v| GF.tal1[v as usize]).collect();
    let r = rs_decode(&mut d)?;
    for (o, v) in block.iter_mut().zip(d) {
        *o = GF.tal[v as usize];
    }
    Some(r)
}

#[inline]
pub(super) fn parity(v: u32) -> u32 {
    v.count_ones() & 1
}

pub(super) fn golay_syndrome(w: u32) -> usize {
    let data = w & 0xFFF;
    let par = (w >> 12) & 0xFFF;
    let mut s = 0u32;
    for (i, &p) in GOLAY_P.iter().enumerate() {
        s |= (parity(p as u32 & data) ^ ((par >> (11 - i)) & 1)) << (11 - i);
    }
    s as usize
}

pub(super) fn golay_table() -> &'static [i32] {
    static T: OnceLock<Vec<i32>> = OnceLock::new();
    T.get_or_init(|| {
        let mut err = vec![-1i32; 4096];
        err[0] = 0;
        let mut put = |e: u32| {
            let s = golay_syndrome(e);
            if err[s] < 0 {
                err[s] = e as i32;
            }
        };
        for a in 0..24 {
            let ea = 1u32 << a;
            put(ea);
            for b in a + 1..24 {
                let eb = ea | (1 << b);
                put(eb);
                for c in b + 1..24 {
                    put(eb | (1 << c));
                }
            }
        }
        err
    })
}

/// The 12 data bits in the low half, the parity in the high half.
pub fn golay_encode(d: u32) -> u32 {
    let d = d & 0xFFF;
    let mut p = 0u32;
    for (i, &g) in GOLAY_P.iter().enumerate() {
        p |= parity(g as u32 & d) << (11 - i);
    }
    (p << 12) | d
}

/// The 12 data bits, or None with more than three bit errors.
pub fn golay_decode(w: u32) -> Option<u32> {
    let w = w & 0xFF_FFFF;
    let e = golay_table()[golay_syndrome(w)];
    if e < 0 {
        None
    } else {
        Some((w ^ e as u32) & 0xFFF)
    }
}
