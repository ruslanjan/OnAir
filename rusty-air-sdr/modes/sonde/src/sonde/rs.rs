// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Reed-Solomon over GF(256), field polynomial 0x11D, roots alpha^0 .. alpha^(R-1), shortened from 255.
//! A codeword is `cw[0..R]` = parity, `cw[R..n]` = data, the array index being the power of x (as the RS41 / RS92 frames
//! are laid out in rs1729/RS bch_ecc_mod.c).

use std::sync::LazyLock;

pub struct Gf {
    pub exp: [u8; 512],
    pub log: [u8; 256],
}

impl Gf {
    fn new() -> Gf {
        let mut g = Gf {
            exp: [0; 512],
            log: [0; 256],
        };
        let mut x: u32 = 1;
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
    }
    #[inline]
    pub fn mul(&self, a: u8, b: u8) -> u8 {
        if a == 0 || b == 0 {
            0
        } else {
            self.exp[self.log[a as usize] as usize + self.log[b as usize] as usize]
        }
    }
    #[inline]
    pub fn div(&self, a: u8, b: u8) -> u8 {
        if a == 0 || b == 0 {
            0
        } else {
            self.exp[self.log[a as usize] as usize + 255 - self.log[b as usize] as usize]
        }
    }
}

pub static GF: LazyLock<Gf> = LazyLock::new(Gf::new);

/// Generator polynomial with `nroots` roots alpha^0.., ascending powers, monic.
fn generator(nroots: usize) -> Vec<u8> {
    let g = &*GF;
    let mut gpoly = vec![0u8; nroots + 1];
    gpoly[0] = 1;
    for r in 0..nroots {
        for j in (1..=r + 1).rev() {
            gpoly[j] = gpoly[j - 1] ^ g.mul(gpoly[j], g.exp[r]);
        }
        gpoly[0] = g.mul(gpoly[0], g.exp[r]);
    }
    gpoly
}

/// Parity of `data` (k bytes): `parity.len()` roots.
pub fn parity(data: &[u8], parity: &mut [u8]) {
    let g = &*GF;
    let nr = parity.len();
    let gpoly = generator(nr);
    let k = data.len();
    let mut r = vec![0u8; nr + k];
    r[nr..].copy_from_slice(data);
    for i in (nr..nr + k).rev() {
        let c = r[i];
        if c == 0 {
            continue;
        }
        for j in 0..=nr {
            r[i - nr + j] ^= g.mul(c, gpoly[j]);
        }
    }
    parity.copy_from_slice(&r[..nr]);
}

fn syndromes(cw: &[u8], nr: usize) -> Vec<u8> {
    let g = &*GF;
    (0..nr)
        .map(|j| {
            let mut s = 0u8;
            for &c in cw.iter().rev() {
                s = g.mul(s, g.exp[j]) ^ c;
            }
            s
        })
        .collect()
}

/// Correct `cw` in place. Number of corrected bytes, or None (the word is left as it was).
pub fn decode(cw: &mut [u8], nr: usize) -> Option<usize> {
    let g = &*GF;
    let n = cw.len();
    if n <= nr || n > 255 || nr == 0 {
        return None;
    }
    let s = syndromes(cw, nr);
    if s.iter().all(|&v| v == 0) {
        return Some(0);
    }
    // Berlekamp-Massey
    let mut c = vec![0u8; nr + 1];
    let mut b = vec![0u8; nr + 1];
    c[0] = 1;
    b[0] = 1;
    let (mut l, mut m, mut bb) = (0usize, 1usize, 1u8);
    for nn in 0..nr {
        let mut d = s[nn];
        for i in 1..=l {
            d ^= g.mul(c[i], s[nn - i]);
        }
        if d == 0 {
            m += 1;
            continue;
        }
        let coef = g.div(d, bb);
        let t = c.clone();
        for i in 0..=nr {
            if i + m > nr {
                break;
            }
            c[i + m] ^= g.mul(coef, b[i]);
        }
        if 2 * l <= nn {
            l = nn + 1 - l;
            b = t;
            bb = d;
            m = 1;
        } else {
            m += 1;
        }
    }
    if l == 0 || l > nr / 2 {
        return None;
    }
    let mut pos = Vec::with_capacity(l);
    for p in 0..255usize {
        let e = (255 - p) % 255;
        let mut v = 0u8;
        for i in (0..=l).rev() {
            v = g.mul(v, g.exp[e]) ^ c[i];
        }
        if v == 0 {
            if pos.len() >= l {
                return None;
            }
            pos.push(p);
        }
    }
    if pos.len() != l || pos.iter().any(|&p| p >= n) {
        return None;
    }
    let mut om = vec![0u8; nr];
    for i in 0..nr {
        let mut v = 0u8;
        for j in 0..=i.min(l) {
            v ^= g.mul(c[j], s[i - j]);
        }
        om[i] = v;
    }
    let mut fix = Vec::with_capacity(l);
    for &p in &pos {
        let ex = (255 - p) % 255;
        let mut o = 0u8;
        for i in (0..nr).rev() {
            o = g.mul(o, g.exp[ex]) ^ om[i];
        }
        let mut dv = 0u8;
        let mut i = 1;
        while i <= l {
            dv ^= g.mul(c[i], g.exp[(ex * (i - 1)) % 255]);
            i += 2;
        }
        if dv == 0 {
            return None;
        }
        fix.push(g.div(g.mul(g.exp[p], o), dv));
    }
    for (k, &p) in pos.iter().enumerate() {
        cw[p] ^= fix[k];
    }
    if syndromes(cw, nr).iter().any(|&v| v != 0) {
        for (k, &p) in pos.iter().enumerate() {
            cw[p] ^= fix[k];
        }
        return None;
    }
    Some(l)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn corrects_up_to_twelve() {
        let data: Vec<u8> = (0..132u32).map(|i| (i * 37 + 5) as u8).collect();
        let mut cw = vec![0u8; 24 + data.len()];
        let (p, d) = cw.split_at_mut(24);
        parity(&data, p);
        d.copy_from_slice(&data);
        let good = cw.clone();
        assert_eq!(decode(&mut cw, 24), Some(0));
        for k in 0..12 {
            cw[k * 13 + 1] ^= 0x5A + k as u8;
        }
        assert_eq!(decode(&mut cw, 24), Some(12));
        assert_eq!(cw, good);
        for k in 0..13 {
            cw[k * 11] ^= 0x33;
        }
        let bad = cw.clone();
        assert_eq!(decode(&mut cw, 24), None);
        assert_eq!(cw, bad);
    }
}
