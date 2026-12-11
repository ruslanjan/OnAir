// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CCSDS Reed-Solomon over GF(256) with E = 16 (RS(255,223)) or E = 8 (RS(255,239)), shortened to any length, in the conventional
//! or the dual basis (port of `ccsds::Rs` in core/src/ccsds/ccsds_tm.cpp, itself adapted from DecSAT by Arclamp, GPL-3.0-or-later).

use std::sync::LazyLock;

struct Gf {
    exp: [u8; 512],
    log: [u8; 256],
    to_dual: [u8; 256],
    from_dual: [u8; 256],
}

impl Gf {
    #[inline]
    fn mul(&self, a: u8, b: u8) -> u8 {
        if a == 0 || b == 0 {
            0
        } else {
            self.exp[self.log[a as usize] as usize + self.log[b as usize] as usize]
        }
    }
    #[inline]
    fn div(&self, a: u8, b: u8) -> u8 {
        if a == 0 || b == 0 {
            0
        } else {
            self.exp[(self.log[a as usize] as usize + 255 - self.log[b as usize] as usize) % 255]
        }
    }
    #[inline]
    fn pow(&self, i: usize) -> u8 {
        self.exp[i % 255]
    }
}

static GF: LazyLock<Gf> = LazyLock::new(|| {
    let mut g = Gf {
        exp: [0; 512],
        log: [0; 256],
        to_dual: [0; 256],
        from_dual: [0; 256],
    };
    let mut x: u32 = 1;
    for i in 0..255 {
        g.exp[i] = x as u8;
        g.log[x as usize] = i as u8;
        x <<= 1;
        if x & 0x100 != 0 {
            x ^= 0x187;
        }
    }
    for i in 255..512 {
        g.exp[i] = g.exp[i - 255];
    }
    const TAL: [u8; 8] = [0x8d, 0xef, 0xec, 0x86, 0xfa, 0x99, 0xaf, 0x7b];
    for v in 0..256usize {
        let mut d = 0u8;
        for k in 0..8 {
            if v & (1 << k) != 0 {
                d ^= TAL[7 - k];
            }
        }
        g.to_dual[v] = d;
        g.from_dual[d as usize] = v as u8;
    }
    g
});

const PRIM: usize = 11;

/// A Reed-Solomon code with `e` correctable symbols and code words of `n` symbols (n <= 255, shortened from the front).
#[derive(Clone, Debug)]
pub struct Rs {
    e: usize,
    n: usize,
    g: Vec<u8>,
}

impl Rs {
    pub fn new(e: usize, n: usize) -> Self {
        let e = e.clamp(1, 64);
        let n = n.clamp(2 * e + 1, 255);
        let gf = &*GF;
        let mut g = vec![1u8];
        for j in (128 - e)..(128 + e) {
            let root = gf.pow(PRIM * j);
            let mut next = vec![0u8; g.len() + 1];
            for (i, &gi) in g.iter().enumerate() {
                next[i] ^= gi;
                next[i + 1] ^= gf.mul(gi, root);
            }
            g = next;
        }
        Rs { e, n, g }
    }
    pub fn n(&self) -> usize {
        self.n
    }
    pub fn k(&self) -> usize {
        self.n - 2 * self.e
    }

    /// `cw[..k]` holds the data; the check symbols are written to `cw[k..n]`.
    pub fn encode(&self, cw: &mut [u8], dual: bool) {
        if cw.len() < self.n {
            return;
        }
        let gf = &*GF;
        let p = 2 * self.e;
        let mut rem = vec![0u8; p];
        for &c in cw.iter().take(self.k()) {
            let m = if dual { gf.from_dual[c as usize] } else { c };
            let fb = m ^ rem[0];
            rem.rotate_left(1);
            rem[p - 1] = 0;
            if fb != 0 {
                for r in 0..p {
                    rem[r] ^= gf.mul(fb, self.g[r + 1]);
                }
            }
        }
        let k = self.k();
        for i in 0..p {
            cw[k + i] = if dual {
                gf.to_dual[rem[i] as usize]
            } else {
                rem[i]
            };
        }
    }

    /// Corrects `cw[..n]` in place. Some(errors corrected) or None (the word is left as it was).
    pub fn decode(&self, cw: &mut [u8], dual: bool) -> Option<usize> {
        if cw.len() < self.n {
            return None;
        }
        let gf = &*GF;
        let (n, e) = (self.n, self.e);
        let p = 2 * e;
        let fcr = 128 - e;
        let conv: Vec<u8> = cw[..n]
            .iter()
            .map(|&c| if dual { gf.from_dual[c as usize] } else { c })
            .collect();
        let mut s = vec![0u8; p];
        let mut clean = true;
        for (i, si) in s.iter_mut().enumerate() {
            let x = gf.pow(PRIM * (fcr + i));
            let mut acc = 0u8;
            for &c in &conv {
                acc = gf.mul(acc, x) ^ c;
            }
            *si = acc;
            clean &= acc == 0;
        }
        if clean {
            return Some(0);
        }
        // Berlekamp-Massey
        let mut lambda = vec![0u8; p + 1];
        lambda[0] = 1;
        let mut b = lambda.clone();
        let (mut l, mut m) = (0usize, 1usize);
        let mut bb = 1u8;
        for r in 0..p {
            let mut d = s[r];
            for i in 1..=l {
                d ^= gf.mul(lambda[i], s[r - i]);
            }
            if d == 0 {
                m += 1;
            } else if 2 * l <= r {
                let t = lambda.clone();
                let coef = gf.div(d, bb);
                for i in m..=p {
                    lambda[i] ^= gf.mul(coef, b[i - m]);
                }
                l = r + 1 - l;
                b = t;
                bb = d;
                m = 1;
            } else {
                let coef = gf.div(d, bb);
                for i in m..=p {
                    lambda[i] ^= gf.mul(coef, b[i - m]);
                }
                m += 1;
            }
        }
        if l > e {
            return None;
        }
        // Chien search over the degrees actually sent
        let mut locs = Vec::with_capacity(l);
        for pos in 0..n {
            let xinv = gf.pow(PRIM * (255 - pos % 255));
            let (mut acc, mut xp) = (0u8, 1u8);
            for &li in lambda.iter().take(l + 1) {
                acc ^= gf.mul(li, xp);
                xp = gf.mul(xp, xinv);
            }
            if acc == 0 {
                locs.push(pos);
                if locs.len() > l {
                    return None;
                }
            }
        }
        if locs.len() != l {
            return None;
        }
        let mut omega = vec![0u8; p];
        for (i, o) in omega.iter_mut().enumerate() {
            let mut acc = 0u8;
            for j in 0..=i.min(l) {
                acc ^= gf.mul(lambda[j], s[i - j]);
            }
            *o = acc;
        }
        let mut fixed = conv;
        for &pos in &locs {
            let x = gf.pow(PRIM * pos);
            let xinv = gf.pow(PRIM * (255 - pos % 255));
            let (mut num, mut xp) = (0u8, 1u8);
            for &o in &omega {
                num ^= gf.mul(o, xp);
                xp = gf.mul(xp, xinv);
            }
            let mut den = 0u8;
            let mut i = 1;
            while i <= l {
                let mut t = lambda[i];
                for _ in 0..i - 1 {
                    t = gf.mul(t, xinv);
                }
                den ^= t;
                i += 2;
            }
            if den == 0 {
                return None;
            }
            let xf = gf.pow((PRIM * pos * fcr) % 255);
            let y = gf.mul(gf.div(gf.mul(num, x), den), gf.div(1, xf));
            fixed[n - 1 - pos] ^= y;
        }
        for (c, f) in cw.iter_mut().zip(fixed) {
            *c = if dual { gf.to_dual[f as usize] } else { f };
        }
        Some(locs.len())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn corrects_up_to_e() {
        for &(e, n) in &[(16usize, 255usize), (8, 255), (16, 252), (8, 200)] {
            for dual in [false, true] {
                let rs = Rs::new(e, n);
                let mut cw: Vec<u8> = (0..n).map(|i| (i * 37 + 11) as u8).collect();
                rs.encode(&mut cw, dual);
                let good = cw.clone();
                assert_eq!(rs.decode(&mut cw.clone(), dual), Some(0));
                for k in 0..e {
                    cw[(k * 13 + 5) % n] ^= 0x5A + k as u8;
                }
                assert_eq!(rs.decode(&mut cw, dual), Some(e));
                assert_eq!(cw, good);
                for k in 0..e + 3 {
                    cw[(k * 7 + 1) % n] ^= 0xA5;
                }
                let before = cw.clone();
                if rs.decode(&mut cw, dual).is_none() {
                    assert_eq!(cw, before);
                }
            }
        }
    }

    #[test]
    fn matches_wxsat_rs() {
        // the E = 16 full-length code is the one of the wxsat crate
        let data: Vec<u8> = (0..223).map(|i| (i * 7 + 3) as u8).collect();
        for dual in [false, true] {
            let par = rusty_air_sdr_mode_wxsat::ccsds::rs_encode(&data, dual);
            let mut cw = data.clone();
            cw.resize(255, 0);
            Rs::new(16, 255).encode(&mut cw, dual);
            assert_eq!(&cw[223..], &par[..]);
        }
    }
}
