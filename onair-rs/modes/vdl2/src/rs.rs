// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Reed-Solomon codes over GF(2^8) in the libfec convention: field polynomial `poly`, `nroots` parity octets, generator roots
//! `alpha^(prim * (fcr + i))`, the first octet of a code word the highest power. Shortened code words (fewer than 255 octets) are
//! the full code with leading zeros left out. Errors only (Berlekamp-Massey, Chien search, Forney); a correction is checked by
//! recomputing the syndromes, so a miscorrection into a non-code word is refused.

/// A Reed-Solomon code.
pub struct Rs {
    exp: [u8; 512],
    log: [i32; 256],
    nroots: usize,
    /// Generator polynomial, highest degree first, the leading 1 left out.
    gpoly: Vec<u8>,
    /// The roots as field elements.
    roots: Vec<u8>,
    fcr: i32,
    prim: i32,
}

impl Rs {
    /// `poly`: the field polynomial with the x^8 bit (0x11D, 0x187), `nroots` parity octets, first root index `fcr`, root step `prim`.
    pub fn new(poly: u32, nroots: usize, fcr: i32, prim: i32) -> Rs {
        let mut exp = [0u8; 512];
        let mut log = [-1i32; 256];
        let mut x: u32 = 1;
        for i in 0..255 {
            exp[i] = x as u8;
            log[x as usize] = i as i32;
            x <<= 1;
            if x & 0x100 != 0 {
                x ^= poly;
            }
        }
        for i in 255..512 {
            exp[i] = exp[i - 255];
        }
        let mut rs = Rs {
            exp,
            log,
            nroots,
            gpoly: Vec::new(),
            roots: Vec::new(),
            fcr,
            prim,
        };
        rs.roots = (0..nroots)
            .map(|i| rs.pow_a(prim * (fcr + i as i32)))
            .collect();
        // generator: product of (x + root), coefficients lowest degree first while building
        let mut p = vec![1u8];
        for &r in &rs.roots {
            let mut q = vec![0u8; p.len() + 1];
            for (j, &c) in p.iter().enumerate() {
                q[j + 1] ^= c; // x * c
                q[j] ^= rs.mul(c, r);
            }
            p = q;
        }
        // p is lowest first with p[nroots] = 1; highest first without the leading 1
        rs.gpoly = (0..nroots).map(|i| p[nroots - 1 - i]).collect();
        rs
    }

    fn pow_a(&self, e: i32) -> u8 {
        self.exp[e.rem_euclid(255) as usize]
    }
    fn mul(&self, a: u8, b: u8) -> u8 {
        if a == 0 || b == 0 {
            0
        } else {
            self.exp[(self.log[a as usize] + self.log[b as usize]) as usize]
        }
    }
    fn div(&self, a: u8, b: u8) -> u8 {
        if a == 0 || b == 0 {
            0
        } else {
            self.exp[(self.log[a as usize] - self.log[b as usize] + 255) as usize]
        }
    }

    /// Parity octets.
    pub fn nroots(&self) -> usize {
        self.nroots
    }

    /// The parity of `data` (at most 255 - nroots octets).
    pub fn encode(&self, data: &[u8]) -> Vec<u8> {
        let n = self.nroots;
        let mut par = vec![0u8; n];
        for &d in data {
            let fb = d ^ par[0];
            par.rotate_left(1);
            par[n - 1] = 0;
            if fb != 0 {
                for j in 0..n {
                    par[j] ^= self.mul(fb, self.gpoly[j]);
                }
            }
        }
        par
    }

    fn syndromes(&self, cw: &[u8]) -> Vec<u8> {
        self.roots
            .iter()
            .map(|&r| cw.iter().fold(0u8, |v, &c| self.mul(v, r) ^ c))
            .collect()
    }

    /// Corrects a code word (data then parity, at most 255 octets) in place. Returns the octets corrected, or None.
    pub fn decode(&self, cw: &mut [u8]) -> Option<usize> {
        let n = cw.len();
        let nr = self.nroots;
        if n <= nr || n > 255 {
            return None;
        }
        let s = self.syndromes(cw);
        if s.iter().all(|&v| v == 0) {
            return Some(0);
        }
        // Berlekamp-Massey, lowest degree first
        let mut lam = vec![0u8; nr + 1];
        let mut b = vec![0u8; nr + 1];
        lam[0] = 1;
        b[0] = 1;
        let (mut l, mut m, mut bb) = (0usize, 1usize, 1u8);
        for k in 0..nr {
            let mut d = s[k];
            for i in 1..=l.min(k) {
                d ^= self.mul(lam[i], s[k - i]);
            }
            if d == 0 {
                m += 1;
                continue;
            }
            let t = lam.clone();
            let c = self.div(d, bb);
            for i in 0..=nr {
                if i + m <= nr {
                    lam[i + m] ^= self.mul(c, b[i]);
                }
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
        if l == 0 || l > nr / 2 {
            return None;
        }
        // evaluator Omega = S * Lambda mod x^nr
        let mut om = vec![0u8; nr];
        for i in 0..nr {
            for j in 0..=i.min(l) {
                om[i] ^= self.mul(lam[j], s[i - j]);
            }
        }
        let mut found = 0;
        let mut fix = Vec::new();
        for p in 0..n {
            let j = (n - 1 - p) as i32; // power of x of this position
            let x = self.pow_a(self.prim * j); // locator
            let xinv = self.div(1, x);
            let (mut v, mut dv, mut pw) = (0u8, 0u8, 1u8);
            for (i, &li) in lam.iter().enumerate().take(l + 1) {
                v ^= self.mul(li, pw);
                if i & 1 == 1 {
                    dv ^= self.mul(li, pw); // x * Lambda'(x) at x = X^-1
                }
                pw = self.mul(pw, xinv);
            }
            if v != 0 {
                continue;
            }
            let (mut ov, mut pw) = (0u8, 1u8);
            for &o in &om {
                ov ^= self.mul(o, pw);
                pw = self.mul(pw, xinv);
            }
            if dv == 0 {
                return None;
            }
            // e = X^(1 - fcr) Omega(X^-1) / Lambda'(X^-1), dv = X^-1 Lambda'(X^-1): e = X^(-fcr) Omega / dv
            let xf = self.pow_a(-self.prim * j * self.fcr);
            fix.push((p, self.mul(xf, self.div(ov, dv))));
            found += 1;
        }
        if found != l {
            return None;
        }
        let mut c2 = cw.to_vec();
        for &(p, e) in &fix {
            c2[p] ^= e;
        }
        if self.syndromes(&c2).iter().any(|&v| v != 0) {
            return None;
        }
        cw.copy_from_slice(&c2);
        Some(found)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::Rng;

    fn check(rs: &Rs, k: usize) {
        let mut r = Rng::new(k as u64);
        for t in 0..200 {
            let data: Vec<u8> = (0..k).map(|_| r.below(256) as u8).collect();
            let mut cw = data.clone();
            cw.extend(rs.encode(&data));
            assert_eq!(rs.decode(&mut cw.clone()), Some(0));
            let ne = t % (rs.nroots() / 2 + 1);
            let mut bad = cw.clone();
            let mut pos = Vec::new();
            while pos.len() < ne {
                let p = r.below(cw.len() as u64) as usize;
                if !pos.contains(&p) {
                    pos.push(p);
                    bad[p] ^= 1 + r.below(255) as u8;
                }
            }
            assert_eq!(rs.decode(&mut bad), Some(ne));
            assert_eq!(bad, cw);
        }
    }

    #[test]
    fn codes_correct_their_errors() {
        check(&Rs::new(0x187, 10, 120, 1), 62); // VDL Mode 3 (72, 62)
        check(&Rs::new(0x11D, 32, 121, 11), 20); // ADS-L
        check(&Rs::new(0x11D, 32, 121, 11), 120);
    }
}
