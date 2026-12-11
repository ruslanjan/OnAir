// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Reed-Solomon codes of UAT (RTCA DO-282B 2.2.3): GF(256) with the field polynomial 0x187, first consecutive root
//! alpha^120, primitive element alpha. Basic downlink frames are RS(30,18), long ones RS(48,34), the six blocks of an
//! uplink frame RS(92,72). The decoder takes erasures (byte indices the demodulator trusts least).
//! The parameters are those dump978 (Oliver Jowett) passes to Phil Karn's libfec; this is a new implementation
//! (Berlekamp-Massey with erasures, Chien search, Forney), not a copy of libfec.

use std::sync::LazyLock;

const POLY: u32 = 0x187;
const FCR: usize = 120;

struct Gf {
    exp: [u8; 512],
    log: [u16; 256],
}

static GF: LazyLock<Gf> = LazyLock::new(|| {
    let mut exp = [0u8; 512];
    let mut log = [0u16; 256];
    let mut x = 1u32;
    for i in 0..255 {
        exp[i] = x as u8;
        log[x as usize] = i as u16;
        x <<= 1;
        if x & 0x100 != 0 {
            x ^= POLY;
        }
    }
    for i in 255..512 {
        exp[i] = exp[i - 255];
    }
    Gf { exp, log }
});

fn mul(a: u8, b: u8) -> u8 {
    if a == 0 || b == 0 {
        return 0;
    }
    let g = &*GF;
    g.exp[g.log[a as usize] as usize + g.log[b as usize] as usize]
}
fn inv(a: u8) -> u8 {
    let g = &*GF;
    g.exp[(255 - g.log[a as usize] as usize) % 255]
}
/// alpha^e for any e.
fn pow_a(e: i64) -> u8 {
    GF.exp[e.rem_euclid(255) as usize]
}
/// p(x) at x, coefficients lowest degree first.
fn eval(p: &[u8], x: u8) -> u8 {
    p.iter().rev().fold(0u8, |acc, &c| mul(acc, x) ^ c)
}

/// One code: `n` bytes of which the last `nroots` are parity.
pub struct Rs {
    pub n: usize,
    pub nroots: usize,
    /// Generator polynomial, highest degree first, monic (gen[0] = 1).
    gen_poly: Vec<u8>,
}

/// Basic downlink frame: 18 data + 12 parity bytes.
pub static SHORT: LazyLock<Rs> = LazyLock::new(|| Rs::new(30, 12));
/// Long downlink frame: 34 data + 14 parity bytes.
pub static LONG: LazyLock<Rs> = LazyLock::new(|| Rs::new(48, 14));
/// One uplink block: 72 data + 20 parity bytes.
pub static UPLINK: LazyLock<Rs> = LazyLock::new(|| Rs::new(92, 20));

impl Rs {
    pub fn new(n: usize, nroots: usize) -> Rs {
        // g(x) = prod (x - alpha^(fcr + i))
        let mut g = vec![1u8];
        for i in 0..nroots {
            let r = pow_a((FCR + i) as i64);
            let mut ng = vec![0u8; g.len() + 1];
            for (k, &c) in g.iter().enumerate() {
                ng[k] ^= c;
                ng[k + 1] ^= mul(c, r);
            }
            g = ng;
        }
        Rs {
            n,
            nroots,
            gen_poly: g,
        }
    }

    /// Fills the parity bytes (the last `nroots` of `cw`) from the data before them.
    pub fn encode(&self, cw: &mut [u8]) {
        let k = self.n - self.nroots;
        if cw.len() < self.n {
            return;
        }
        let mut rem = vec![0u8; self.nroots];
        for &d in &cw[..k] {
            let f = d ^ rem[0];
            rem.rotate_left(1);
            rem[self.nroots - 1] = 0;
            if f != 0 {
                for j in 0..self.nroots {
                    rem[j] ^= mul(f, self.gen_poly[j + 1]);
                }
            }
        }
        cw[k..self.n].copy_from_slice(&rem);
    }

    fn syndromes(&self, cw: &[u8]) -> Vec<u8> {
        (0..self.nroots)
            .map(|i| {
                let x = pow_a((FCR + i) as i64);
                cw[..self.n].iter().fold(0u8, |acc, &c| mul(acc, x) ^ c)
            })
            .collect()
    }

    /// Corrects `cw` in place: errors and the erasures at the byte indices `eras`. Returns the number of bytes the
    /// correction located (errors plus erasures), or `None` (and `cw` unchanged) when the word cannot be corrected.
    pub fn decode(&self, cw: &mut [u8], eras: &[usize]) -> Option<usize> {
        if cw.len() < self.n || eras.len() > self.nroots || eras.iter().any(|&e| e >= self.n) {
            return None;
        }
        let s = self.syndromes(cw);
        if s.iter().all(|&v| v == 0) {
            return Some(0);
        }
        let n = self.n;
        let nr = self.nroots;
        // erasure locator: prod (1 - X x), X = alpha^(n-1-j)
        let mut lambda = vec![0u8; nr + 1];
        lambda[0] = 1;
        for &j in eras {
            let x = pow_a((n - 1 - j) as i64);
            for k in (1..=nr).rev() {
                lambda[k] ^= mul(x, lambda[k - 1]);
            }
        }
        let ne = eras.len();
        let mut b = lambda.clone();
        let mut l = ne;
        for r in ne + 1..=nr {
            let mut d = 0u8;
            for i in 0..r {
                d ^= mul(lambda[i], s[r - 1 - i]);
            }
            // b = x b
            b.rotate_right(1);
            b[0] = 0;
            if d == 0 {
                continue;
            }
            let t: Vec<u8> = (0..=nr).map(|i| lambda[i] ^ mul(d, b[i])).collect();
            if 2 * l < r + ne {
                // the shift above is undone: b = lambda / d
                l = r + ne - l;
                let di = inv(d);
                for i in 0..=nr {
                    b[i] = mul(lambda[i], di);
                }
            }
            lambda = t;
        }
        let deg = lambda.iter().rposition(|&c| c != 0).unwrap_or(0);
        if deg == 0 || deg > nr {
            return None;
        }
        // Chien search over the n positions
        let mut locs = Vec::with_capacity(deg);
        for j in 0..n {
            let xinv = pow_a(-((n - 1 - j) as i64));
            if eval(&lambda, xinv) == 0 {
                locs.push(j);
            }
        }
        if locs.len() != deg {
            return None;
        }
        // omega = S lambda mod x^nr
        let mut omega = vec![0u8; nr];
        for i in 0..nr {
            for k in 0..=i.min(deg) {
                omega[i] ^= mul(lambda[k], s[i - k]);
            }
        }
        let mut out = cw[..n].to_vec();
        for &j in &locs {
            let e = (n - 1 - j) as i64;
            let xinv = pow_a(-e);
            let num = eval(&omega, xinv);
            // lambda'(x) = sum over odd k of lambda[k] x^(k-1)
            let mut den = 0u8;
            let mut k = 1;
            while k <= deg {
                den ^= mul(lambda[k], pow_a(-e * (k as i64 - 1)));
                k += 2;
            }
            if den == 0 {
                return None;
            }
            // Forney with first root alpha^fcr: e = X^(1-fcr) omega(X^-1) / lambda'(X^-1)
            let v = mul(mul(num, inv(den)), pow_a(e * (1 - FCR as i64)));
            out[j] ^= v;
        }
        if self.syndromes(&out).iter().any(|&v| v != 0) {
            return None;
        }
        cw[..n].copy_from_slice(&out);
        Some(deg)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::Noise;

    #[test]
    fn corrects_errors_and_erasures() {
        let mut r = Noise::new(5);
        for code in [&*SHORT, &*LONG, &*UPLINK] {
            for trial in 0..200 {
                let mut cw: Vec<u8> = (0..code.n).map(|_| r.next_u64() as u8).collect();
                code.encode(&mut cw);
                assert_eq!(code.decode(&mut cw.clone(), &[]), Some(0));
                let ne = trial % (code.nroots / 2 + 1);
                let nera = (trial / 7) % 3;
                if 2 * ne + nera > code.nroots {
                    continue;
                }
                let mut bad = cw.clone();
                let mut pos: Vec<usize> = Vec::new();
                while pos.len() < ne + nera {
                    let p = (r.next_u64() % code.n as u64) as usize;
                    if !pos.contains(&p) {
                        pos.push(p);
                    }
                }
                for &p in &pos {
                    bad[p] ^= 1 + (r.next_u64() % 255) as u8;
                }
                let got = code.decode(&mut bad, &pos[ne..]);
                assert_eq!(bad, cw, "n {} errors {ne} erasures {nera}", code.n);
                assert_eq!(got, Some(ne + nera));
            }
            // too many errors: never a wrong word passed as good silently changed
            let mut cw: Vec<u8> = (0..code.n).map(|_| r.next_u64() as u8).collect();
            code.encode(&mut cw);
            let mut bad = cw.clone();
            for p in 0..code.nroots {
                bad[p * 2] ^= 0x5A;
            }
            let keep = bad.clone();
            if code.decode(&mut bad, &[]).is_none() {
                assert_eq!(bad, keep);
            }
        }
    }

    #[test]
    fn do282_test_vector() {
        // dump978 fec_tests: a basic frame with byte errors in it
        let mut v =
            crate::util::unhex("FF8196782DD44238C1453855F89980C7524F5970940ED83AD89CE7A9BEF8");
        let n = SHORT.decode(&mut v, &[]).unwrap();
        assert!(n <= 6);
        assert_eq!(crate::util::hex(&v[..4]), "007E6987");
    }
}
