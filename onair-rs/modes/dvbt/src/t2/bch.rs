// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The shortened binary BCH codes of DVB-T2 (EN 302 755 section 6.1.1): normal frames over GF(2^16) (x^16 + x^5 +
//! x^3 + x^2 + 1), short frames and L1 over GF(2^14) (x^14 + x^5 + x^3 + x + 1), the generator the product of the
//! minimal polynomials of alpha, alpha^3, ..., alpha^(2t-1). Bits one per byte, the first bit the highest power.
//! Decoding divides by the generator a byte at a time (a clean word stops there), then syndromes from the
//! remainder, Berlekamp-Massey and a Chien search over the positions of the shortened word.

const W: usize = 3; // the remainder register: 192 bits, MSB aligned

/// One code (field, t).
pub struct Bch {
    m: u32,
    t: usize,
    deg: usize,
    nf: usize,
    exp: Vec<u16>,
    log: Vec<u16>,
    /// The generator without x^deg, MSB aligned like the register.
    gpoly: [u64; W],
    table: Vec<[u64; W]>,
}

fn shl(r: &mut [u64; W], s: u32) {
    // s < 64
    if s == 0 {
        return;
    }
    r[0] = (r[0] << s) | (r[1] >> (64 - s));
    r[1] = (r[1] << s) | (r[2] >> (64 - s));
    r[2] <<= s;
}

impl Bch {
    pub fn new(short: bool, t: usize) -> Option<Bch> {
        if t == 0 || t > 12 {
            return None;
        }
        let (m, prim) = if short {
            (14u32, 0x402Bu32)
        } else {
            (16, 0x1002D)
        };
        let nf = (1usize << m) - 1;
        let mut exp = vec![0u16; 2 * nf + 2];
        let mut log = vec![0u16; nf + 1];
        let mut x = 1u32;
        for i in 0..nf {
            exp[i] = x as u16;
            log[x as usize] = i as u16;
            x <<= 1;
            if x & (1 << m) != 0 {
                x ^= prim;
            }
        }
        for i in nf..exp.len() {
            exp[i] = exp[i - nf];
        }
        let mut b = Bch {
            m,
            t,
            deg: 0,
            nf,
            exp,
            log,
            gpoly: [0; W],
            table: Vec::new(),
        };
        // generator: product of the minimal polynomials of alpha^(2i+1)
        let mut g: Vec<u8> = vec![1]; // coefficients, index = power
        let mut used = vec![false; nf];
        for i in 0..t {
            let j = 2 * i + 1;
            if used[j % nf] {
                continue;
            }
            // conjugates j, 2j, 4j, ...
            let mut conj = Vec::new();
            let mut c = j % nf;
            while !used[c] {
                used[c] = true;
                conj.push(c);
                c = (2 * c) % nf;
            }
            // product of (x + alpha^c) over GF(2^m)
            let mut p: Vec<u16> = vec![1];
            for &c in &conj {
                let a = b.exp[c];
                let mut q = vec![0u16; p.len() + 1];
                for (d, &v) in p.iter().enumerate() {
                    q[d + 1] ^= v;
                    q[d] ^= b.mul(v, a);
                }
                p = q;
            }
            let mp: Vec<u8> = p.iter().map(|&v| (v & 1) as u8).collect();
            let mut q = vec![0u8; g.len() + mp.len() - 1];
            for (a, &ga) in g.iter().enumerate() {
                if ga == 0 {
                    continue;
                }
                for (bb, &mb) in mp.iter().enumerate() {
                    q[a + bb] ^= mb;
                }
            }
            g = q;
        }
        let deg = g.len() - 1;
        if !(8..=64 * W).contains(&deg) {
            return None;
        }
        b.deg = deg;
        // coefficient x^i (i < deg) at register bit (192 - deg + i), bit index counted from the LSB of the 192-bit word
        for (i, &v) in g.iter().enumerate().take(deg) {
            if v != 0 {
                let pos = 64 * W - deg + i;
                b.gpoly[W - 1 - pos / 64] |= 1u64 << (pos % 64);
            }
        }
        // byte table: the remainder change for a top byte
        b.table = (0..256u32)
            .map(|v| {
                let mut r = [0u64; W];
                r[0] = (v as u64) << 56;
                for _ in 0..8 {
                    let top = r[0] >> 63;
                    shl(&mut r, 1);
                    if top != 0 {
                        for k in 0..W {
                            r[k] ^= b.gpoly[k];
                        }
                    }
                }
                r
            })
            .collect();
        Some(b)
    }

    pub fn parity_bits(&self) -> usize {
        self.deg
    }

    fn mul(&self, a: u16, b: u16) -> u16 {
        if a == 0 || b == 0 {
            return 0;
        }
        self.exp[self.log[a as usize] as usize + self.log[b as usize] as usize]
    }

    /// The bits (highest power first) times x^deg, modulo the generator.
    fn remainder(&self, bits: &[u8]) -> [u64; W] {
        let mut r = [0u64; W];
        let mut chunks = bits.chunks_exact(8);
        for c in &mut chunks {
            let mut byte = 0u32;
            for &v in c {
                byte = (byte << 1) | (v & 1) as u32;
            }
            let top = ((r[0] >> 56) as u32 ^ byte) as usize;
            shl(&mut r, 8);
            let t = &self.table[top];
            for k in 0..W {
                r[k] ^= t[k];
            }
        }
        for &v in chunks.remainder() {
            let top = (r[0] >> 63) ^ (v & 1) as u64;
            shl(&mut r, 1);
            if top != 0 {
                for k in 0..W {
                    r[k] ^= self.gpoly[k];
                }
            }
        }
        r
    }

    fn reg_bit(r: &[u64; W], pos: usize) -> u8 {
        ((r[W - 1 - pos / 64] >> (pos % 64)) & 1) as u8
    }

    /// Appends the parity of `bits[..k]` at `bits[k..k + parity_bits()]`.
    pub fn encode(&self, bits: &mut [u8], k: usize) -> bool {
        if bits.len() < k + self.deg {
            return false;
        }
        // the register computes msg(x) x^deg mod g(x) (the augmented division)
        let r2 = self.remainder(&bits[..k]);
        let mut z = vec![0u8; self.deg];
        for (i, v) in z.iter_mut().enumerate() {
            // parity bit i is the coefficient of x^(deg-1-i)
            *v = Self::reg_bit(&r2, 64 * W - 1 - i);
        }
        bits[k..k + self.deg].copy_from_slice(&z);
        true
    }

    /// Corrects up to t errors in `bits` (the whole shortened codeword). Returns the bits corrected, or -1.
    pub fn decode(&self, bits: &mut [u8]) -> i32 {
        let n = bits.len();
        if n <= self.deg || n > self.nf {
            return -1;
        }
        let r = self.remainder(bits);
        if r.iter().all(|&v| v == 0) {
            return 0;
        }
        // the remainder polynomial: coefficient of x^i at register bit 192 - deg + i
        let rem: Vec<usize> = (0..self.deg)
            .filter(|&i| Self::reg_bit(&r, 64 * W - self.deg + i) != 0)
            .collect();
        let t2 = 2 * self.t;
        let mut s = vec![0u16; t2 + 1];
        for (j, sj) in s.iter_mut().enumerate().skip(1) {
            // rem = c(x) x^deg mod g: S_j = rem(alpha^j) alpha^(-j deg)
            let mut v = 0u16;
            for &i in &rem {
                v ^= self.exp[(i * j) % self.nf];
            }
            let back = (self.nf - (j * self.deg) % self.nf) % self.nf;
            *sj = if v == 0 {
                0
            } else {
                self.exp[self.log[v as usize] as usize + back]
            };
        }
        // Berlekamp-Massey
        let mut c = vec![0u16; t2 + 2];
        let mut bb = vec![0u16; t2 + 2];
        c[0] = 1;
        bb[0] = 1;
        let (mut l, mut mm, mut bd) = (0usize, 1usize, 1u16);
        for nn in 0..t2 {
            let mut d = s[nn + 1];
            for i in 1..=l {
                d ^= self.mul(c[i], s[nn + 1 - i]);
            }
            if d == 0 {
                mm += 1;
            } else {
                let coef = self.mul(d, self.inv(bd));
                let tcopy = c.clone();
                for i in 0..(t2 + 2 - mm) {
                    c[i + mm] ^= self.mul(coef, bb[i]);
                }
                if 2 * l <= nn {
                    l = nn + 1 - l;
                    bb = tcopy;
                    bd = d;
                    mm = 1;
                } else {
                    mm += 1;
                }
            }
        }
        if l == 0 || l > self.t {
            return -1;
        }
        // Chien search over the powers 0..n-1 (bit b holds power n-1-b): Lambda(alpha^-p) = 0
        let mut terms: Vec<u16> = c[1..=l].to_vec();
        let steps: Vec<usize> = (1..=l).map(|j| (self.nf - j % self.nf) % self.nf).collect();
        let mut found = 0;
        for p in 0..n {
            let mut v = 1u16;
            for &tm in &terms {
                v ^= tm;
            }
            if v == 0 {
                bits[n - 1 - p] ^= 1;
                found += 1;
            }
            for (tm, &st) in terms.iter_mut().zip(&steps) {
                if *tm != 0 {
                    *tm = self.exp[self.log[*tm as usize] as usize + st];
                }
            }
        }
        if found != l {
            return -1;
        }
        found as i32
    }

    fn inv(&self, a: u16) -> u16 {
        if a == 0 {
            return 0;
        }
        self.exp[(self.nf - self.log[a as usize] as usize) % self.nf]
    }

    pub fn field_bits(&self) -> u32 {
        self.m
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn generator_matches_standard() {
        // DVB-S2 / T2 normal frames, t = 12: degree 192; short: 168
        assert_eq!(Bch::new(false, 12).unwrap().parity_bits(), 192);
        assert_eq!(Bch::new(false, 10).unwrap().parity_bits(), 160);
        assert_eq!(Bch::new(true, 12).unwrap().parity_bits(), 168);
    }

    #[test]
    fn corrects_t_errors() {
        for (short, t, k) in [
            (false, 12, 32208usize),
            (false, 10, 43040),
            (true, 12, 7032),
            (true, 12, 3072),
        ] {
            let b = Bch::new(short, t).unwrap();
            let mut bits = vec![0u8; k + b.parity_bits()];
            let mut s = 99u32;
            for v in bits[..k].iter_mut() {
                s = s.wrapping_mul(1103515245).wrapping_add(12345);
                *v = ((s >> 16) & 1) as u8;
            }
            assert!(b.encode(&mut bits, k));
            let clean = bits.clone();
            let nb = bits.len();
            assert_eq!(b.decode(&mut bits), 0);
            for i in 0..t {
                bits[(i * 7919 + 3) % nb] ^= 1;
            }
            assert_eq!(b.decode(&mut bits), t as i32, "short {short} t {t}");
            assert_eq!(bits, clean);
            for i in 0..t + 2 {
                bits[(i * 104729 + 11) % nb] ^= 1;
            }
            assert!(b.decode(&mut bits) < 0 || bits != clean);
        }
    }
}

#[cfg(test)]
mod std_check {
    use super::*;

    #[test]
    fn generators_match_standard_tables() {
        let mul = |a: &[u8], c: &[u8]| {
            let mut q = vec![0u8; a.len() + c.len() - 1];
            for (i, &x) in a.iter().enumerate() {
                for (j, &y) in c.iter().enumerate() {
                    q[i + j] ^= x & y;
                }
            }
            q
        };
        for short in [false, true] {
            let mut g = vec![1u8];
            for t in 1..=12usize {
                let row: &[u8] = if short {
                    &onair_fec::bch_tables::SHORT[t - 1]
                } else {
                    &onair_fec::bch_tables::NORMAL[t - 1]
                };
                g = mul(&g, row);
                let b = Bch::new(short, t).unwrap();
                assert_eq!(b.deg, g.len() - 1);
                for i in 0..b.deg {
                    let pos = 64 * W - b.deg + i;
                    assert_eq!(
                        Bch::reg_bit(&b.gpoly, pos),
                        g[i],
                        "short {short} t {t} coef {i}"
                    );
                }
            }
        }
    }
}
