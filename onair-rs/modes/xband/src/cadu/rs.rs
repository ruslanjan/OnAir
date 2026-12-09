// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The layers above the demodulator, both directions (port of core/src/xband/xband_proto.cpp and the
// Reed-Solomon of core/src/ccsds/ccsds_tm.cpp): the CADU (sync word, randomiser, Reed-Solomon with
// interleave and shortening), the transfer frame header (AOS or TM), M_PDU to space packet reassembly
// and the packer of the test signal. Layouts from SatDump's pipelines (GPL-3.0, Copyright Aang23 and
// contributors), as the C++ has them.

use super::*;

impl Gf {
    #[inline]
    pub(super) fn mul(&self, a: u8, b: u8) -> u8 {
        if a == 0 || b == 0 {
            0
        } else {
            self.exp[(self.log[a as usize] + self.log[b as usize]) as usize]
        }
    }
    #[inline]
    pub(super) fn div(&self, a: u8, b: u8) -> u8 {
        if a == 0 || b == 0 {
            0
        } else {
            self.exp[((self.log[a as usize] + 255 - self.log[b as usize]) % 255) as usize]
        }
    }
    #[inline]
    pub(super) fn pow(&self, i: usize) -> u8 {
        self.exp[i % 255]
    }
}

impl Rs {
    pub fn new(e: usize, n: usize) -> Rs {
        let e = e.clamp(1, 16);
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
    /// The first k bytes of `cw` (n bytes) are data, the parity is written after them.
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
                for (r, re) in rem.iter_mut().enumerate() {
                    *re ^= gf.mul(fb, self.g[r + 1]);
                }
            }
        }
        let k = self.k();
        for (i, &r) in rem.iter().enumerate() {
            cw[k + i] = if dual { gf.to_dual[r as usize] } else { r };
        }
    }
    /// Corrects `cw` (n bytes) in place: the symbols corrected, None when it cannot (then unchanged).
    pub fn decode(&self, cw: &mut [u8], dual: bool) -> Option<usize> {
        if cw.len() < self.n {
            return None;
        }
        let gf = &*GF;
        let (n, p, fcr) = (self.n, 2 * self.e, 128 - self.e);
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
        if l > self.e {
            return None;
        }
        // Chien search over the degrees sent
        let mut locs = Vec::with_capacity(l);
        for e in 0..n {
            let xinv = gf.pow(PRIM * (255 - e % 255));
            let (mut acc, mut xp) = (0u8, 1u8);
            for &li in lambda.iter().take(l + 1) {
                acc ^= gf.mul(li, xp);
                xp = gf.mul(xp, xinv);
            }
            if acc == 0 {
                locs.push(e);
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
        for &e in &locs {
            let x = gf.pow(PRIM * e);
            let xinv = gf.pow(PRIM * (255 - e % 255));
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
            let xf = gf.pow((PRIM * e * fcr) % 255);
            let y = gf.mul(gf.div(gf.mul(num, x), den), gf.div(1, xf));
            fixed[n - 1 - e] ^= y;
        }
        for (c, f) in cw.iter_mut().zip(fixed) {
            *c = if dual { gf.to_dual[f as usize] } else { f };
        }
        Some(locs.len())
    }
}

/// The CCSDS pseudo-random sequence (from 0xFF, 0x48, 0x0E, 0xC0 ...), `n` bytes.
pub fn randomiser(n: usize) -> Vec<u8> {
    let mut out = Vec::with_capacity(n);
    let mut s: u32 = 0xFF;
    for _ in 0..n {
        let mut byte = 0u8;
        for _ in 0..8 {
            byte = (byte << 1) | (s & 1) as u8;
            let fb = (s ^ (s >> 3) ^ (s >> 5) ^ (s >> 7)) & 1;
            s = (s >> 1) | (fb << 7);
        }
        out.push(byte);
    }
    out
}

impl Cadu {
    pub fn new(l: &Link) -> Cadu {
        let parity = l.rs_i * 2 * l.rs_e;
        Cadu {
            l: *l,
            rs: (l.rs_i > 0).then(|| Rs::new(l.rs_e, 255 - l.rs_fill)),
            pn: if l.derand {
                randomiser(l.cadu.saturating_sub(l.derand_from))
            } else {
                Vec::new()
            },
            data: l.cadu.saturating_sub(4 + parity),
        }
    }
    /// The same link without the randomiser (Proba-1 and Proba-2).
    pub fn without_randomiser(l: &Link) -> Cadu {
        let mut nl = *l;
        nl.derand = false;
        Cadu::new(&nl)
    }
    /// Bytes of frame data after the sync word (no parity).
    pub fn data_bytes(&self) -> usize {
        self.data
    }
    pub(super) fn rnd(&self, c: &mut [u8]) {
        if self.l.derand {
            for (b, p) in c[self.l.derand_from..].iter_mut().zip(&self.pn) {
                *b ^= p;
            }
        }
    }
    /// In place: derandomise, Reed-Solomon. The symbols corrected, None when a word could not be corrected.
    pub fn decode(&self, c: &mut [u8]) -> Option<usize> {
        let l = &self.l;
        if c.len() < l.cadu || l.cadu < 4 {
            return None;
        }
        let c = &mut c[..l.cadu];
        if l.invert {
            for b in &mut c[4..] {
                *b ^= 0xFF;
            }
        }
        if !l.derand_after_rs {
            self.rnd(c);
        }
        let mut fixed = 0;
        let mut bad = false;
        if let Some(rs) = &self.rs {
            let n = rs.n();
            let mut w = vec![0u8; n];
            for i in 0..l.rs_i {
                for (j, wj) in w.iter_mut().enumerate() {
                    *wj = c[4 + i + j * l.rs_i];
                }
                match rs.decode(&mut w, true) {
                    None => bad = true,
                    Some(e) => {
                        fixed += e;
                        if e > 0 {
                            for (j, &wj) in w.iter().enumerate() {
                                c[4 + i + j * l.rs_i] = wj;
                            }
                        }
                    }
                }
            }
        }
        if l.derand_after_rs {
            self.rnd(c);
        }
        if bad { None } else { Some(fixed) }
    }
    /// `c[4..]` holds the frame; the parity, the randomiser and the sync word are put in.
    pub fn encode(&self, c: &mut [u8]) {
        let l = &self.l;
        if c.len() < l.cadu || l.cadu < 4 {
            return;
        }
        let c = &mut c[..l.cadu];
        c[..4].copy_from_slice(&ASM.to_be_bytes());
        if l.derand_after_rs {
            self.rnd(c);
        }
        if let Some(rs) = &self.rs {
            let n = rs.n();
            let mut w = vec![0u8; n];
            for i in 0..l.rs_i {
                for (j, wj) in w.iter_mut().enumerate().take(rs.k()) {
                    *wj = c[4 + i + j * l.rs_i];
                }
                rs.encode(&mut w, true);
                for (j, &wj) in w.iter().enumerate().skip(rs.k()) {
                    c[4 + i + j * l.rs_i] = wj;
                }
            }
        }
        if !l.derand_after_rs {
            self.rnd(c);
        }
        if l.invert {
            for b in &mut c[4..] {
                *b ^= 0xFF;
            }
        }
    }
}
