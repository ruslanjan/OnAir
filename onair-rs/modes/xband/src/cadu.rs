// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The layers above the demodulator, both directions (port of core/src/xband/xband_proto.cpp and the
//! Reed-Solomon of core/src/ccsds/ccsds_tm.cpp): the CADU (sync word, randomiser, Reed-Solomon with
//! interleave and shortening), the transfer frame header (AOS or TM), M_PDU to space packet reassembly
//! and the packer of the test signal. Layouts from SatDump's pipelines (GPL-3.0, Copyright Aang23 and
//! contributors), as the C++ has them.

use crate::link::Link;
use std::sync::LazyLock;

pub const ASM: u32 = 0x1ACF_FC1D;

// ------------------------------------------------------------------ GF(256) of CCSDS (x^8+x^7+x^2+x+1)
struct Gf {
    exp: [u8; 512],
    log: [u16; 256],
    to_dual: [u8; 256],
    from_dual: [u8; 256],
}

impl Gf {
    #[inline]
    fn mul(&self, a: u8, b: u8) -> u8 {
        if a == 0 || b == 0 {
            0
        } else {
            self.exp[(self.log[a as usize] + self.log[b as usize]) as usize]
        }
    }
    #[inline]
    fn div(&self, a: u8, b: u8) -> u8 {
        if a == 0 || b == 0 {
            0
        } else {
            self.exp[((self.log[a as usize] + 255 - self.log[b as usize]) % 255) as usize]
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
        g.log[x as usize] = i as u16;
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

/// A CCSDS Reed-Solomon code: E = 8 or 16 (t = E), n <= 255 (shortened), in the dual basis or not.
#[derive(Clone, Debug)]
pub struct Rs {
    e: usize,
    n: usize,
    g: Vec<u8>,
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

/// The CADU of a link.
#[derive(Clone, Debug)]
pub struct Cadu {
    l: Link,
    rs: Option<Rs>,
    pn: Vec<u8>,
    data: usize,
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
    fn rnd(&self, c: &mut [u8]) {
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

/// The transfer frame header of a CADU (which starts at its sync word).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Header {
    pub scid: u32,
    pub vcid: u32,
    pub counter: u32,
    pub fhp: usize,
    /// Offset of the M_PDU data in the CADU.
    pub data: usize,
}

pub fn parse_header(l: &Link, c: &[u8]) -> Option<Header> {
    if l.tm_frames {
        if c.len() < 10 {
            return None;
        }
        return Some(Header {
            scid: ((c[4] as u32 & 0x3F) << 4) | (c[5] as u32 >> 4),
            vcid: (c[5] as u32 >> 1) & 7,
            counter: c[7] as u32,
            fhp: ((c[8] as usize & 7) << 8) | c[9] as usize,
            data: 10,
        });
    }
    let m = 10 + l.insert_zone;
    if c.len() < m + 2 {
        return None;
    }
    Some(Header {
        scid: ((c[4] as u32 & 0x3F) << 2) | (c[5] as u32 >> 6),
        vcid: c[5] as u32 & 0x3F,
        counter: (c[6] as u32) << 16 | (c[7] as u32) << 8 | c[8] as u32,
        fhp: ((c[m] as usize & 7) << 8) | c[m + 1] as usize,
        data: m + 2,
    })
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Packet {
    pub apid: u16,
    pub seq_flag: u8,
    pub seq: u16,
    /// The packet data field (the 6-byte primary header is not in it).
    pub data: Vec<u8>,
}

const MAX_PACKET: usize = 70_000;

/// Packets of one virtual channel across frames; a gap in the frame counter drops the packet being built.
#[derive(Clone, Debug, Default)]
pub struct Demux {
    buf: Vec<u8>,
    have: bool,
    last: Option<u32>,
    pub packets: u64,
    pub dropped: u64,
}

impl Demux {
    pub fn reset(&mut self) {
        self.buf.clear();
        self.have = false;
        self.last = None;
    }
    fn take(&mut self, p: &[u8], out: &mut Vec<Packet>) {
        self.buf.extend_from_slice(p);
        let mut at = 0usize;
        while self.buf.len() - at >= 6 {
            let h = &self.buf[at..at + 6];
            if h[0] >> 5 != 0 {
                self.have = false;
                self.buf.clear();
                self.dropped += 1;
                return;
            }
            let len = (((h[4] as usize) << 8) | h[5] as usize) + 7;
            if self.buf.len() - at < len {
                break;
            }
            let apid = ((h[0] as u16 & 7) << 8) | h[1] as u16;
            if apid != 0x7FF {
                self.packets += 1;
                out.push(Packet {
                    apid,
                    seq_flag: h[2] >> 6,
                    seq: ((h[2] as u16 & 0x3F) << 8) | h[3] as u16,
                    data: self.buf[at + 6..at + len].to_vec(),
                });
            }
            at += len;
        }
        self.buf.drain(..at);
        if self.buf.len() > MAX_PACKET {
            self.buf.clear();
            self.have = false;
            self.dropped += 1;
        }
    }
    /// One frame's packet zone. `counted`: the frame counter is checked for gaps.
    pub fn push(&mut self, h: &Header, zone: &[u8], counted: bool, out: &mut Vec<Packet>) {
        if counted {
            if let Some(last) = self.last {
                let mask = if h.counter > 0xFF || last > 0xFF {
                    0xFF_FFFF
                } else {
                    0xFF
                };
                let want = last.wrapping_add(1) & mask;
                if h.counter != want && !(last == 0xFF && h.counter == 0) {
                    if self.have {
                        self.dropped += 1;
                    }
                    self.have = false;
                    self.buf.clear();
                }
            }
        }
        self.last = Some(h.counter);
        if h.fhp >= 0x7FE {
            if self.have {
                self.take(zone, out);
            }
            return;
        }
        if h.fhp >= zone.len() {
            return;
        }
        if self.have {
            self.take(&zone[..h.fhp], out);
        }
        if !self.buf.is_empty() {
            self.dropped += 1;
        }
        self.buf.clear();
        self.have = true;
        self.take(&zone[h.fhp..], out);
    }
}

/// Packs packets into frames (the test signal).
#[derive(Clone, Debug)]
pub struct Mux {
    l: Link,
    scid: u32,
    vcid: u32,
    counter: u32,
    q: Vec<u8>,
    starts: Vec<usize>,
}

impl Mux {
    pub fn new(l: &Link, scid: u32, vcid: u32) -> Mux {
        Mux {
            l: *l,
            scid,
            vcid,
            counter: 0,
            q: Vec::new(),
            starts: Vec::new(),
        }
    }
    pub fn add(&mut self, apid: u16, seq_flag: u8, seq: u16, user: &[u8]) {
        self.starts.push(self.q.len());
        let len = user.len().max(1) - 1;
        self.q.push((1 << 3) | (apid >> 8 & 7) as u8);
        self.q.push(apid as u8);
        self.q.push((seq_flag << 6) | (seq >> 8 & 0x3F) as u8);
        self.q.push(seq as u8);
        self.q.push((len >> 8) as u8);
        self.q.push(len as u8);
        if user.is_empty() {
            self.q.push(0);
        } else {
            self.q.extend_from_slice(user);
        }
    }
    pub fn pending(&self) -> usize {
        self.q.len()
    }
    /// The next CADU into `c`; false when less than a frame waits.
    pub fn next(&mut self, c: &mut [u8], cadu: &Cadu) -> bool {
        let mpdu = self.l.mpdu;
        if mpdu == 0 || self.q.len() < mpdu || c.len() < self.l.cadu {
            return false;
        }
        let fhp = self
            .starts
            .iter()
            .copied()
            .find(|&s| s < mpdu)
            .unwrap_or(0x7FF);
        c[..self.l.cadu].fill(0);
        let count = self.counter;
        self.counter = self.counter.wrapping_add(1);
        let (scid, vcid) = (self.scid, self.vcid);
        let at = if self.l.tm_frames {
            c[4] = ((scid >> 4) & 0x3F) as u8;
            c[5] = (((scid & 15) << 4) | ((vcid & 7) << 1)) as u8;
            c[7] = count as u8;
            c[8] = (fhp >> 8 & 7) as u8;
            c[9] = fhp as u8;
            10
        } else {
            c[4] = (1 << 6 | (scid >> 2 & 0x3F)) as u8;
            c[5] = (((scid & 3) << 6) | (vcid & 0x3F)) as u8;
            c[6] = (count >> 16) as u8;
            c[7] = (count >> 8) as u8;
            c[8] = count as u8;
            let m = 10 + self.l.insert_zone;
            c[m] = (fhp >> 8 & 7) as u8;
            c[m + 1] = fhp as u8;
            m + 2
        };
        c[at..at + mpdu].copy_from_slice(&self.q[..mpdu]);
        self.q.drain(..mpdu);
        self.starts = self
            .starts
            .iter()
            .filter(|&&s| s >= mpdu)
            .map(|s| s - mpdu)
            .collect();
        cadu.encode(c);
        true
    }
}

/// 12-bit words, MSB first.
pub fn unpack12(inp: &[u8], n: usize, out: &mut [u16]) {
    for (i, o) in out.iter_mut().enumerate().take(n) {
        let b = i * 3 / 2;
        let (x, y) = (
            inp.get(b).copied().unwrap_or(0) as u16,
            inp.get(b + 1).copied().unwrap_or(0) as u16,
        );
        *o = if i & 1 == 1 {
            ((x & 15) << 8) | y
        } else {
            (x << 4) | (y >> 4)
        };
    }
}

pub fn pack12(w: &[u16], out: &mut [u8]) {
    for (i, &v) in w.iter().enumerate() {
        let b = i * 3 / 2;
        if b + 1 >= out.len() {
            break;
        }
        if i & 1 == 1 {
            out[b] = (out[b] & 0xF0) | (v >> 8 & 15) as u8;
            out[b + 1] = v as u8;
        } else {
            out[b] = (v >> 4) as u8;
            out[b + 1] = ((v & 15) << 4) as u8;
        }
    }
}

/// 10-bit words, MSB first (AVHRR packets).
pub fn unpack10(inp: &[u8], n: usize, out: &mut [u16]) {
    for (i, o) in out.iter_mut().enumerate().take(n) {
        let mut v = 0u16;
        for k in 0..10 {
            let bit = i * 10 + k;
            v = v << 1 | (inp.get(bit >> 3).copied().unwrap_or(0) >> (7 - (bit & 7)) & 1) as u16;
        }
        *o = v;
    }
}

pub fn pack10(w: &[u16], out: &mut [u8]) {
    for (i, &v) in w.iter().enumerate() {
        for k in 0..10 {
            let bit = i * 10 + k;
            if bit >> 3 >= out.len() {
                return;
            }
            let m = 0x80u8 >> (bit & 7);
            if v >> (9 - k) & 1 != 0 {
                out[bit >> 3] |= m;
            } else {
                out[bit >> 3] &= !m;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::link::ALL;
    use crate::util::Rng;

    #[test]
    fn rs_codes_correct_and_refuse() {
        let mut rng = Rng::new(4);
        for (e, n) in [(16, 255), (8, 252), (8, 255), (16, 200)] {
            let rs = Rs::new(e, n);
            for dual in [true, false] {
                let mut cw: Vec<u8> = (0..n).map(|_| rng.next_u64() as u8).collect();
                rs.encode(&mut cw, dual);
                let clean = cw.clone();
                assert_eq!(rs.decode(&mut cw.clone(), dual), Some(0));
                for k in 0..e {
                    cw[(k * 37 + 3) % n] ^= (k as u8) | 1;
                }
                assert_eq!(rs.decode(&mut cw, dual), Some(e), "{e} {n}");
                assert_eq!(cw, clean);
                for k in 0..e + 4 {
                    cw[(k * 11 + 1) % n] ^= 0x5A;
                }
                let before = cw.clone();
                assert_eq!(rs.decode(&mut cw, dual), None);
                assert_eq!(cw, before);
            }
        }
    }

    #[test]
    fn randomiser_matches_ccsds() {
        assert_eq!(&randomiser(4)[..], &[0xFF, 0x48, 0x0E, 0xC0]);
    }

    #[test]
    fn cadu_round_trip_every_link() {
        let mut rng = Rng::new(8);
        for p in ALL {
            let l = p.link();
            if l.cadu == 0 {
                continue;
            }
            let c = Cadu::new(l);
            let mut f: Vec<u8> = (0..l.cadu).map(|_| rng.next_u64() as u8).collect();
            c.encode(&mut f);
            let mut g = f.clone();
            c.encode(&mut g);
            let mut d = f.clone();
            if l.rs_i > 0 {
                d[50] ^= 0x33;
            }
            let want = if l.rs_i > 0 { 1 } else { 0 };
            assert_eq!(c.decode(&mut d), Some(want), "{}", l.name);
            // decode(encode(x)) gives x back on the data bytes
            let mut again = d.clone();
            c.encode(&mut again);
            assert_eq!(again, f, "{}", l.name);
        }
    }

    #[test]
    fn words_round_trip() {
        let w: Vec<u16> = (0..9).map(|i| (i * 457 % 4096) as u16).collect();
        let mut b = vec![0u8; 14];
        pack12(&w, &mut b);
        let mut o = vec![0u16; 9];
        unpack12(&b, 9, &mut o);
        assert_eq!(o, w);
        let w: Vec<u16> = (0..9).map(|i| (i * 457 % 1024) as u16).collect();
        let mut b = vec![0u8; 12];
        pack10(&w, &mut b);
        unpack10(&b, 9, &mut o);
        assert_eq!(o, w);
    }
}
