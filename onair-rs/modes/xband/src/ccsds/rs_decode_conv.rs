// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// CCSDS pieces, copied from the wxsat crate (modes/wxsat/src/ccsds.rs; port of core/src/meteor/meteor_proto.cpp's
// frame layer, core/src/hrpt/hrpt_proto.cpp's Viterbi and core/src/ccsds/ccsds_rice.cpp), with the Rice coder's
// plain CCSDS 121 bit stream (no byte alignment between reference sample intervals, as VIIRS sends it) added:
// the randomiser, Reed-Solomon (255,223) in the dual or the conventional basis, the K = 7 r = 1/2
// convolutional code and a soft Viterbi decoder, a bit deframer, CRC-16, space packets across
// M_PDU zones (both directions) and the CCSDS 121 Rice coder.

use super::*;

#[inline]
pub(super) fn parity(x: u32) -> u8 {
    (x.count_ones() & 1) as u8
}

/// XOR with the CCSDS pseudo-random sequence (from 0xFF, 0x48, 0x0E, 0xC0 ...), period 255 bytes.
pub fn pn_xor(p: &mut [u8]) {
    for (i, b) in p.iter_mut().enumerate() {
        *b ^= PN[i % 255];
    }
}

impl Gf {
    pub(super) fn mul(&self, a: u8, b: u8) -> u8 {
        if a == 0 || b == 0 {
            0
        } else {
            self.exp[(self.log[a as usize] + self.log[b as usize]) as usize]
        }
    }
    pub(super) fn div(&self, a: u8, b: u8) -> u8 {
        if a == 0 || b == 0 {
            0
        } else {
            self.exp[((self.log[a as usize] - self.log[b as usize] + 255) % 255) as usize]
        }
    }
    pub(super) fn pw(&self, lg: i32) -> u8 {
        self.exp[lg.rem_euclid(255) as usize]
    }
}

pub(super) fn poly_eval(p: &[u8], deg: usize, x: u8) -> u8 {
    let g = &*GF;
    let mut r = 0u8;
    for i in (0..=deg).rev() {
        r = g.mul(r, x) ^ p[i];
    }
    r
}

pub(super) fn rs_decode_conv(c: &mut [u8; 255]) -> Option<usize> {
    let g = &*GF;
    let mut s = [0u8; 32];
    let mut any = false;
    for (j, sj) in s.iter_mut().enumerate() {
        let b = g.pw(11 * (112 + j as i32));
        let mut v = 0u8;
        for &ci in c.iter() {
            v = g.mul(v, b) ^ ci;
        }
        *sj = v;
        any |= v != 0;
    }
    if !any {
        return Some(0);
    }
    let mut cc = [0u8; 33];
    let mut bb_ = [0u8; 33];
    cc[0] = 1;
    bb_[0] = 1;
    let (mut l, mut m) = (0usize, 1usize);
    let mut bb = 1u8;
    for n in 0..32 {
        let mut d = s[n];
        for i in 1..=l {
            d ^= g.mul(cc[i], s[n - i]);
        }
        if d == 0 {
            m += 1;
            continue;
        }
        let coef = g.div(d, bb);
        let t = cc;
        for i in 0..33 {
            if i + m <= 32 {
                cc[i + m] ^= g.mul(coef, bb_[i]);
            }
        }
        if 2 * l <= n {
            l = n + 1 - l;
            bb_ = t;
            bb = d;
            m = 1;
        } else {
            m += 1;
        }
    }
    if l > 16 {
        return None;
    }
    let mut om = [0u8; 32];
    for i in 0..32 {
        for k in 0..=i.min(l) {
            om[i] ^= g.mul(cc[k], s[i - k]);
        }
    }
    let mut pos = [0usize; 16];
    let mut val = [0u8; 16];
    let mut found = 0usize;
    for i in 0..255 {
        if found > l {
            break;
        }
        let lx = (11 * (254 - i as i32)) % 255;
        let xinv = g.pw(-lx);
        if poly_eval(&cc, l, xinv) != 0 {
            continue;
        }
        if found == 16 {
            return None;
        }
        let mut dl = 0u8;
        let mut k = 1;
        while k <= l {
            dl ^= g.mul(cc[k], g.pw(g.log[xinv as usize] * (k as i32 - 1)));
            k += 2;
        }
        if dl == 0 {
            return None;
        }
        let o = poly_eval(&om, 31, xinv);
        let e = g.mul(g.pw(lx * (1 - 112)), g.div(o, dl));
        pos[found] = i;
        val[found] = e;
        found += 1;
    }
    if found != l {
        return None;
    }
    for k in 0..found {
        c[pos[k]] ^= val[k];
    }
    Some(found)
}

/// RS(255,223) parity of 223 data bytes. `dual`: symbols in the CCSDS dual basis.
pub fn rs_encode(data: &[u8], dual: bool) -> [u8; 32] {
    let g = &*GF;
    let mut r = [0u8; 32];
    for &d in data.iter().take(223) {
        let fb = (if dual { g.tal1[d as usize] } else { d }) ^ r[0];
        r.copy_within(1.., 0);
        r[31] = 0;
        if fb != 0 {
            for j in 0..32 {
                r[j] ^= g.mul(fb, g.gpoly[j + 1]);
            }
        }
    }
    if dual {
        r.map(|v| g.tal[v as usize])
    } else {
        r
    }
}

/// Corrects a codeword in place: the errors corrected, None when it cannot (the word is left as it was).
pub fn rs_decode(cw: &mut [u8; 255], dual: bool) -> Option<usize> {
    let g = &*GF;
    let mut c = *cw;
    if dual {
        for v in c.iter_mut() {
            *v = g.tal1[*v as usize];
        }
    }
    let e = rs_decode_conv(&mut c)?;
    if e > 0 {
        *cw = if dual {
            c.map(|v| g.tal[v as usize])
        } else {
            c
        };
    }
    Some(e)
}

/// Derandomise and correct the bytes after the sync word of an interleaved frame (`depth` codewords).
/// `data` gets depth x 223 bytes. Returns the errors corrected, None when a codeword failed.
pub fn decode_frame(coded: &[u8], depth: usize, dual: bool, data: &mut [u8]) -> Option<usize> {
    if coded.len() < depth * 255 || data.len() < depth * 223 {
        return None;
    }
    let mut b = coded[..depth * 255].to_vec();
    pn_xor(&mut b);
    let mut total = 0;
    let mut bad = false;
    for k in 0..depth {
        let mut cw = [0u8; 255];
        for i in 0..255 {
            cw[i] = b[i * depth + k];
        }
        match rs_decode(&mut cw, dual) {
            Some(e) => total += e,
            None => bad = true,
        }
        for i in 0..223 {
            data[i * depth + k] = cw[i];
        }
    }
    if bad { None } else { Some(total) }
}

/// A frame: the sync word, RS with interleave `depth`, randomised (4 + depth x 255 bytes).
pub fn encode_frame(data: &[u8], depth: usize, dual: bool) -> Vec<u8> {
    let mut out = vec![0u8; 4 + depth * 255];
    out[..4].copy_from_slice(&ASM.to_be_bytes());
    for k in 0..depth {
        let mut d = [0u8; 223];
        for i in 0..223 {
            d[i] = data.get(i * depth + k).copied().unwrap_or(0);
        }
        let par = rs_encode(&d, dual);
        for i in 0..223 {
            out[4 + i * depth + k] = d[i];
        }
        for i in 0..32 {
            out[4 + (223 + i) * depth + k] = par[i];
        }
    }
    pn_xor(&mut out[4..]);
    out
}

impl ConvEncoder {
    pub fn new(invert_b: bool) -> Self {
        ConvEncoder { sr: 0, invert_b }
    }
    pub fn push(&mut self, bit: u8) -> (u8, u8) {
        self.sr = ((self.sr << 1) | (bit as u32 & 1)) & 0x7F;
        (
            parity(self.sr & POLY_A),
            parity(self.sr & POLY_B) ^ self.invert_b as u8,
        )
    }
}

/// The 64 code bits of the sync word (encoder state before it unknown: bits 12 .. 63 do not depend on it).
pub fn encoded_asm() -> u64 {
    let mut e = ConvEncoder::new(false);
    let mut v = 0u64;
    for i in (0..32).rev() {
        let (a, b) = e.push((ASM >> i & 1) as u8);
        v = v << 2 | (a as u64) << 1 | b as u64;
    }
    v
}

/// The same with NRZ-M applied to the bits before the encoder.
pub fn encoded_asm_nrzm() -> u64 {
    let mut e = ConvEncoder::new(false);
    let mut v = 0u64;
    let mut x = 0u8;
    for i in (0..32).rev() {
        x ^= (ASM >> i & 1) as u8;
        let (a, b) = e.push(x);
        v = v << 2 | (a as u64) << 1 | b as u64;
    }
    v
}

/// The 8 phase ambiguities on a pair of soft values seen as (I, Q): four rotations, mirrored or not.
#[inline]
pub fn xform(t: usize, a: i32, b: i32) -> (i32, i32) {
    let b = if t & 4 != 0 { -b } else { b };
    match t & 3 {
        0 => (a, b),
        1 => (-b, a),
        2 => (-a, -b),
        _ => (b, -a),
    }
}

impl Default for Viterbi {
    fn default() -> Self {
        Self::new()
    }
}

impl Viterbi {
    pub fn new() -> Self {
        Viterbi {
            m: [0; 64],
            dec: Vec::with_capacity(TB + EMIT + 1),
            out: Vec::new(),
            tb: Vec::with_capacity(TB + EMIT + 1),
        }
    }
    pub fn reset(&mut self) {
        self.m = [0; 64];
        self.dec.clear();
        self.out.clear();
    }
    pub fn push(&mut self, a: i32, b: i32) {
        // both polynomials hold the oldest bit, so the branch from state j | 32 is the negated branch from j
        let br = &*BRANCH;
        // 16-bit metrics (the soft values are clamped to +-127), the even and the odd new states in lanes of
        // plain arithmetic (vectorised), interleaved after
        let a = a.clamp(-127, 127) as i16;
        let b = b.clamp(-127, 127) as i16;
        let (lo, hi) = self.m.split_at(32);
        let mut ne = [0i16; 32];
        let mut no = [0i16; 32];
        let mut de = [0u16; 32];
        let mut dodd = [0u16; 32];
        for j in 0..32 {
            let be = br.se_a[j] * a + br.se_b[j] * b;
            let bo = br.so_a[j] * a + br.so_b[j] * b;
            let (m0e, m1e) = (lo[j] + be, hi[j] - be);
            let (m0o, m1o) = (lo[j] + bo, hi[j] - bo);
            ne[j] = m0e.max(m1e);
            no[j] = m0o.max(m1o);
            de[j] = (m1e > m0e) as u16;
            dodd[j] = (m1o > m0o) as u16;
        }
        // keep the metrics near zero (their spread stays within a few thousand)
        let norm = if ne[0].abs() > 8192 { ne[0] } else { 0 };
        let mut nm = [0i16; 64];
        let mut d = 0u64;
        for j in 0..32 {
            nm[2 * j] = ne[j] - norm;
            nm[2 * j + 1] = no[j] - norm;
            d |= (de[j] as u64) << (2 * j) | (dodd[j] as u64) << (2 * j + 1);
        }
        self.m = nm;
        self.dec.push(d);
        if self.dec.len() >= TB + EMIT {
            self.traceback(EMIT);
        }
    }
    pub(super) fn traceback(&mut self, emit: usize) {
        let mut s = 0usize;
        for i in 1..64 {
            if self.m[i] > self.m[s] {
                s = i;
            }
        }
        let n = self.dec.len();
        self.tb.clear();
        self.tb.resize(n, 0);
        for t in (0..n).rev() {
            self.tb[t] = (s & 1) as u8;
            s = (s >> 1) | (((self.dec[t] >> s) & 1) as usize) << 5;
        }
        let k = emit.min(n);
        self.out.extend_from_slice(&self.tb[..k]);
        self.dec.drain(..k);
    }
    /// Decide everything pushed so far.
    pub fn flush(&mut self) {
        let n = self.dec.len();
        if n > 0 {
            self.traceback(n);
        }
    }
    /// Decided bits, oldest first.
    pub fn out(&mut self) -> &mut Vec<u8> {
        &mut self.out
    }
}
