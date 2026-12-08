// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The CCSDS pieces HRDCP uses: the randomiser, Reed-Solomon (255,223) in the dual basis, the K = 7 r = 1/2 convolutional
//! code and a soft Viterbi decoder. Copied from `modes/wxsat/src/ccsds.rs` (the port of core/src/meteor/meteor_proto.cpp's
//! frame layer and core/src/hrpt/hrpt_proto.cpp's Viterbi), trimmed to what is used here.

use std::sync::LazyLock;

pub const POLY_A: u32 = 0x4F;
pub const POLY_B: u32 = 0x6D;

#[inline]
fn parity(x: u32) -> u8 {
    (x.count_ones() & 1) as u8
}

// ------------------------------------------------------------------ PN
static PN: LazyLock<Vec<u8>> = LazyLock::new(|| {
    let mut v = vec![0u8; 1275];
    let mut sr: u32 = 0xFF;
    for byte in v.iter_mut() {
        let mut b = 0u32;
        for _ in 0..8 {
            b = b << 1 | (sr & 1);
            let fb = (sr ^ sr >> 3 ^ sr >> 5 ^ sr >> 7) & 1;
            sr = sr >> 1 | fb << 7;
        }
        *byte = b as u8;
    }
    v
});

/// XOR with the CCSDS pseudo-random sequence (from 0xFF, 0x48, 0x0E, 0xC0 ...), period 255 bytes.
pub fn pn_xor(p: &mut [u8]) {
    for (i, b) in p.iter_mut().enumerate() {
        *b ^= PN[i % 255];
    }
}

// ------------------------------------------------------------------ Reed-Solomon
struct Gf {
    exp: [u8; 512],
    log: [i32; 256],
    tal: [u8; 256],
    tal1: [u8; 256],
    gpoly: [u8; 33],
}

impl Gf {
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
            self.exp[((self.log[a as usize] - self.log[b as usize] + 255) % 255) as usize]
        }
    }
    fn pw(&self, lg: i32) -> u8 {
        self.exp[lg.rem_euclid(255) as usize]
    }
}

static GF: LazyLock<Gf> = LazyLock::new(|| {
    let mut g = Gf {
        exp: [0; 512],
        log: [0; 256],
        tal: [0; 256],
        tal1: [0; 256],
        gpoly: [0; 33],
    };
    let mut x: u32 = 1;
    for i in 0..255 {
        g.exp[i] = x as u8;
        g.log[x as usize] = i as i32;
        x <<= 1;
        if x & 0x100 != 0 {
            x ^= 0x187;
        }
    }
    for i in 255..512 {
        g.exp[i] = g.exp[i - 255];
    }
    g.log[0] = -1;
    const T: [u8; 8] = [0x8d, 0xef, 0xec, 0x86, 0xfa, 0x99, 0xaf, 0x7b];
    for i in 0..256usize {
        let mut v = 0u8;
        for (k, t) in (0..8).zip(T.iter().rev()) {
            if i & (1 << k) != 0 {
                v ^= t;
            }
        }
        g.tal[i] = v;
        g.tal1[v as usize] = i as u8;
    }
    let mut gpoly = [0u8; 33];
    gpoly[0] = 1;
    for i in 0..32 {
        let r = g.exp[(11 * (112 + i)) % 255];
        let mut ng = [0u8; 33];
        for k in 0..=i {
            ng[k] ^= gpoly[k];
            ng[k + 1] ^= g.mul(gpoly[k], r);
        }
        gpoly = ng;
    }
    g.gpoly = gpoly;
    g
});

fn poly_eval(p: &[u8], deg: usize, x: u8) -> u8 {
    let g = &*GF;
    let mut r = 0u8;
    for i in (0..=deg).rev() {
        r = g.mul(r, x) ^ p[i];
    }
    r
}

fn rs_decode_conv(c: &mut [u8; 255]) -> Option<usize> {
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

// ------------------------------------------------------------------ convolutional code
/// K = 7, r = 1/2 (171, 133 octal); `invert_b` sends the second output inverted (the CCSDS way).
#[derive(Clone, Debug, Default)]
pub struct ConvEncoder {
    sr: u32,
    pub invert_b: bool,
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

struct Branch {
    a: [i8; 128],
    b: [i8; 128],
}
static BRANCH: LazyLock<Branch> = LazyLock::new(|| {
    let mut br = Branch {
        a: [0; 128],
        b: [0; 128],
    };
    for r in 0..128u32 {
        br.a[r as usize] = if parity(r & POLY_A) == 1 { 1 } else { -1 };
        br.b[r as usize] = if parity(r & POLY_B) == 1 { 1 } else { -1 };
    }
    br
});

const TB: usize = 96;
const EMIT: usize = 64;

/// Soft-decision Viterbi for the K = 7 code (no inverted output: the caller negates b for CCSDS),
/// continuous, traceback 96. Soft values > 0 are a 1.
#[derive(Clone, Debug)]
pub struct Viterbi {
    m: [i32; 64],
    dec: Vec<u64>,
    out: Vec<u8>,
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
        }
    }
    pub fn reset(&mut self) {
        self.m = [0; 64];
        self.dec.clear();
        self.out.clear();
    }
    pub fn push(&mut self, a: i32, b: i32) {
        let br = &*BRANCH;
        let mut nm = [0i32; 64];
        let mut d = 0u64;
        for j in 0..32usize {
            let p0 = j;
            let p1 = j | 32;
            for bit in 0..2usize {
                let s = 2 * j + bit;
                let r0 = (p0 << 1 | bit) & 0x7F;
                let r1 = (p1 << 1 | bit) & 0x7F;
                let m0 = self.m[p0] + br.a[r0] as i32 * a + br.b[r0] as i32 * b;
                let m1 = self.m[p1] + br.a[r1] as i32 * a + br.b[r1] as i32 * b;
                if m1 > m0 {
                    nm[s] = m1;
                    d |= 1u64 << s;
                } else {
                    nm[s] = m0;
                }
            }
        }
        let mx = nm.iter().copied().max().unwrap_or(0);
        if !(-(1 << 28)..=(1 << 28)).contains(&mx) {
            for v in nm.iter_mut() {
                *v -= mx;
            }
        }
        for v in nm.iter_mut() {
            *v = (*v).max(-(1 << 29));
        }
        self.m = nm;
        self.dec.push(d);
        if self.dec.len() >= TB + EMIT {
            self.traceback(EMIT);
        }
    }
    fn traceback(&mut self, emit: usize) {
        let mut s = 0usize;
        for i in 1..64 {
            if self.m[i] > self.m[s] {
                s = i;
            }
        }
        let n = self.dec.len();
        let mut bits = vec![0u8; n];
        for t in (0..n).rev() {
            bits[t] = (s & 1) as u8;
            s = (s >> 1) | (((self.dec[t] >> s) & 1) as usize) << 5;
        }
        let k = emit.min(n);
        self.out.extend_from_slice(&bits[..k]);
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
