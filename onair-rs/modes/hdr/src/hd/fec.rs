// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Adapted from nrsc5 (GPL-3.0, Theori, Clayton Smith and contributors, https://github.com/theori-io/nrsc5): the scrambler, the code
// polynomials, the puncture patterns and the interleaver equations come from src/decode.c, the check sums from src/frame.c and
// src/pids.c. The Viterbi decoder and the Reed-Solomon code are OnAir's own. Port of `core/src/hdr/hdr_fec.cpp`.

//! HD Radio (NRSC-5) channel coding shared by the receiver and the test signal: check sums, the L1 scrambler, the tail-biting
//! convolutional codes and their soft Viterbi decoder, the Reed-Solomon code of the audio PDU header and the interleaver positions.
//! Bits are one per byte (0 or 1).

use std::sync::OnceLock;

pub const FFT_FM: usize = 2048;
pub const CP_FM: usize = 112;
pub const SYM_FM: usize = FFT_FM + CP_FM;
pub const FFT_AM: usize = 256;
pub const CP_AM: usize = 14;
pub const SYM_AM: usize = FFT_AM + CP_AM;
pub const BLK: usize = 32;
pub const RATE_FM: f64 = 744_187.5;
pub const RATE_AM: f64 = 744_187.5 / 16.0;
pub const P1_LEN_FM: usize = 146_176;
pub const P1_ENC_FM: usize = P1_LEN_FM * 5 / 2;
pub const PIDS_LEN: usize = 80;
pub const PIDS_ENC_FM: usize = PIDS_LEN * 5 / 2;
pub const P1_LEN_AM: usize = 3750;
pub const P3_LEN_MA1: usize = 24_000;
pub const P3_LEN_MA3: usize = 30_000;
pub const PM_BLOCK: usize = 32 * 720;
pub const AM_COLS: usize = 25;
pub const DIVERSITY_AM: usize = 18_000 * 3;
pub const P3_LEN_MP2: usize = 2304;
pub const P3_LEN_MP3: usize = 4608;

struct CrcTables {
    c8: [u8; 256],
    f16: [u16; 256],
}

fn crc_tables() -> &'static CrcTables {
    static T: OnceLock<CrcTables> = OnceLock::new();
    T.get_or_init(|| {
        let mut t = CrcTables {
            c8: [0; 256],
            f16: [0; 256],
        };
        for i in 0..256u32 {
            let mut c = i;
            for _ in 0..8 {
                c = if c & 0x80 != 0 {
                    ((c << 1) ^ 0x31) & 0xFF
                } else {
                    (c << 1) & 0xFF
                };
            }
            t.c8[i as usize] = c as u8;
            let mut f = i;
            for _ in 0..8 {
                f = if f & 1 != 0 {
                    (f >> 1) ^ 0x8408
                } else {
                    f >> 1
                };
            }
            t.f16[i as usize] = f as u16;
        }
        t
    })
}

/// Audio packets: poly 0x31, start 0xFF.
pub fn crc8(p: &[u8]) -> u8 {
    let t = crc_tables();
    let mut c = 0xFFu8;
    for &b in p {
        c = t.c8[(c ^ b) as usize];
    }
    c
}

/// HDLC frames (the PPP FCS), start 0xFFFF.
pub fn fcs16(p: &[u8]) -> u16 {
    let t = crc_tables();
    let mut c = 0xFFFFu16;
    for &b in p {
        c = (c >> 8) ^ t.f16[((c ^ b as u16) & 0xFF) as usize];
    }
    c
}
pub const FCS_GOOD: u16 = 0xF0B8;

pub fn append_fcs(frame: &mut Vec<u8>) {
    let f = !fcs16(frame);
    frame.push((f & 0xFF) as u8);
    frame.push((f >> 8) as u8);
}

/// nrsc5 pids.c crc12(): bits 0..67 of a PIDS frame.
pub fn crc12(bits: &[u8]) -> u16 {
    let poly = 0xD010u16;
    let mut reg = 0u16;
    for i in (0..68).rev() {
        let low = reg & 1;
        reg >>= 1;
        reg ^= ((bits[i] & 1) as u16) << 15;
        if low != 0 {
            reg ^= poly;
        }
    }
    for _ in 0..16 {
        let low = reg & 1;
        reg >>= 1;
        if low != 0 {
            reg ^= poly;
        }
    }
    (reg ^ 0x955) & 0xFFF
}

pub fn put_crc12(bits80: &mut [u8]) {
    let c = crc12(bits80);
    for i in 0..12 {
        bits80[68 + i] = ((c >> (11 - i)) & 1) as u8;
    }
}

/// L1 scrambler (self-inverse; restarts for every transfer frame).
pub fn scramble(bits: &mut [u8]) {
    let mut val = 0x3FFu32;
    for b in bits {
        let bit = ((val >> 9) ^ val) & 1;
        val |= bit << 11;
        val >>= 1;
        *b ^= bit as u8;
    }
}

/// Rate 1/3 mother code, tail-biting.
#[derive(Debug, Clone, Copy)]
pub struct ConvCode {
    pub k: u32,
    pub polys: [u32; 3],
}
pub const CODE_FM: ConvCode = ConvCode {
    k: 7,
    polys: [0o133, 0o171, 0o165],
};
pub const CODE_E1: ConvCode = ConvCode {
    k: 9,
    polys: [0o561, 0o657, 0o711],
};
pub const CODE_E2: ConvCode = ConvCode {
    k: 9,
    polys: [0o561, 0o753, 0o711],
};
pub const PUNCT_25: [u8; 6] = [1, 1, 1, 1, 1, 0];
pub const PUNCT_E1: [u8; 15] = [1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 1, 1, 1, 1, 1];
pub const PUNCT_E2: [u8; 6] = [1, 0, 1, 1, 0, 0];
pub const PUNCT_P3: [u8; 6] = [1, 0, 1, 1, 0, 1];

#[inline]
fn parity(x: u32) -> u8 {
    (x.count_ones() & 1) as u8
}

/// 3 bits per input bit; the encoder starts in the state of the last k-1 bits.
pub fn conv_encode(c: &ConvCode, bits: &[u8], out: &mut [u8]) {
    let n = bits.len();
    if n == 0 {
        return;
    }
    let k = c.k as usize;
    let mut r = 0u32;
    for i in 0..k - 1 {
        r = (r >> 1) | (((bits[(n * k - (k - 1) + i) % n] & 1) as u32) << (k - 1));
    }
    for i in 0..n {
        r = (r >> 1) | (((bits[i] & 1) as u32) << (k - 1));
        out[3 * i] = parity(r & c.polys[0]);
        out[3 * i + 1] = parity(r & c.polys[1]);
        out[3 * i + 2] = parity(r & c.polys[2]);
    }
}

/// Bit errors of the coded stream against the re-encoded decision: (errors, counted).
pub fn reencode_errors(c: &ConvCode, soft: &[f32], bits: &[u8]) -> (usize, usize) {
    let mut enc = vec![0u8; 3 * bits.len()];
    conv_encode(c, bits, &mut enc);
    let (mut err, mut cnt) = (0, 0);
    for (s, e) in soft.iter().zip(&enc) {
        if *s == 0.0 {
            continue;
        }
        cnt += 1;
        if (*s > 0.0) != (*e != 0) {
            err += 1;
        }
    }
    (err, cnt)
}

/// Soft decision decoder of the tail-biting codes: 3 soft values per bit (positive means 1, 0 punctured).
#[derive(Default)]
pub struct Viterbi {
    m0: Vec<f32>,
    m1: Vec<f32>,
    dec: Vec<u64>,
}

impl Viterbi {
    pub fn decode(&mut self, c: &ConvCode, soft: &[f32], out: &mut [u8]) {
        let n = out.len().min(soft.len() / 3);
        if n == 0 {
            return;
        }
        let kk = c.k as usize;
        let s_n = 1usize << (kk - 1);
        let half = s_n >> 1;
        let w = if kk <= 7 { 72 } else { 120 };
        let t_n = n + 2 * w;
        let words = (s_n / 64).max(1);
        self.m0.clear();
        self.m0.resize(s_n, 0.0);
        self.m1.clear();
        self.m1.resize(s_n, 0.0);
        self.dec.clear();
        self.dec.resize(t_n * words, 0);
        let mut out_tab = [0u8; 512];
        for (r, o) in out_tab.iter_mut().enumerate().take(1 << kk) {
            let r = r as u32;
            *o = parity(r & c.polys[0])
                | (parity(r & c.polys[1]) << 1)
                | (parity(r & c.polys[2]) << 2);
        }
        let mut old = std::mem::take(&mut self.m0);
        let mut nw = std::mem::take(&mut self.m1);
        for t in 0..t_n {
            let bi = (t + n * 4 - w) % n;
            let (s0, s1, s2) = (soft[3 * bi], soft[3 * bi + 1], soft[3 * bi + 2]);
            let mut bm = [0f32; 8];
            for (o, b) in bm.iter_mut().enumerate() {
                *b = (if o & 1 != 0 { s0 } else { -s0 })
                    + (if o & 2 != 0 { s1 } else { -s1 })
                    + (if o & 4 != 0 { s2 } else { -s2 });
            }
            let d = &mut self.dec[t * words..(t + 1) * words];
            for sp in 0..s_n {
                let u = (sp >> (kk - 2)) as u32;
                let base = (sp & (half - 1)) << 1;
                let ra = (u << (kk - 1)) | base as u32;
                let rb = ra | 1;
                let a = old[base] + bm[out_tab[ra as usize] as usize];
                let b = old[base | 1] + bm[out_tab[rb as usize] as usize];
                if b > a {
                    nw[sp] = b;
                    d[sp >> 6] |= 1u64 << (sp & 63);
                } else {
                    nw[sp] = a;
                }
            }
            std::mem::swap(&mut old, &mut nw);
            if t & 31 == 31 {
                let m = old[0];
                if m.is_finite() {
                    old.iter_mut().for_each(|v| *v -= m);
                } else {
                    old.iter_mut().for_each(|v| *v = 0.0);
                }
            }
        }
        let mut best = 0;
        for s in 1..s_n {
            if old[s] > old[best] {
                best = s;
            }
        }
        let mut st = best;
        for t in (0..t_n).rev() {
            let u = st >> (kk - 2);
            if t >= w && t < w + n {
                out[t - w] = u as u8;
            }
            let b = ((self.dec[t * words + (st >> 6)] >> (st & 63)) & 1) as usize;
            st = ((st & (half - 1)) << 1) | b;
        }
        self.m0 = old;
        self.m1 = nw;
    }
}

// ---------------------------------------------------------------- Reed-Solomon (255, 247)

struct Gf {
    exp: [u8; 512],
    log: [u8; 256],
    g: [u8; 9],
}

impl Gf {
    fn mul(&self, a: u8, b: u8) -> u8 {
        if a != 0 && b != 0 {
            self.exp[self.log[a as usize] as usize + self.log[b as usize] as usize]
        } else {
            0
        }
    }
    fn div(&self, a: u8, b: u8) -> u8 {
        if a != 0 && b != 0 {
            self.exp[(self.log[a as usize] as usize + 255 - self.log[b as usize] as usize) % 255]
        } else {
            0
        }
    }
    fn pw(&self, e: i32) -> u8 {
        self.exp[e.rem_euclid(255) as usize]
    }
}

fn gf() -> &'static Gf {
    static G: OnceLock<Gf> = OnceLock::new();
    G.get_or_init(|| {
        let mut g = Gf {
            exp: [0; 512],
            log: [0; 256],
            g: [0; 9],
        };
        let mut x = 1u32;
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
        let mut p = [0u8; 9];
        p[0] = 1;
        let mut deg = 0;
        for r in 1..=8 {
            let mut q = [0u8; 9];
            for i in 0..=deg {
                q[i + 1] ^= p[i];
                q[i] ^= g.mul(p[i], g.exp[r]);
            }
            deg += 1;
            p = q;
        }
        g.g = p;
        g
    })
}

/// Fills bytes 0..7 from bytes 8..95 (buf[i] is the coefficient of x^i).
pub fn rs_encode_header(buf: &mut [u8; 96]) {
    let g = gf();
    let mut w = *buf;
    w[..8].fill(0);
    for d in (8..96).rev() {
        let coef = w[d];
        if coef == 0 {
            continue;
        }
        for j in 0..=8 {
            w[d - 8 + j] ^= g.mul(coef, g.g[j]);
        }
    }
    buf[..8].copy_from_slice(&w[..8]);
}

/// Corrects up to 4 bytes; None when it cannot, else the count corrected.
pub fn rs_decode_header(buf: &mut [u8; 96]) -> Option<usize> {
    let g = gf();
    let mut s = [0u8; 8];
    let mut any = false;
    for (j, sj) in s.iter_mut().enumerate() {
        let a = g.pw(j as i32 + 1);
        let mut v = 0u8;
        for i in (0..96).rev() {
            v = g.mul(v, a) ^ buf[i];
        }
        *sj = v;
        any |= v != 0;
    }
    if !any {
        return Some(0);
    }
    let mut l = [0u8; 9];
    let mut bb = [0u8; 9];
    l[0] = 1;
    bb[0] = 1;
    let mut ll = 0usize;
    let mut m = 1usize;
    let mut b = 1u8;
    for nn in 0..8 {
        let mut dlt = s[nn];
        for i in 1..=ll {
            dlt ^= g.mul(l[i], s[nn - i]);
        }
        if dlt == 0 {
            m += 1;
            continue;
        }
        let tm = l;
        let coef = g.div(dlt, b);
        let mut i = 0;
        while i + m <= 8 {
            l[i + m] ^= g.mul(coef, bb[i]);
            i += 1;
        }
        if 2 * ll <= nn {
            ll = nn + 1 - ll;
            bb = tm;
            b = dlt;
            m = 1;
        } else {
            m += 1;
        }
    }
    if ll > 4 {
        return None;
    }
    let mut om = [0u8; 8];
    for i in 0..8 {
        for j in 0..=i.min(ll) {
            om[i] ^= g.mul(l[j], s[i - j]);
        }
    }
    let mut found = 0;
    let mut fix = [0u8; 96];
    for i in 0..255i32 {
        let xinv = g.pw(-i);
        let mut v = 0u8;
        for j in (0..=ll).rev() {
            v = g.mul(v, xinv) ^ l[j];
        }
        if v != 0 {
            continue;
        }
        if i >= 96 {
            return None;
        }
        let mut num = 0u8;
        let mut den = 0u8;
        for j in (0..8).rev() {
            num = g.mul(num, xinv) ^ om[j];
        }
        let mut j = 1;
        while j <= ll {
            den ^= g.mul(l[j], g.pw(-i * (j as i32 - 1)));
            j += 2;
        }
        if den == 0 {
            return None;
        }
        fix[i as usize] = g.div(num, den);
        found += 1;
    }
    if found != ll {
        return None;
    }
    for i in 0..96 {
        buf[i] ^= fix[i];
    }
    Some(found)
}

// ---------------------------------------------------------------- interleavers

const PM_V: [usize; 20] = [
    10, 2, 18, 6, 14, 8, 16, 0, 12, 4, 11, 3, 19, 7, 15, 9, 17, 1, 13, 5,
];

pub const BL_DELAY: [usize; 3] = [2, 1, 5];
pub const ML_DELAY: [usize; 3] = [11, 6, 7];
pub const BU_DELAY: [usize; 3] = [10, 8, 9];
pub const MU_DELAY: [usize; 3] = [4, 3, 0];
pub const EL_DELAY: [usize; 2] = [0, 1];
pub const EU_DELAY: [usize; 4] = [2, 3, 5, 4];
pub const PIDS_IL_DELAY: [usize; 12] = [0, 1, 12, 13, 6, 5, 18, 17, 11, 7, 23, 19];
pub const PIDS_IU_DELAY: [usize; 12] = [2, 4, 14, 16, 3, 8, 15, 20, 9, 10, 21, 22];

/// nrsc5 interleaver_i: where the i-th transmitted P1 bit goes in the 16 x 32 x 720 matrix of an FM L1 frame.
pub fn fm_p1_pos() -> &'static [u32] {
    static V: OnceLock<Vec<u32>> = OnceLock::new();
    V.get_or_init(|| {
        let (j, b, c) = (20, 16, 36);
        (0..P1_ENC_FM)
            .map(|i| {
                let part = PM_V[i % 20];
                let block = ((i / j) + part * 7) % b;
                let k = i / (j * b);
                let row = (k * 11) % 32;
                let col = (k * 11 + k / (32 * 9)) % c;
                ((block * 32 + row) * (j * c) + part * c + col) as u32
            })
            .collect()
    })
}

/// nrsc5 interleaver_ii: the position within a block of the i-th of the 200 PIDS bits.
pub fn fm_pids_pos() -> &'static [u32] {
    static V: OnceLock<Vec<u32>> = OnceLock::new();
    V.get_or_init(|| {
        let (j, b, c, bn) = (20, 16, 36, PIDS_ENC_FM);
        (0..bn)
            .map(|i| {
                let part = PM_V[i % 20];
                let k = ((i / j) % (bn / j)) + (P1_ENC_FM / (j * b));
                let row = (k * 11) % 32;
                let col = (k * 11 + k / (32 * 9)) % c;
                (row * (j * c) + part * c + col) as u32
            })
            .collect()
    })
}

fn px_n(frame_len: usize) -> usize {
    if frame_len == P3_LEN_MP3 {
        147_456
    } else {
        73_728
    }
}

/// nrsc5 interleaver_iv positions.
fn px_pos(frame_len: usize) -> &'static [u32] {
    static V2: OnceLock<Vec<u32>> = OnceLock::new();
    static V3: OnceLock<Vec<u32>> = OnceLock::new();
    let mp3 = frame_len == P3_LEN_MP3;
    let cell = if mp3 { &V3 } else { &V2 };
    cell.get_or_init(|| {
        let j = if mp3 { 4 } else { 2 };
        let (b, c) = (32usize, 36usize);
        let m = if mp3 { 2 } else { 4 };
        let n = px_n(frame_len);
        let bk_bits = 32 * c;
        let bk_adj = 32 * c - 1;
        let mut pt = [0usize; 4];
        (0..n)
            .map(|g| {
                let part = ((g + 2 * (m / 4)) / m) % j;
                let pti = pt[part];
                pt[part] += 1;
                let block = (pti + part * 7 - bk_adj * (pti / bk_bits)) % b;
                let row = ((11 * pti) % bk_bits) / c;
                let col = (pti * 11) % c;
                ((block * 32 + row) * (j * c) + part * c + col) as u32
            })
            .collect()
    })
}

/// FM extended hybrid P3 deinterleaver (nrsc5 interleaver_iv): every call carries 2 blocks.
#[derive(Default)]
pub struct PxDeinterleaver {
    len: usize,
    n: usize,
    i: usize,
    ready: bool,
    mem: Vec<f32>,
}

impl PxDeinterleaver {
    pub fn reset(&mut self, frame_len: usize) {
        self.len = frame_len;
        self.n = px_n(frame_len);
        self.i = 0;
        self.ready = false;
        self.mem = vec![0.0; self.n];
    }
    pub fn frame_len(&self) -> usize {
        self.len
    }
    /// 2 * len soft bits in, 3 * len depunctured values out; false until filled once.
    pub fn push(&mut self, input: &[f32], out: &mut Vec<f32>) -> bool {
        if self.len == 0 {
            return false;
        }
        let pos = px_pos(self.len);
        if self.i == self.n {
            self.i = 0;
            self.ready = true;
        }
        out.clear();
        out.resize(self.len * 3, 0.0);
        let mut o = 0;
        for &x in input.iter().take(2 * self.len) {
            if self.i >= self.n {
                self.i = 0;
                self.ready = true;
            }
            out[o] = self.mem[pos[self.i] as usize];
            o += 1;
            if o % 6 == 1 || o % 6 == 4 {
                out[o] = 0.0;
                o += 1;
            }
            self.mem[self.i] = x;
            self.i += 1;
        }
        self.ready
    }
}

/// The transmit side of [`PxDeinterleaver`].
#[derive(Default)]
pub struct PxInterleaver {
    len: usize,
    n: usize,
    g: i64,
    t: i64,
    ring: Vec<u8>,
}

impl PxInterleaver {
    pub fn reset(&mut self, frame_len: usize) {
        self.len = frame_len;
        self.n = px_n(frame_len);
        self.g = 0;
        self.t = 0;
        self.ring = vec![0; 2 * self.n + 8 * frame_len];
    }
    pub fn wants_frame(&self) -> bool {
        self.g < self.t + 2 * self.len as i64 + self.n as i64
    }
    pub fn add_frame(&mut self, kept: &[u8]) {
        let pos = px_pos(self.len);
        let r = self.ring.len() as i64;
        let n = self.n as i64;
        for &bit in kept.iter().take(2 * self.len) {
            let e = self.g / n;
            let g = self.g % n;
            let k = pos[g as usize] as i64;
            let w = (if k < g { e } else { e - 1 }) * n + k;
            if w >= self.t {
                self.ring[(w % r) as usize] = bit;
            }
            self.g += 1;
        }
    }
    pub fn call(&mut self, out: &mut [u8]) {
        let r = self.ring.len() as i64;
        for o in out.iter_mut().take(2 * self.len) {
            let c = &mut self.ring[(self.t % r) as usize];
            *o = *c;
            *c = 0;
            self.t += 1;
        }
    }
}

/// AM: matrix position (block * 32 + row) * 25 + column and the bit of the word.
#[derive(Debug, Clone, Copy)]
pub struct AmBit {
    pub elem: u32,
    pub bit: u8,
}

pub struct AmMaps {
    pub bl: Vec<AmBit>,
    pub ml: Vec<AmBit>,
    pub bu: Vec<AmBit>,
    pub mu: Vec<AmBit>,
    pub el: Vec<AmBit>,
    pub eu: Vec<AmBit>,
    pub pids_row_l: Vec<usize>,
    pub pids_bit_l: Vec<usize>,
    pub pids_row_u: Vec<usize>,
    pub pids_bit_u: Vec<usize>,
    pub train_row: [Vec<usize>; AM_COLS],
}

/// nrsc5 interleaver_ma1() and decode_process_pids_am() (1012s section 10.4).
pub fn am_maps() -> &'static AmMaps {
    static M: OnceLock<AmMaps> = OnceLock::new();
    M.get_or_init(|| {
        let at = |b: usize, k: usize, p: usize| {
            let col = (9 * k) % 25;
            let row = (11 * col + 16 * (k / 25) + 11 * (k / 50)) % 32;
            AmBit {
                elem: ((b * 32 + row) * AM_COLS + col) as u32,
                bit: p as u8,
            }
        };
        let mut a = AmMaps {
            bl: Vec::with_capacity(18000),
            ml: Vec::with_capacity(18000),
            bu: Vec::with_capacity(18000),
            mu: Vec::with_capacity(18000),
            el: Vec::with_capacity(12000),
            eu: Vec::with_capacity(24000),
            pids_row_l: Vec::new(),
            pids_bit_l: Vec::new(),
            pids_row_u: Vec::new(),
            pids_bit_u: Vec::new(),
            train_row: Default::default(),
        };
        for n in 0..18000 {
            a.bl.push(at(n / 2250, (n + n / 750 + 1) % 750, n % 3));
            a.ml.push(at((3 * n + 3) % 8, (n + n / 3000 + 3) % 750, 3 + n % 3));
            a.bu.push(at(n / 2250, (n + n / 750) % 750, n % 3));
            a.mu.push(at((3 * n) % 8, (n + n / 3000 + 2) % 750, 3 + n % 3));
        }
        for n in 0..12000 {
            a.el.push(at((3 * n + n / 3000) % 8, (n + n / 6000) % 750, n % 2));
        }
        for n in 0..24000 {
            a.eu.push(at(
                (3 * n + n / 3000 + 2 * (n / 12000)) % 8,
                (n + n / 6000) % 750,
                n % 4,
            ));
        }
        for n in 0..120 {
            let p = n % 4;
            let k = (n + n / 60 + 11) % 30;
            a.pids_row_l.push((11 * (k + k / 15) + 3) % 32);
            a.pids_bit_l.push(p);
            let k = (n + n / 60) % 30;
            a.pids_row_u.push((11 * (k + k / 15) + 3) % 32);
            a.pids_bit_u.push(p);
        }
        for k in 750..800 {
            let col = (9 * k) % 25;
            let row = (11 * col + 16 * (k / 25) + 11 * (k / 50)) % 32;
            a.train_row[col].push(row);
        }
        a
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn viterbi_round_trip() {
        let mut n = crate::util::Noise::new(3);
        for c in [CODE_FM, CODE_E1, CODE_E2] {
            let bits: Vec<u8> = (0..500).map(|_| (n.uni() < 0.5) as u8).collect();
            let mut enc = vec![0u8; 1500];
            conv_encode(&c, &bits, &mut enc);
            let soft: Vec<f32> = enc
                .iter()
                .map(|&b| if b != 0 { 1.0 } else { -1.0 } + 0.6 * n.gauss())
                .collect();
            let mut out = vec![0u8; 500];
            Viterbi::default().decode(&c, &soft, &mut out);
            assert_eq!(out, bits);
        }
    }

    #[test]
    fn rs_corrects_four() {
        let mut b = [0u8; 96];
        for (i, v) in b.iter_mut().enumerate() {
            *v = (i * 7 + 3) as u8;
        }
        rs_encode_header(&mut b);
        let good = b;
        b[3] ^= 0x55;
        b[40] ^= 1;
        b[90] ^= 0xFF;
        b[60] ^= 0x10;
        assert_eq!(rs_decode_header(&mut b), Some(4));
        assert_eq!(b, good);
        b[1] ^= 1;
        b[2] ^= 1;
        b[3] ^= 1;
        b[4] ^= 1;
        b[5] ^= 1;
        assert_ne!(rs_decode_header(&mut b).map(|_| b), Some(good));
    }

    #[test]
    fn checksums() {
        let mut f = b"123456789".to_vec();
        append_fcs(&mut f);
        assert_eq!(fcs16(&f), FCS_GOOD);
        let mut bits = [0u8; 80];
        bits[3] = 1;
        put_crc12(&mut bits);
        assert_eq!(crc12(&bits), {
            let mut v = 0u16;
            for i in 0..12 {
                v = (v << 1) | bits[68 + i] as u16;
            }
            v
        });
    }
}
