// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CCSDS pieces, copied from the wxsat crate (modes/wxsat/src/ccsds.rs; port of core/src/meteor/meteor_proto.cpp's
//! frame layer, core/src/hrpt/hrpt_proto.cpp's Viterbi and core/src/ccsds/ccsds_rice.cpp), with the Rice coder's
//! plain CCSDS 121 bit stream (no byte alignment between reference sample intervals, as VIIRS sends it) added:
//! the randomiser, Reed-Solomon (255,223) in the dual or the conventional basis, the K = 7 r = 1/2
//! convolutional code and a soft Viterbi decoder, a bit deframer, CRC-16, space packets across
//! M_PDU zones (both directions) and the CCSDS 121 Rice coder.

use std::sync::LazyLock;

pub const ASM: u32 = 0x1ACF_FC1D;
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

struct Branch {
    a: [i8; 128],
    b: [i8; 128],
    se_a: [i16; 32],
    se_b: [i16; 32],
    so_a: [i16; 32],
    so_b: [i16; 32],
}
static BRANCH: LazyLock<Branch> = LazyLock::new(|| {
    let mut br = Branch {
        a: [0; 128],
        b: [0; 128],
        se_a: [0; 32],
        se_b: [0; 32],
        so_a: [0; 32],
        so_b: [0; 32],
    };
    for r in 0..128u32 {
        br.a[r as usize] = if parity(r & POLY_A) == 1 { 1 } else { -1 };
        br.b[r as usize] = if parity(r & POLY_B) == 1 { 1 } else { -1 };
    }
    for j in 0..32 {
        br.se_a[j] = br.a[2 * j] as i16;
        br.se_b[j] = br.b[2 * j] as i16;
        br.so_a[j] = br.a[2 * j + 1] as i16;
        br.so_b[j] = br.b[2 * j + 1] as i16;
    }
    br
});

const TB: usize = 96;
const EMIT: usize = 64;

/// Soft-decision Viterbi for the K = 7 code (no inverted output: the caller negates b for CCSDS),
/// continuous, traceback 96. Soft values > 0 are a 1.
#[derive(Clone, Debug)]
pub struct Viterbi {
    m: [i16; 64],
    dec: Vec<u64>,
    out: Vec<u8>,
    tb: Vec<u8>,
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
    fn traceback(&mut self, emit: usize) {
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

// ------------------------------------------------------------------ deframer
/// Bits -> fixed length frames with a sync word of up to 64 bits, either polarity. A frame starts with
/// the sync word and has `frame_bits` bits, MSB first.
#[derive(Clone, Debug, Default)]
pub struct Deframer {
    sync: u64,
    mask: u64,
    sr: u64,
    sync_bits: usize,
    frame_bits: usize,
    tol_acq: u32,
    tol_track: u32,
    allow_inv: bool,
    lock: bool,
    inv: bool,
    pos: usize,
    misses: u32,
    frame: Vec<u8>,
    pub hits: u64,
    confirm: bool,
    confirmed: bool,
}

impl Deframer {
    pub fn new(
        sync: u64,
        sync_bits: usize,
        frame_bits: usize,
        tol_acq: u32,
        tol_track: u32,
        allow_inv: bool,
    ) -> Self {
        let mut d = Deframer {
            sync,
            mask: if sync_bits >= 64 {
                !0
            } else {
                (1u64 << sync_bits) - 1
            },
            sync_bits,
            frame_bits,
            tol_acq,
            tol_track,
            allow_inv,
            frame: vec![0; frame_bits.div_ceil(8)],
            ..Default::default()
        };
        d.reset();
        d
    }
    pub fn reset(&mut self) {
        self.lock = false;
        self.inv = false;
        self.pos = 0;
        self.misses = 0;
        self.sr = 0;
    }
    pub fn locked(&self) -> bool {
        self.lock
    }
    /// Frames only after a second sync word one frame after the first (long sync-free frames on noise).
    pub fn set_confirm(&mut self, on: bool) {
        self.confirm = on;
    }
    fn start(&mut self) {
        self.frame.fill(0);
        for b in 0..self.sync_bits {
            if self.sync >> (self.sync_bits - 1 - b) & 1 != 0 {
                self.frame[b >> 3] |= 0x80 >> (b & 7);
            }
        }
        self.pos = self.sync_bits;
    }
    /// One bit; Some(frame) when a frame is complete.
    #[inline]
    pub fn push(&mut self, bit: u8) -> Option<&[u8]> {
        let bit = bit & 1;
        self.sr = self.sr << 1 | bit as u64;
        if self.lock && self.pos >= self.sync_bits {
            if bit ^ self.inv as u8 != 0 {
                self.frame[self.pos >> 3] |= 0x80 >> (self.pos & 7);
            }
            self.pos += 1;
            if self.pos == self.frame_bits {
                self.pos = 0;
                if !self.confirmed {
                    return None;
                }
                return Some(&self.frame);
            }
            return None;
        }
        let e = ((self.sr ^ self.sync) & self.mask).count_ones();
        let ei = if self.allow_inv {
            self.sync_bits as u32 - e
        } else {
            self.sync_bits as u32 + 1
        };
        if self.lock {
            self.pos += 1;
            if self.pos < self.sync_bits {
                return None;
            }
            if e.min(ei) <= self.tol_track {
                self.confirmed = true;
                self.misses = 0;
                self.inv = ei < e;
                self.hits += 1;
                self.start();
                return None;
            }
            self.misses += 1;
            if self.misses > 3 {
                self.lock = false;
                self.pos = 0;
                return None;
            }
            self.start();
            return None;
        }
        if e <= self.tol_acq || ei <= self.tol_acq {
            self.lock = true;
            self.confirmed = !self.confirm;
            self.inv = ei < e;
            self.hits += 1;
            self.misses = 0;
            self.start();
        }
        None
    }
}

// ------------------------------------------------------------------ CRC
/// CRC-16 CCITT (0x1021, start 0xFFFF, no final XOR).
pub fn crc16(p: &[u8]) -> u16 {
    let mut c: u16 = 0xFFFF;
    for &b in p {
        c ^= (b as u16) << 8;
        for _ in 0..8 {
            c = if c & 0x8000 != 0 {
                (c << 1) ^ 0x1021
            } else {
                c << 1
            };
        }
    }
    c
}

// ------------------------------------------------------------------ space packets
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Packet {
    pub apid: u16,
    pub seq_flag: u8,
    pub seq: u16,
    pub data: Vec<u8>,
}

/// Reassembles space packets across the packet zones of one virtual channel; a gap in the frame
/// counter drops the packet being built. At most `max_len` bytes a packet.
#[derive(Clone, Debug)]
pub struct PacketDemux {
    buf: Vec<u8>,
    have: bool,
    last: Option<u32>,
    pub packets: u64,
    pub dropped: u64,
    /// Idle packets (APID 2047) are passed on too.
    pub keep_idle: bool,
    /// Packets with a non-zero version field are taken as garbage.
    pub strict_version: bool,
}

impl Default for PacketDemux {
    fn default() -> Self {
        PacketDemux {
            buf: Vec::new(),
            have: false,
            last: None,
            packets: 0,
            dropped: 0,
            keep_idle: false,
            strict_version: true,
        }
    }
}

const MAX_PACKET: usize = 70_000;

impl PacketDemux {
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
            if self.strict_version && h[0] >> 5 != 0 {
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
            if apid != 0x7FF || self.keep_idle {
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
    /// One zone: the frame counter, the first header pointer (0x7FF none) and the zone bytes.
    pub fn push(
        &mut self,
        counter: u32,
        counter_mod: u32,
        fhp: usize,
        zone: &[u8],
        out: &mut Vec<Packet>,
    ) {
        if let Some(l) = self.last {
            if counter != (l + 1) % counter_mod {
                if self.have && !self.buf.is_empty() {
                    self.dropped += 1;
                }
                self.have = false;
                self.buf.clear();
            }
        }
        self.last = Some(counter);
        if fhp == 0x7FF {
            if self.have {
                self.take(zone, out);
            }
            return;
        }
        if fhp >= zone.len() {
            return;
        }
        if self.have {
            self.take(&zone[..fhp], out);
        }
        if !self.buf.is_empty() {
            self.dropped += 1;
        }
        self.buf.clear();
        self.have = true;
        self.take(&zone[fhp..], out);
    }
}

/// Packs packets into zones of `zone` bytes (the test signals).
#[derive(Clone, Debug, Default)]
pub struct PacketMux {
    q: Vec<u8>,
    starts: Vec<usize>,
    pub zone: usize,
}

impl PacketMux {
    pub fn new(zone: usize) -> Self {
        PacketMux {
            zone,
            ..Default::default()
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
    pub fn waiting(&self) -> usize {
        self.q.len()
    }
    /// Pad the last zone with an idle packet.
    pub fn flush(&mut self) {
        let z = self.zone;
        let mut pad = z - self.q.len() % z;
        if pad == z && !self.q.is_empty() {
            return;
        }
        if pad < 7 {
            pad += z;
        }
        let fill = vec![0x55u8; pad - 6];
        self.add(0x7FF, 3, 0, &fill);
    }
    /// The next zone and its first header pointer, None when less than a zone waits.
    pub fn next(&mut self) -> Option<(usize, Vec<u8>)> {
        let z = self.zone;
        if self.q.len() < z {
            return None;
        }
        let fhp = self
            .starts
            .iter()
            .copied()
            .find(|&s| s < z)
            .unwrap_or(0x7FF);
        let zone: Vec<u8> = self.q.drain(..z).collect();
        self.starts = self
            .starts
            .iter()
            .filter(|&&s| s >= z)
            .map(|s| s - z)
            .collect();
        Some((fhp, zone))
    }
}

// ------------------------------------------------------------------ Rice (CCSDS 121)
pub const SZ_ALLOW_K13: i32 = 1;
pub const SZ_MSB: i32 = 16;
pub const SZ_NN: i32 = 32;
const ROS: usize = 5;
const SEGMENT: usize = 64;
const SE_MAX: u32 = 90;

#[derive(Clone, Debug)]
pub struct RiceParams {
    pub bits_per_sample: u32,
    pub block_size: usize,
    pub rsi_blocks: usize,
    pub preprocess: bool,
    /// Every reference sample interval starts on a byte boundary (SZIP); false: the plain CCSDS 121 stream (VIIRS).
    pub byte_align_rsi: bool,
}

fn id_length(bps: u32) -> u32 {
    if bps <= 8 {
        3
    } else if bps <= 16 {
        4
    } else {
        5
    }
}

fn map_residual(x: i64, xhat: i64, xmax: i64) -> u32 {
    let d = x - xhat;
    let theta = xhat.min(xmax - xhat);
    if d >= 0 && d <= theta {
        (2 * d) as u32
    } else if d < 0 && -d <= theta {
        (-2 * d - 1) as u32
    } else {
        (theta + d.abs()) as u32
    }
}

fn unmap_residual(m: u32, xhat: i64, xmax: i64) -> i64 {
    let theta = xhat.min(xmax - xhat);
    if m as i64 <= 2 * theta {
        if m & 1 != 0 {
            xhat - (m as i64 + 1) / 2
        } else {
            xhat + m as i64 / 2
        }
    } else {
        let a = m as i64 - theta;
        if xhat - theta == 0 {
            xhat + a
        } else {
            xhat - a
        }
    }
}

struct BitRd<'a> {
    p: &'a [u8],
    pos: usize,
    bad: bool,
}
impl BitRd<'_> {
    fn get(&mut self, k: u32) -> u32 {
        let mut v = 0u32;
        for _ in 0..k {
            if self.pos >= self.p.len() * 8 {
                self.bad = true;
                return 0;
            }
            v = (v << 1) | ((self.p[self.pos >> 3] >> (7 - (self.pos & 7))) & 1) as u32;
            self.pos += 1;
        }
        v
    }
    fn fs(&mut self) -> u32 {
        let mut z = 0u32;
        loop {
            if self.pos >= self.p.len() * 8 {
                self.bad = true;
                return 0;
            }
            let b = (self.p[self.pos >> 3] >> (7 - (self.pos & 7))) & 1;
            self.pos += 1;
            if b != 0 {
                return z;
            }
            z += 1;
            if z > (1 << 20) {
                self.bad = true;
                return 0;
            }
        }
    }
    fn align(&mut self) {
        self.pos = (self.pos + 7) & !7;
    }
}

#[derive(Default)]
struct BitWr {
    out: Vec<u8>,
    fill: u32,
}
impl BitWr {
    fn put(&mut self, v: u32, k: u32) {
        for i in (0..k).rev() {
            if self.fill == 0 {
                self.out.push(0);
            }
            if (v >> i) & 1 != 0 {
                if let Some(l) = self.out.last_mut() {
                    *l |= 0x80 >> self.fill;
                }
            }
            self.fill = (self.fill + 1) & 7;
        }
    }
    fn fs(&mut self, z: u32) {
        for _ in 0..z {
            self.put(0, 1);
        }
        self.put(1, 1);
    }
    fn align(&mut self) {
        self.fill = 0;
    }
}

/// Decodes up to `samples` samples (each reference sample interval byte aligned, as SZIP). Returns
/// the samples decoded (fewer when the data ran out or were corrupt).
pub fn rice_decode(input: &[u8], p: &RiceParams, samples: usize) -> Vec<u16> {
    let bps = p.bits_per_sample.clamp(1, 16);
    let j = p.block_size.clamp(1, 64);
    let rsi_b = p.rsi_blocks.clamp(1, 4096);
    let id_len = id_length(bps);
    let id_uncomp = (1u32 << id_len) - 1;
    let xmax = (1i64 << bps) - 1;
    let mut br = BitRd {
        p: input,
        pos: 0,
        bad: false,
    };
    let samples = samples.min(1 << 24);
    let mut out = Vec::with_capacity(samples);
    let mut res = vec![0u32; rsi_b * j];
    while out.len() < samples {
        let left = samples - out.len();
        let want = (rsi_b * j).min(left.div_ceil(j) * j);
        let blocks = want / j;
        let mut got = 0usize;
        let mut b = 0usize;
        while b < blocks && !br.bad {
            let reference = p.preprocess && b == 0;
            let base = b * j;
            let id = br.get(id_len);
            if id == 0 {
                let se = br.get(1);
                if reference {
                    res[base] = br.get(bps);
                }
                if se != 0 {
                    let mut i = if reference { 1 } else { 0 };
                    while i < j {
                        let m = br.fs();
                        if m > SE_MAX || br.bad {
                            br.bad = true;
                            break;
                        }
                        let mut s = 0u32;
                        while (s + 1) * (s + 2) / 2 <= m {
                            s += 1;
                        }
                        let bb = m - s * (s + 1) / 2;
                        let aa = s - bb;
                        if i & 1 == 0 {
                            res[base + i] = aa;
                            i += 1;
                            if i < j {
                                res[base + i] = bb;
                                i += 1;
                            }
                        } else {
                            res[base + i] = bb;
                            i += 1;
                        }
                    }
                    b += 1;
                } else {
                    let f = br.fs() as usize;
                    let mut zb = f + 1;
                    if zb == ROS {
                        zb = (blocks - b).min(SEGMENT - (b % SEGMENT));
                    } else if zb > ROS {
                        zb -= 1;
                    }
                    zb = zb.min(blocks - b).max(1);
                    let from = if reference { 1 } else { 0 };
                    for v in res[base + from..base + zb * j].iter_mut() {
                        *v = 0;
                    }
                    b += zb;
                }
            } else if id == id_uncomp {
                for i in 0..j {
                    res[base + i] = br.get(bps);
                }
                b += 1;
            } else {
                let k = id - 1;
                let mut i0 = 0;
                if reference {
                    res[base] = br.get(bps);
                    i0 = 1;
                }
                for i in i0..j {
                    let f = br.fs();
                    res[base + i] = if k < 32 {
                        f.checked_shl(k).unwrap_or(0)
                    } else {
                        0
                    };
                }
                if k > 0 {
                    for i in i0..j {
                        res[base + i] |= br.get(k);
                    }
                }
                b += 1;
            }
            if !br.bad {
                got = b.min(blocks) * j;
            }
        }
        let take = got.min(want).min(left);
        if p.preprocess {
            let mut x = 0i64;
            for (i, &r) in res.iter().enumerate().take(take) {
                x = if i == 0 {
                    (r as i64).min(xmax)
                } else {
                    unmap_residual(r, x, xmax)
                };
                x = x.clamp(0, xmax);
                out.push(x as u16);
            }
        } else {
            for &r in res.iter().take(take) {
                out.push((r as i64).min(xmax) as u16);
            }
        }
        if br.bad || got < want {
            break;
        }
        if p.byte_align_rsi {
            br.align();
        }
    }
    out
}

/// The encoder (test signals): picks the cheapest option per block.
pub fn rice_encode(input: &[u16], p: &RiceParams) -> Vec<u8> {
    let bps = p.bits_per_sample.clamp(1, 16);
    let j = p.block_size.clamp(1, 64);
    let rsi_b = p.rsi_blocks.max(1);
    let id_len = id_length(bps);
    let id_uncomp = (1u32 << id_len) - 1;
    let k_max = (1u32 << id_len) - 3;
    let xmax = (1i64 << bps) - 1;
    let mut bw = BitWr::default();
    let total = input.len().div_ceil(j) * j;
    let v: Vec<u32> = (0..total)
        .map(|i| (*input.get(i).or(input.last()).unwrap_or(&0) as u32).min(xmax as u32))
        .collect();
    let mut start = 0;
    while start < total {
        let len = (rsi_b * j).min(total - start);
        let r: Vec<u32> = (0..len)
            .map(|i| {
                if !p.preprocess || i == 0 {
                    v[start + i]
                } else {
                    map_residual(v[start + i] as i64, v[start + i - 1] as i64, xmax)
                }
            })
            .collect();
        let blocks = len / j;
        let mut b = 0;
        while b < blocks {
            let reference = p.preprocess && b == 0;
            let o = &r[b * j..(b + 1) * j];
            let i0 = if reference { 1 } else { 0 };
            if o[i0..].iter().all(|&x| x == 0) {
                let mut run = 1;
                while b + run < blocks && run < SEGMENT - (b % SEGMENT) {
                    if r[(b + run) * j..(b + run + 1) * j].iter().any(|&x| x != 0) {
                        break;
                    }
                    run += 1;
                }
                let to_end = (blocks - b).min(SEGMENT - (b % SEGMENT));
                bw.put(0, id_len);
                bw.put(0, 1);
                if reference {
                    bw.put(o[0], bps);
                }
                if run < ROS {
                    bw.fs(run as u32 - 1);
                } else if run == to_end {
                    bw.fs(ROS as u32 - 1);
                } else {
                    bw.fs(run as u32);
                }
                b += run;
                continue;
            }
            let mut best = (j as u64) * bps as u64;
            let mut opt: i32 = -2;
            let mut k = 0;
            while k <= k_max && k < bps {
                let mut c: u64 = o[i0..]
                    .iter()
                    .map(|&x| (x >> k) as u64 + 1 + k as u64)
                    .sum();
                if reference {
                    c += bps as u64;
                }
                if c < best {
                    best = c;
                    opt = k as i32;
                }
                k += 1;
            }
            {
                let mut c = 1 + if reference { bps as u64 } else { 0 };
                let mut ok = true;
                let mut i = 0;
                while i < j && ok {
                    let a = if reference && i == 0 { 0 } else { o[i] } as u64;
                    let bb = if i + 1 < j { o[i + 1] } else { 0 } as u64;
                    let g = (a + bb) * (a + bb + 1) / 2 + bb;
                    if g > SE_MAX as u64 {
                        ok = false;
                    } else {
                        c += g + 1;
                    }
                    i += 2;
                }
                if ok && c < best && j.is_multiple_of(2) {
                    opt = -1;
                }
            }
            if opt == -2 {
                bw.put(id_uncomp, id_len);
                for &x in o {
                    bw.put(x, bps);
                }
            } else if opt == -1 {
                bw.put(0, id_len);
                bw.put(1, 1);
                if reference {
                    bw.put(o[0], bps);
                }
                let mut i = 0;
                while i < j {
                    let a = if reference && i == 0 { 0 } else { o[i] };
                    let bb = o[i + 1];
                    bw.fs((a + bb) * (a + bb + 1) / 2 + bb);
                    i += 2;
                }
            } else {
                let k = opt as u32;
                bw.put(k + 1, id_len);
                if reference {
                    bw.put(o[0], bps);
                }
                for &x in &o[i0..] {
                    bw.fs(x >> k);
                }
                if k > 0 {
                    for &x in &o[i0..] {
                        bw.put(x & ((1 << k) - 1), k);
                    }
                }
            }
            b += 1;
        }
        if p.byte_align_rsi {
            bw.align();
        }
        start += rsi_b * j;
    }
    bw.out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::Rng;

    #[test]
    fn pn_starts_right() {
        let mut b = [0u8; 4];
        pn_xor(&mut b);
        assert_eq!(b, [0xFF, 0x48, 0x0E, 0xC0]);
    }

    #[test]
    fn rs_corrects_16_both_bases() {
        let mut rng = Rng::new(3);
        for dual in [false, true] {
            let data: Vec<u8> = (0..223).map(|_| rng.next_u64() as u8).collect();
            let par = rs_encode(&data, dual);
            let mut cw = [0u8; 255];
            cw[..223].copy_from_slice(&data);
            cw[223..].copy_from_slice(&par);
            let clean = cw;
            assert_eq!(rs_decode(&mut cw.clone(), dual), Some(0));
            for k in 0..16 {
                cw[(k * 37 + 5) % 255] ^= (k as u8).wrapping_mul(7) | 1;
            }
            assert_eq!(rs_decode(&mut cw, dual), Some(16));
            assert_eq!(cw, clean);
            for k in 0..20 {
                cw[(k * 11 + 1) % 255] ^= 0x5A;
            }
            let before = cw;
            assert_eq!(rs_decode(&mut cw, dual), None);
            assert_eq!(cw, before);
        }
    }

    #[test]
    fn frame_round_trip() {
        let data: Vec<u8> = (0..892).map(|i| (i * 7) as u8).collect();
        let mut f = encode_frame(&data, 4, false);
        f[100] ^= 0xFF;
        f[700] ^= 0x01;
        let mut out = vec![0u8; 892];
        assert_eq!(decode_frame(&f[4..], 4, false, &mut out), Some(2));
        assert_eq!(out, data);
    }

    #[test]
    fn viterbi_decodes_noisy_stream() {
        let mut rng = Rng::new(9);
        let bits: Vec<u8> = (0..4000).map(|_| (rng.next_u64() & 1) as u8).collect();
        let mut e = ConvEncoder::new(false);
        let mut v = Viterbi::new();
        for &b in &bits {
            let (a, c) = e.push(b);
            let na = (if a == 1 { 40.0 } else { -40.0 }) + 25.0 * rng.gauss();
            let nc = (if c == 1 { 40.0 } else { -40.0 }) + 25.0 * rng.gauss();
            v.push(na as i32, nc as i32);
        }
        v.flush();
        let errs = v
            .out()
            .iter()
            .zip(&bits)
            .take(3950)
            .filter(|(a, b)| a != b)
            .count();
        let pos: Vec<usize> = v
            .out()
            .iter()
            .zip(&bits)
            .enumerate()
            .filter(|(_, (a, b))| a != b)
            .map(|(i, _)| i)
            .collect();
        assert!(errs < 5, "{errs} {pos:?} {}", v.out().len());
    }

    #[test]
    fn packets_through_zones() {
        let mut mux = PacketMux::new(100);
        for k in 0..20u16 {
            mux.add(64 + k % 3, 3, k, &vec![k as u8; 30 + k as usize * 7]);
        }
        mux.flush();
        let mut d = PacketDemux::default();
        let mut out = Vec::new();
        let mut c = 0u32;
        while let Some((fhp, z)) = mux.next() {
            d.push(c, 1 << 24, fhp, &z, &mut out);
            c += 1;
        }
        assert_eq!(out.len(), 20);
        assert_eq!(out[19].data, vec![19u8; 30 + 19 * 7]);
    }

    #[test]
    fn rice_round_trip() {
        let p = RiceParams {
            bits_per_sample: 8,
            block_size: 16,
            rsi_blocks: 7,
            preprocess: true,
            byte_align_rsi: true,
        };
        let mut rng = Rng::new(1);
        let line: Vec<u16> = (0..100)
            .map(|x| {
                if x < 40 {
                    0
                } else {
                    (x * 2 + (rng.next_u64() % 5) as usize) as u16
                }
            })
            .collect();
        let enc = rice_encode(&line, &p);
        let dec = rice_decode(&enc, &p, 100);
        assert_eq!(dec, line);
        assert!(rice_decode(&[0xFF; 3], &p, 100).len() <= 100);
    }
}
