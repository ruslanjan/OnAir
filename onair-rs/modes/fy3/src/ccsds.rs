// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CCSDS pieces of the HRPT / AHRPT and FY-3 links (port of core/src/meteor/meteor_proto.cpp's frame
//! layer and the Viterbi decoders of core/src/hrpt/hrpt_proto.cpp and core/src/fy3/fy3_proto.cpp; the
//! same code as modes/wxsat has, copied so the crates stay apart): the randomiser, Reed-Solomon
//! (255,223) in the dual or the conventional basis, the K = 7 r = 1/2 convolutional code and a soft
//! Viterbi decoder that also keeps its path metric, a bit deframer and space packets across M_PDU
//! zones (both directions).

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
    acc: i64,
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
            acc: 0,
        }
    }
    pub fn reset(&mut self) {
        self.m = [0; 64];
        self.dec.clear();
        self.out.clear();
        self.acc = 0;
    }
    /// The metric of the best path over everything pushed since the reset: the correlation of the
    /// received soft values with the code. A wrong pairing or polarity decodes noise and scores far lower.
    pub fn score(&self) -> f64 {
        self.acc as f64 + self.m.iter().copied().max().unwrap_or(0) as f64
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
            self.acc += mx as i64;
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
            self.inv = ei < e;
            self.hits += 1;
            self.misses = 0;
            self.start();
        }
        None
    }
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
}
