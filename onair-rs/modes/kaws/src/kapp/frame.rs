// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! KAPP bursts (spec KAPP-SPEC-v0.1), ported from `core/src/kapp/kapp_frame.cpp` and the message layer of `kapp_arq.cpp`.
//!
//! A burst = ramp up (8) + preamble (Zadoff-Chu roots 41 and 86, 127 symbols each) + header (64 info bits + CRC-16, K = 7 rate 1/2, sent 4 times,
//! BPSK) + payload (LDPC blocks N = 2304 with a CRC-16 each, scrambled, a +1 pilot after every 31 data symbols) + ramp down (8). 80 ksym/s, RRC 0.25.
//! Every block carries a 4-byte message header (last flag, 23-bit offset, length) so a message is placed byte by byte.

use num_complex::Complex32;
use onair_mode_kaal::kris::{self, Mod, Rate, XorShift64};

pub const SYM_RATE: f64 = 80_000.0;
/// Samples per symbol of this port (the C++ uses 8 at 640 ksps; 4 is enough for 100 kHz and halves the work).
pub const SPS: usize = 4;
pub const RATE: f64 = SYM_RATE * SPS as f64;
pub const RAMP: usize = 8;
pub const ZC_LEN: usize = 127;
pub const PRE_SYMS: usize = 2 * ZC_LEN;
pub const HDR_INFO: usize = 80;
pub const HDR_CODED: usize = 172;
pub const HDR_REPEAT: usize = 4;
pub const HDR_SYMS: usize = HDR_CODED * HDR_REPEAT;
pub const FIXED_OVERHEAD: usize = 2 * RAMP + PRE_SYMS + HDR_SYMS;
pub const BLOCK_N: usize = 2304;
pub const PILOT_GROUP: usize = 31;
pub const PILOT_PERIOD: usize = 32;
pub const MAX_BLOCKS: usize = 1023;
pub const RRC_SPAN: usize = 12;
pub const RRC_BETA: f32 = 0.25;

pub const FLAG_ACK_REQUEST: u32 = 1;
pub const FLAG_RETRANSMIT: u32 = 2;
pub const FLAG_FINAL: u32 = 4;
pub const FLAG_ACK: u32 = 8;

#[derive(Clone, Copy, Debug)]
pub struct Profile {
    pub id: usize,
    pub modulation: Mod,
    pub rate: Rate,
    pub payload_bytes: usize,
    pub need_esn0_db: f32,
}

pub const PROFILES: [Profile; 9] = [
    Profile {
        id: 0,
        modulation: Mod::Bpsk,
        rate: Rate::R1_4,
        payload_bytes: 70,
        need_esn0_db: -1.0,
    },
    Profile {
        id: 1,
        modulation: Mod::Qpsk,
        rate: Rate::R1_4,
        payload_bytes: 70,
        need_esn0_db: 2.0,
    },
    Profile {
        id: 2,
        modulation: Mod::Qpsk,
        rate: Rate::R1_2,
        payload_bytes: 142,
        need_esn0_db: 1.5,
    },
    Profile {
        id: 3,
        modulation: Mod::Qpsk,
        rate: Rate::R3_4,
        payload_bytes: 214,
        need_esn0_db: 4.1,
    },
    Profile {
        id: 4,
        modulation: Mod::Qam16,
        rate: Rate::R1_2,
        payload_bytes: 142,
        need_esn0_db: 6.3,
    },
    Profile {
        id: 5,
        modulation: Mod::Qam16,
        rate: Rate::R3_4,
        payload_bytes: 214,
        need_esn0_db: 10.0,
    },
    Profile {
        id: 6,
        modulation: Mod::Qam64,
        rate: Rate::R2_3,
        payload_bytes: 190,
        need_esn0_db: 13.3,
    },
    Profile {
        id: 7,
        modulation: Mod::Qam256,
        rate: Rate::R3_4,
        payload_bytes: 214,
        need_esn0_db: 19.5,
    },
    Profile {
        id: 8,
        modulation: Mod::Qam1024,
        rate: Rate::R5_6,
        payload_bytes: 238,
        need_esn0_db: 26.6,
    },
];

impl Profile {
    pub fn bits_per_sym(&self) -> usize {
        self.modulation.bits()
    }
    pub fn info_bits(&self) -> usize {
        self.payload_bytes * 8 + 16
    }
    pub fn symbols_per_block(&self) -> usize {
        BLOCK_N.div_ceil(self.bits_per_sym())
    }
    pub fn data_symbols(&self, n: usize) -> usize {
        n * self.symbols_per_block()
    }
    pub fn payload_symbols(&self, n: usize) -> usize {
        let d = self.data_symbols(n);
        d + d / PILOT_GROUP
    }
    pub fn burst_symbols(&self, n: usize) -> usize {
        FIXED_OVERHEAD + self.payload_symbols(n)
    }
    pub fn max_blocks_for_ms(&self, ms: f64) -> usize {
        let syms = (ms * 1e-3 * SYM_RATE).floor() as usize;
        if syms <= FIXED_OVERHEAD {
            return 0;
        }
        ((syms - FIXED_OVERHEAD) as f64 * PILOT_GROUP as f64
            / PILOT_PERIOD as f64
            / self.symbols_per_block() as f64)
            .floor() as usize
    }
    pub fn describe(&self) -> String {
        format!(
            "P{} {} {}",
            self.id,
            self.modulation.name(),
            self.rate.name()
        )
    }
}

pub fn profile(id: usize) -> Option<&'static Profile> {
    PROFILES.get(id)
}

// ---- callsign: 7 characters base 37 (A-Z, 0-9, '/'), padded with '/' ----
const POW37_7: u64 = 94_931_877_133;

fn char_code(c: u8) -> u64 {
    let c = c.to_ascii_uppercase();
    match c {
        b'A'..=b'Z' => u64::from(c - b'A'),
        b'0'..=b'9' => 26 + u64::from(c - b'0'),
        _ => 36,
    }
}

pub fn encode_callsign(call: &str) -> u64 {
    let b = call.as_bytes();
    (0..7).fold(0u64, |v, i| v * 37 + b.get(i).map_or(36, |&c| char_code(c)))
}

pub fn decode_callsign(mut v: u64) -> Option<String> {
    if v >= POW37_7 {
        return None;
    }
    let mut s = [b'/'; 7];
    for i in (0..7).rev() {
        let d = (v % 37) as u8;
        s[i] = if d < 26 {
            b'A' + d
        } else if d < 36 {
            b'0' + d - 26
        } else {
            b'/'
        };
        v /= 37;
    }
    let mut n = 7;
    while n > 0 && s[n - 1] == b'/' {
        n -= 1;
    }
    Some(String::from_utf8_lossy(&s[..n]).into_owned())
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Header {
    pub callsign: String,
    pub profile: usize,
    pub blocks: usize,
    pub seq: u32,
    pub flags: u32,
}

fn put(b: &mut Vec<u8>, v: u64, n: u32) {
    for i in (0..n).rev() {
        b.push(((v >> i) & 1) as u8);
    }
}

fn get(b: &[u8], n: usize) -> u64 {
    b.iter()
        .take(n)
        .fold(0, |v, &x| (v << 1) | u64::from(x & 1))
}

pub fn header_info_bits(h: &Header) -> Vec<u8> {
    let mut b = Vec::with_capacity(HDR_INFO);
    put(&mut b, encode_callsign(&h.callsign), 40);
    put(&mut b, (h.profile & 15) as u64, 4);
    put(&mut b, (h.blocks & 1023) as u64, 10);
    put(&mut b, u64::from(h.seq & 63), 6);
    put(&mut b, u64::from(h.flags & 15), 4);
    let c = kris::crc16(&kris::pack_bits(&b));
    put(&mut b, u64::from(c), 16);
    b
}

pub fn parse_header_bits(bits: &[u8]) -> Option<Header> {
    if bits.len() < HDR_INFO {
        return None;
    }
    if u64::from(kris::crc16(&kris::pack_bits(&bits[..64]))) != get(&bits[64..], 16) {
        return None;
    }
    Some(Header {
        callsign: decode_callsign(get(bits, 40))?,
        profile: get(&bits[40..], 4) as usize,
        blocks: get(&bits[44..], 10) as usize,
        seq: get(&bits[54..], 6) as u32,
        flags: get(&bits[60..], 4) as u32,
    })
}

pub fn header_plausible(h: &Header) -> bool {
    let Some(p) = profile(h.profile) else {
        return false;
    };
    if h.blocks < 1 {
        return false;
    }
    if h.flags & FLAG_ACK != 0 {
        return h.profile == 0 && h.blocks == 1;
    }
    h.blocks <= p.max_blocks_for_ms(1000.0).max(1)
}

pub fn header_symbols(h: &Header) -> Vec<Complex32> {
    let coded = kris::conv_encode(0, &header_info_bits(h), true);
    let mut s = Vec::with_capacity(coded.len() * HDR_REPEAT);
    for _ in 0..HDR_REPEAT {
        s.extend(
            coded
                .iter()
                .map(|&c| Complex32::new(if c != 0 { -1.0 } else { 1.0 }, 0.0)),
        );
    }
    s
}

pub fn scrambler(block: usize, n: usize) -> Vec<u8> {
    let mut g = XorShift64::raw(
        0x9E37_79B9_7F4A_7C15u64.wrapping_mul(block as u64 + 1) ^ 0x4B41_5050_5F53_4352,
    );
    let mut out = vec![0u8; n];
    let mut w = 0u64;
    for (i, o) in out.iter_mut().enumerate() {
        if i & 63 == 0 {
            w = g.next();
        }
        *o = ((w >> (i & 63)) & 1) as u8;
    }
    out
}

pub fn preamble() -> &'static [Complex32] {
    static P: std::sync::OnceLock<Vec<Complex32>> = std::sync::OnceLock::new();
    P.get_or_init(|| {
        let mut p = kris::zadoff_chu(41, ZC_LEN);
        p.extend(kris::zadoff_chu(86, ZC_LEN));
        p
    })
}

/// Transmit pulse at SPS samples per symbol, sum of squares = SPS (unit power out).
pub fn rrc_shape() -> &'static [f32] {
    static H: std::sync::OnceLock<Vec<f32>> = std::sync::OnceLock::new();
    H.get_or_init(|| {
        let mut t = kris::rrc_taps(RRC_BETA, SPS, RRC_SPAN);
        let e: f64 = t.iter().map(|&v| f64::from(v) * f64::from(v)).sum();
        let sc = if e > 0.0 {
            (SPS as f64 / e).sqrt() as f32
        } else {
            1.0
        };
        for v in t.iter_mut() {
            *v *= sc;
        }
        t
    })
}

fn encode_block(p: &Profile, idx: usize, data: &[u8], out: &mut Vec<Complex32>) -> bool {
    let k = p.info_bits();
    if kris::ldpc_k(BLOCK_N, p.rate) != Some(k) {
        return false;
    }
    let mut info = kris::unpack_bits(&data[..p.payload_bytes]);
    let crc = kris::crc16(&data[..p.payload_bytes]);
    info.extend((0..16).map(|b| ((crc >> (15 - b)) & 1) as u8));
    let mut cw = vec![0u8; BLOCK_N];
    if !kris::ldpc_encode(BLOCK_N, p.rate, &info, &mut cw) {
        return false;
    }
    for (c, s) in cw.iter_mut().zip(scrambler(idx, BLOCK_N)) {
        *c ^= s;
    }
    cw.resize(p.symbols_per_block() * p.bits_per_sym(), 0);
    out.extend(kris::qam_map(&cw, p.modulation));
    true
}

#[derive(Clone, Debug, Default)]
pub struct BurstSpec {
    pub callsign: String,
    pub profile: usize,
    pub seq: u32,
    pub flags: u32,
    /// Split into blocks of payload_bytes, the last zero padded.
    pub payload: Vec<u8>,
}

/// The burst at the symbol rate (ramps, preamble, header, payload with pilots); empty when the spec is invalid.
pub fn burst_symbols(spec: &BurstSpec) -> Vec<Complex32> {
    let Some(p) = profile(spec.profile) else {
        return Vec::new();
    };
    if spec.payload.is_empty() {
        return Vec::new();
    }
    let bp = p.payload_bytes;
    let nb = spec.payload.len().div_ceil(bp);
    if nb > MAX_BLOCKS {
        return Vec::new();
    }
    let mut data = Vec::new();
    let mut blk = vec![0u8; bp];
    for b in 0..nb {
        blk.fill(0);
        let from = b * bp;
        let take = bp.min(spec.payload.len() - from);
        blk[..take].copy_from_slice(&spec.payload[from..from + take]);
        if !encode_block(p, b, &blk, &mut data) {
            return Vec::new();
        }
    }
    let hdr = Header {
        callsign: spec.callsign.clone(),
        profile: spec.profile,
        blocks: nb,
        seq: spec.seq,
        flags: spec.flags,
    };
    let hs = header_symbols(&hdr);
    let pre = preamble();
    let pi = std::f32::consts::PI;
    let mut s = Vec::with_capacity(FIXED_OVERHEAD + data.len() + data.len() / PILOT_GROUP);
    for k in 0..RAMP {
        let w = (0.5 * pi * (k as f32 + 0.5) / RAMP as f32).sin();
        s.push(pre[0] * (w * w));
    }
    s.extend_from_slice(pre);
    s.extend_from_slice(&hs);
    for (i, d) in data.iter().enumerate() {
        s.push(*d);
        if (i + 1) % PILOT_GROUP == 0 {
            s.push(Complex32::new(1.0, 0.0));
        }
    }
    for k in 0..RAMP {
        let w = (0.5 * pi * (k as f32 + 0.5) / RAMP as f32).cos();
        s.push(Complex32::new(w * w, 0.0));
    }
    s
}

/// The burst at RATE (RRC shaped, unit average power).
pub fn build_burst(spec: &BurstSpec) -> Vec<Complex32> {
    let s = burst_symbols(spec);
    let h = rrc_shape();
    if s.is_empty() {
        return Vec::new();
    }
    let mut out = vec![Complex32::new(0.0, 0.0); (s.len() - 1) * SPS + h.len()];
    for (k, v) in s.iter().enumerate() {
        for (j, &t) in h.iter().enumerate() {
            out[k * SPS + j] += v * t;
        }
    }
    out
}

// ---- message layer (kapp_arq.cpp): 4-byte block header ----
pub const ARQ_HEADER: usize = 4;
pub const ARQ_MAX_MESSAGE: usize = 1 << 23;

pub fn pack_arq_block(offset: u32, last: bool, data: &[u8], cap: usize) -> Option<Vec<u8>> {
    if cap < ARQ_HEADER || data.len() > cap - ARQ_HEADER || data.len() > 255 || offset >= (1 << 23)
    {
        return None;
    }
    let mut out = vec![0u8; cap];
    out[0] = (if last { 0x80 } else { 0 }) | ((offset >> 16) & 0x7F) as u8;
    out[1] = (offset >> 8) as u8;
    out[2] = offset as u8;
    out[3] = data.len() as u8;
    out[ARQ_HEADER..ARQ_HEADER + data.len()].copy_from_slice(data);
    Some(out)
}

/// (offset, last, data).
pub fn unpack_arq_block(b: &[u8]) -> Option<(u32, bool, &[u8])> {
    if b.len() < ARQ_HEADER {
        return None;
    }
    let last = b[0] & 0x80 != 0;
    let off = (u32::from(b[0] & 0x7F) << 16) | (u32::from(b[1]) << 8) | u32::from(b[2]);
    let len = usize::from(b[3]);
    if len > b.len() - ARQ_HEADER {
        return None;
    }
    Some((off, last, &b[ARQ_HEADER..ARQ_HEADER + len]))
}

/// The ACK payload: SNR code (6 bits) and a bitmap of 512 blocks.
pub fn decode_ack_payload(d: &[u8]) -> Option<(f32, usize)> {
    if d.len() < 70 {
        return None;
    }
    let bits = kris::unpack_bits(&d[..70]);
    let code = get(&bits, 6) as i32;
    let ok = bits[6..6 + 512].iter().filter(|&&b| b == 1).count();
    Some((code as f32 - 10.0, ok))
}

/// Receive side of the selective-repeat message layer (`ArqReceiver`): bytes placed by offset; complete when [0, total) is covered.
#[derive(Default)]
pub struct Assembly {
    buf: Vec<u8>,
    have: std::collections::BTreeMap<u32, u32>,
    total: Option<u32>,
}

impl Assembly {
    pub fn add(&mut self, off: u32, last: bool, data: &[u8]) {
        let end = off as usize + data.len();
        if end > ARQ_MAX_MESSAGE {
            return;
        }
        if self.buf.len() < end {
            self.buf.resize(end, 0);
        }
        self.buf[off as usize..end].copy_from_slice(data);
        self.add_interval(off, end as u32);
        if last {
            self.total = Some(end as u32);
        }
    }

    fn add_interval(&mut self, mut a: u32, mut b: u32) {
        if a >= b {
            return;
        }
        let over: Vec<(u32, u32)> = self
            .have
            .range(..=b)
            .filter(|(_, e)| **e >= a)
            .map(|(s, e)| (*s, *e))
            .collect();
        for (s, e) in over {
            self.have.remove(&s);
            a = a.min(s);
            b = b.max(e);
        }
        self.have.insert(a, b);
    }

    pub fn complete(&self) -> bool {
        match self.total {
            Some(t) => self.have.len() == 1 && self.have.get(&0) == Some(&t),
            None => false,
        }
    }

    pub fn message(&self) -> &[u8] {
        let t = self.total.unwrap_or(0) as usize;
        &self.buf[..t.min(self.buf.len())]
    }

    pub fn bytes(&self) -> usize {
        self.have.iter().map(|(a, b)| (b - a) as usize).sum()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn header_and_layer() {
        for p in &PROFILES {
            assert_eq!(
                kris::ldpc_k(BLOCK_N, p.rate),
                Some(p.info_bits()),
                "P{}",
                p.id
            );
        }
        let h = Header {
            callsign: "LY2/AB".into(),
            profile: 4,
            blocks: 3,
            seq: 9,
            flags: FLAG_FINAL,
        };
        let b = header_info_bits(&h);
        assert_eq!(parse_header_bits(&b), Some(h));
        assert_eq!(header_symbols(&Header::default()).len(), HDR_SYMS);
        let mut a = Assembly::default();
        a.add(4, true, b"efg");
        assert!(!a.complete());
        a.add(0, false, b"abcd");
        assert!(a.complete());
        assert_eq!(a.message(), b"abcdefg");
        let blk = pack_arq_block(1000, true, b"xyz", 20).unwrap();
        assert_eq!(unpack_arq_block(&blk), Some((1000, true, &b"xyz"[..])));
    }
}
