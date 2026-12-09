// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! KAIT framing and the transmit side, ported from `core/src/kait/kait_frame.cpp` (spec KAIT-SPEC-v0.1).
//!
//! One burst of about 10 s: [sweep pair] [header] [layer 0 .. layer N-1] [sweep pair]. Single carrier, 158 ksym/s, root-raised-cosine 0.2,
//! 4 samples per symbol (632 ksps). A pilot (+-1) follows every 31 data symbols. The sweeps (a linear chirp up then down, 40 ms each, +-85 kHz)
//! give the burst timing, the carrier offset and the sample clock error. The embedded picture stream is cut into layers, robust ones first; each
//! layer has its own modulation, LDPC rate (n = 7680), repetition (BPSK only) and block count. Every block carries a CRC-16. The header (290 bits
//! with CRC-16, K = 7 rate 1/4 convolutional code, BPSK) is sent 16 times.

use super::codec::{self, Encoded, Image};
use crate::kris::{self, Mod, Rate, XorShift64};
use num_complex::Complex32;
use std::f64::consts::PI;
use std::sync::OnceLock;

pub const SYM_RATE: f64 = 158_000.0;
pub const BANDWIDTH_HZ: f64 = 190_000.0;
pub const SPS: usize = 4;
pub const RATE: f64 = SYM_RATE * SPS as f64;
pub const RRC_BETA: f32 = 0.2;
pub const RRC_SPAN: usize = 12;
pub const LDPC_N: usize = 7680;
pub const BLOCK_CRC_BITS: usize = 16;
pub const PILOT_GROUP: usize = 31;
pub const PILOT_PERIOD: usize = PILOT_GROUP + 1;
pub const SWEEP_SAMPLES: usize = 25_280;
pub const SWEEP_HALF_BAND_HZ: f64 = 85_000.0;
pub const GUARD_SAMPLES: usize = 48;
pub const MAX_LAYERS: usize = 8;
pub const HEADER_INFO_BITS: usize = 290;
pub const HEADER_CODED_BITS: usize = (HEADER_INFO_BITS + 6) * 4;
pub const HEADER_REPEAT: usize = 16;
pub const HEADER_DATA_SYMS: usize = HEADER_CODED_BITS * HEADER_REPEAT;
pub const MAX_CALLSIGN: usize = 9;
pub const BURST_SECONDS: f64 = 10.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LayerSpec {
    pub modulation: Mod,
    pub rate: Rate,
    pub rep: usize,
    pub blocks: usize,
}

impl Default for LayerSpec {
    fn default() -> Self {
        LayerSpec {
            modulation: Mod::Bpsk,
            rate: Rate::R1_4,
            rep: 1,
            blocks: 0,
        }
    }
}

pub struct LayerShape {
    pub modulation: Mod,
    pub rate: Rate,
    pub rep: usize,
    pub share_percent: usize,
}

pub struct Profile {
    pub name: &'static str,
    pub layers: &'static [LayerShape],
}

const fn ls(modulation: Mod, rate: Rate, rep: usize, share_percent: usize) -> LayerShape {
    LayerShape {
        modulation,
        rate,
        rep,
        share_percent,
    }
}

pub const PROFILES: [Profile; 4] = [
    Profile {
        name: "Balanced",
        layers: &[
            ls(Mod::Bpsk, Rate::R1_4, 8, 20),
            ls(Mod::Bpsk, Rate::R1_4, 4, 8),
            ls(Mod::Bpsk, Rate::R1_4, 2, 8),
            ls(Mod::Bpsk, Rate::R1_4, 1, 6),
            ls(Mod::Qpsk, Rate::R1_4, 1, 7),
            ls(Mod::Qpsk, Rate::R2_3, 1, 8),
            ls(Mod::Qpsk, Rate::R9_10, 1, 22),
            ls(Mod::Qam16, Rate::R3_4, 1, 21),
        ],
    },
    Profile {
        name: "Robust",
        layers: &[
            ls(Mod::Bpsk, Rate::R1_4, 8, 30),
            ls(Mod::Bpsk, Rate::R1_4, 4, 15),
            ls(Mod::Bpsk, Rate::R1_4, 2, 15),
            ls(Mod::Bpsk, Rate::R1_4, 1, 12),
            ls(Mod::Qpsk, Rate::R1_4, 1, 12),
            ls(Mod::Qpsk, Rate::R2_3, 1, 16),
        ],
    },
    Profile {
        name: "Quality",
        layers: &[
            ls(Mod::Bpsk, Rate::R1_4, 4, 6),
            ls(Mod::Bpsk, Rate::R1_4, 1, 5),
            ls(Mod::Qpsk, Rate::R1_4, 1, 5),
            ls(Mod::Qpsk, Rate::R2_3, 1, 8),
            ls(Mod::Qpsk, Rate::R9_10, 1, 20),
            ls(Mod::Qam16, Rate::R3_4, 1, 22),
            ls(Mod::Qam16, Rate::R5_6, 1, 14),
            ls(Mod::Qam64, Rate::R5_6, 1, 20),
        ],
    },
    Profile {
        name: "Direct",
        layers: &[
            ls(Mod::Bpsk, Rate::R1_4, 8, 5),
            ls(Mod::Bpsk, Rate::R1_4, 2, 3),
            ls(Mod::Qpsk, Rate::R1_4, 1, 3),
            ls(Mod::Qpsk, Rate::R9_10, 1, 89),
        ],
    },
];

pub fn info_bits_per_block(r: Rate) -> usize {
    kris::ldpc_k(LDPC_N, r).unwrap_or(0)
}
pub fn payload_bytes_per_block(r: Rate) -> usize {
    info_bits_per_block(r).saturating_sub(BLOCK_CRC_BITS) / 8
}
pub fn symbols_per_block(l: &LayerSpec) -> usize {
    LDPC_N / l.modulation.bits() * l.rep.max(1)
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Header {
    pub callsign: String,
    pub width: usize,
    pub height: usize,
    pub levels: usize,
    pub top_plane: i32,
    pub profile: usize,
    pub layers: Vec<LayerSpec>,
    pub decisions: u32,
}

impl Header {
    pub fn data_symbols(&self) -> usize {
        HEADER_DATA_SYMS
            + self
                .layers
                .iter()
                .map(|l| l.blocks * symbols_per_block(l))
                .sum::<usize>()
    }
    pub fn stream_bytes(&self) -> usize {
        self.layers
            .iter()
            .map(|l| l.blocks * payload_bytes_per_block(l.rate))
            .sum()
    }
    pub fn slots(&self) -> usize {
        let d = self.data_symbols();
        d + d / PILOT_GROUP
    }
    pub fn end_sweep_offset(&self) -> usize {
        2 * SWEEP_SAMPLES + GUARD_SAMPLES + SPS * self.slots() + GUARD_SAMPLES
    }
    pub fn burst_samples(&self) -> usize {
        self.end_sweep_offset() + 2 * SWEEP_SAMPLES
    }
    pub fn stream_info(&self) -> codec::StreamInfo {
        codec::StreamInfo {
            w: self.width,
            h: self.height,
            levels: self.levels,
            top_plane: self.top_plane,
            decisions: self.decisions,
        }
    }
}

fn put(b: &mut Vec<u8>, v: u64, n: usize) {
    for i in (0..n).rev() {
        b.push(((v >> i) & 1) as u8);
    }
}

fn get(b: &[u8], pos: &mut usize, n: usize) -> u64 {
    let mut v = 0u64;
    for _ in 0..n {
        v = (v << 1) | u64::from(b.get(*pos).copied().unwrap_or(0) & 1);
        *pos += 1;
    }
    v
}

fn char_code(c: char) -> u64 {
    let c = c.to_ascii_uppercase();
    match c {
        'A'..='Z' => 1 + (c as u64 - 'A' as u64),
        '0'..='9' => 27 + (c as u64 - '0' as u64),
        '-' => 38,
        '.' => 39,
        _ => 37,
    }
}

fn code_char(v: u64) -> Option<char> {
    match v {
        1..=26 => Some((b'A' + (v - 1) as u8) as char),
        27..=36 => Some((b'0' + (v - 27) as u8) as char),
        37 => Some('/'),
        38 => Some('-'),
        39 => Some('.'),
        _ => None,
    }
}

const MODS: [Mod; 6] = [
    Mod::Bpsk,
    Mod::Qpsk,
    Mod::Qam16,
    Mod::Qam64,
    Mod::Qam256,
    Mod::Qam1024,
];
const RATES: [Rate; 7] = [
    Rate::R1_4,
    Rate::R1_3,
    Rate::R1_2,
    Rate::R2_3,
    Rate::R3_4,
    Rate::R5_6,
    Rate::R9_10,
];

fn bits_to_bytes(b: &[u8]) -> Vec<u8> {
    let mut o = vec![0u8; b.len().div_ceil(8)];
    for (i, &v) in b.iter().enumerate() {
        o[i / 8] |= (v & 1) << (7 - i % 8);
    }
    o
}

pub fn header_info_bits(h: &Header) -> Vec<u8> {
    let mut b = Vec::with_capacity(HEADER_INFO_BITS);
    put(&mut b, 1, 4);
    let cs: Vec<char> = h.callsign.chars().collect();
    for i in 0..MAX_CALLSIGN {
        put(&mut b, cs.get(i).map_or(0, |&c| char_code(c)), 6);
    }
    put(&mut b, h.width as u64, 13);
    put(&mut b, h.height as u64, 13);
    put(&mut b, h.levels as u64, 3);
    put(&mut b, (h.top_plane + 1) as u64, 4);
    put(&mut b, h.profile as u64, 3);
    put(&mut b, h.layers.len() as u64, 4);
    for i in 0..MAX_LAYERS {
        let l = h.layers.get(i).copied().unwrap_or_default();
        put(
            &mut b,
            MODS.iter().position(|&m| m == l.modulation).unwrap_or(0) as u64,
            3,
        );
        put(&mut b, l.rate as u64, 3);
        put(&mut b, (l.rep.max(1) - 1) as u64, 3);
        put(&mut b, l.blocks as u64, 9);
    }
    put(&mut b, u64::from(h.decisions), 32);
    let crc = kris::crc16(&bits_to_bytes(&b));
    put(&mut b, u64::from(crc), 16);
    b
}

pub fn parse_header_bits(bits: &[u8]) -> Option<Header> {
    if bits.len() < HEADER_INFO_BITS {
        return None;
    }
    let body = HEADER_INFO_BITS - 16;
    let mut pos = body;
    if get(bits, &mut pos, 16) != u64::from(kris::crc16(&bits_to_bytes(&bits[..body]))) {
        return None;
    }
    pos = 0;
    if get(bits, &mut pos, 4) != 1 {
        return None;
    }
    let mut o = Header::default();
    for _ in 0..MAX_CALLSIGN {
        let v = get(bits, &mut pos, 6);
        if v != 0 {
            o.callsign.push(code_char(v)?);
        }
    }
    o.width = get(bits, &mut pos, 13) as usize;
    o.height = get(bits, &mut pos, 13) as usize;
    o.levels = get(bits, &mut pos, 3) as usize;
    o.top_plane = get(bits, &mut pos, 4) as i32 - 1;
    o.profile = get(bits, &mut pos, 3) as usize;
    let n = get(bits, &mut pos, 4) as usize;
    if n > MAX_LAYERS || o.width < 1 || o.height < 1 || o.levels < 1 {
        return None;
    }
    for i in 0..MAX_LAYERS {
        let modulation = *MODS.get(get(bits, &mut pos, 3) as usize)?;
        let rate = *RATES.get(get(bits, &mut pos, 3) as usize)?;
        let rep = get(bits, &mut pos, 3) as usize + 1;
        let blocks = get(bits, &mut pos, 9) as usize;
        if i < n {
            if info_bits_per_block(rate) <= BLOCK_CRC_BITS || (rep > 1 && modulation != Mod::Bpsk) {
                return None;
            }
            o.layers.push(LayerSpec {
                modulation,
                rate,
                rep,
                blocks,
            });
        }
    }
    o.decisions = get(bits, &mut pos, 32) as u32;
    Some(o)
}

pub fn scramble(seed: u32, n: usize) -> Vec<u8> {
    let mut g = XorShift64::raw(
        0x9E37_79B9_7F4A_7C15u64.wrapping_mul(u64::from(seed) + 1) ^ 0x4B_4149_5453_4352,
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

pub fn pilot_sign(i: usize) -> f32 {
    let mut z = (i as u64)
        .wrapping_mul(0x9E37_79B9_7F4A_7C15)
        .wrapping_add(0x123_4567);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^= z >> 31;
    if z & 1 != 0 { -1.0 } else { 1.0 }
}

pub fn is_pilot_slot(s: usize) -> bool {
    s % PILOT_PERIOD == PILOT_GROUP
}

pub fn header_symbols(h: &Header) -> Vec<Complex32> {
    let coded = kris::conv_encode(1, &header_info_bits(h), true);
    let mut out = Vec::with_capacity(HEADER_DATA_SYMS);
    for c in 0..HEADER_REPEAT {
        let pn = scramble(0x4000 + c as u32, coded.len());
        let bits: Vec<u8> = coded.iter().zip(&pn).map(|(a, b)| (a ^ b) & 1).collect();
        out.extend(kris::qam_map(&bits, Mod::Bpsk));
    }
    out
}

pub fn slots_for_seconds(seconds: f64) -> usize {
    ((seconds * RATE - 4.0 * SWEEP_SAMPLES as f64 - 2.0 * GUARD_SAMPLES as f64) / SPS as f64)
        .floor()
        .max(0.0) as usize
}

pub fn max_data_symbols(seconds: f64) -> usize {
    slots_for_seconds(seconds) * PILOT_GROUP / PILOT_PERIOD
}

/// The layers of a profile that fill `seconds` of burst.
pub fn plan_layers(profile: usize, seconds: f64) -> Vec<LayerSpec> {
    let Some(p) = PROFILES.get(profile) else {
        return Vec::new();
    };
    let budget = max_data_symbols(seconds).saturating_sub(HEADER_DATA_SYMS);
    let mut used = 0;
    let mut out: Vec<LayerSpec> = Vec::new();
    for s in p.layers.iter().filter(|s| s.share_percent > 0) {
        let mut l = LayerSpec {
            modulation: s.modulation,
            rate: s.rate,
            rep: s.rep,
            blocks: 0,
        };
        let spb = symbols_per_block(&l);
        l.blocks = (budget * s.share_percent / 100 / spb).clamp(1, 511);
        used += l.blocks * spb;
        out.push(l);
    }
    if let Some(l) = out.last_mut() {
        let spb = symbols_per_block(l);
        while l.blocks < 511 && used + spb <= budget {
            l.blocks += 1;
            used += spb;
        }
    }
    out
}

#[derive(Clone, Debug, Default)]
pub struct BurstPlan {
    pub hdr: Header,
    pub stream: Vec<u8>,
}

fn finish_plan(enc: &Encoded, callsign: &str, profile: usize, seconds: f64) -> Option<BurstPlan> {
    let layers = plan_layers(profile, seconds);
    if layers.is_empty() {
        return None;
    }
    let hdr = Header {
        callsign: callsign.chars().take(MAX_CALLSIGN).collect(),
        width: enc.info.w,
        height: enc.info.h,
        levels: enc.info.levels,
        top_plane: enc.info.top_plane,
        profile,
        layers,
        decisions: enc.info.decisions,
    };
    let mut stream = enc.bytes.clone();
    if stream.len() > hdr.stream_bytes() {
        return None;
    }
    stream.resize(hdr.stream_bytes(), 0);
    Some(BurstPlan { hdr, stream })
}

/// Encodes the picture to the byte capacity of the layers.
pub fn plan_burst(img: &Image, callsign: &str, profile: usize, seconds: f64) -> Option<BurstPlan> {
    let cap: usize = plan_layers(profile, seconds)
        .iter()
        .map(|l| l.blocks * payload_bytes_per_block(l.rate))
        .sum();
    if cap == 0 {
        return None;
    }
    finish_plan(
        &codec::encode_image(img, cap, 5),
        callsign,
        profile,
        seconds,
    )
}

pub fn rrc_taps() -> &'static [f32] {
    static T: OnceLock<Vec<f32>> = OnceLock::new();
    T.get_or_init(|| kris::rrc_taps(RRC_BETA, SPS, RRC_SPAN))
}

fn chirp(up: bool) -> Vec<Complex32> {
    let t_len = SWEEP_SAMPLES as f64 / RATE;
    let b = 2.0 * SWEEP_HALF_BAND_HZ;
    let k = b / t_len;
    const TAPER: usize = 1000;
    (0..SWEEP_SAMPLES)
        .map(|n| {
            let t = n as f64 / RATE;
            let ph = PI * k * t * t - PI * b * t;
            let a = if n < TAPER {
                0.5 - 0.5 * (PI * n as f64 / TAPER as f64).cos()
            } else if n >= SWEEP_SAMPLES - TAPER {
                0.5 - 0.5 * (PI * (SWEEP_SAMPLES - 1 - n) as f64 / TAPER as f64).cos()
            } else {
                1.0
            };
            let v = Complex32::new((a * ph.cos()) as f32, (a * ph.sin()) as f32);
            if up { v } else { v.conj() }
        })
        .collect()
}

pub fn sweep_up() -> &'static [Complex32] {
    static S: OnceLock<Vec<Complex32>> = OnceLock::new();
    S.get_or_init(|| chirp(true))
}

pub fn sweep_down() -> &'static [Complex32] {
    static S: OnceLock<Vec<Complex32>> = OnceLock::new();
    S.get_or_init(|| chirp(false))
}

pub fn build_slots(plan: &BurstPlan) -> Vec<Complex32> {
    let h = &plan.hdr;
    let mut data = header_symbols(h);
    data.reserve(h.data_symbols());
    let mut off = 0;
    let mut gb = 0u32;
    for l in &h.layers {
        let k = info_bits_per_block(l.rate);
        let pb = payload_bytes_per_block(l.rate);
        let mut cw = vec![0u8; LDPC_N];
        for _ in 0..l.blocks {
            let pay = plan.stream.get(off..off + pb).unwrap_or(&[]);
            off += pb;
            let mut info = kris::unpack_bits(pay);
            info.resize(pb * 8, 0);
            let crc = kris::crc16(pay);
            for i in 0..16 {
                info.push(((crc >> (15 - i)) & 1) as u8);
            }
            info.resize(k, 0);
            kris::ldpc_encode(LDPC_N, l.rate, &info, &mut cw);
            for c in 0..l.rep {
                let pn = scramble(0x10000 + gb * 8 + c as u32, LDPC_N);
                let bits: Vec<u8> = cw.iter().zip(&pn).map(|(a, b)| (a ^ b) & 1).collect();
                data.extend(kris::qam_map(&bits, l.modulation));
            }
            gb += 1;
        }
    }
    let mut out = Vec::with_capacity(h.slots());
    let mut pi = 0;
    for (i, d) in data.iter().enumerate() {
        out.push(*d);
        if (i + 1) % PILOT_GROUP == 0 {
            out.push(Complex32::new(pilot_sign(pi), 0.0));
            pi += 1;
        }
    }
    out
}

/// The whole burst at 632 ksps.
pub fn build_burst(plan: &BurstPlan) -> Vec<Complex32> {
    let slots = build_slots(plan);
    let mut out = vec![Complex32::new(0.0, 0.0); plan.hdr.burst_samples()];
    let (up, dn) = (sweep_up(), sweep_down());
    let e0 = plan.hdr.end_sweep_offset();
    out[..SWEEP_SAMPLES].copy_from_slice(up);
    out[SWEEP_SAMPLES..2 * SWEEP_SAMPLES].copy_from_slice(dn);
    out[e0..e0 + SWEEP_SAMPLES].copy_from_slice(up);
    out[e0 + SWEEP_SAMPLES..e0 + 2 * SWEEP_SAMPLES].copy_from_slice(dn);
    let scale = (SPS as f32).sqrt();
    let h = rrc_taps();
    let half = (h.len() - 1) / 2;
    for (k, s) in slots.iter().enumerate() {
        let c = 2 * SWEEP_SAMPLES + GUARD_SAMPLES + k * SPS - half;
        for (t, &tap) in h.iter().enumerate() {
            if let Some(o) = out.get_mut(c + t) {
                *o += s * (tap * scale);
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn header_round_trip() {
        let h = Header {
            callsign: "LY1/KA".into(),
            width: 1920,
            height: 1080,
            levels: 5,
            top_plane: 11,
            profile: 2,
            layers: plan_layers(2, 10.0),
            decisions: 123_456_789,
        };
        assert_eq!(h.layers.len(), 8);
        let bits = header_info_bits(&h);
        assert_eq!(bits.len(), HEADER_INFO_BITS);
        assert_eq!(parse_header_bits(&bits), Some(h));
        assert_eq!(header_symbols(&Header::default()).len(), HEADER_DATA_SYMS);
    }
}
