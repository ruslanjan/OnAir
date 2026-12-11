// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! KAFT physical layer, ported from `core/src/kaft/kaft_frame.cpp` (spec KAFT-SPEC-v0.1): widths 1 MHz / 500 kHz / 200 kHz, ten profiles from
//! BPSK 1/4 to 1024-QAM 9/10, LDPC n = 7680 blocks with a CRC-32 and a scrambler, a 512-symbol Zadoff-Chu preamble (guard + two repeats; the root
//! identifies the width), a 256-symbol BPSK header (K = 7 rate 1/2, CRC-16), one pilot in front of every 31 data symbols, RRC 0.25 at 4 samples per
//! symbol.

use crate::kris::{self, Mod, Rate, XorShift64};
use num_complex::Complex32;
use std::sync::OnceLock;

pub const SPS: usize = 4;
pub const BLOCK_BITS: usize = 7680;
pub const CRC_BITS: usize = 32;
pub const BLOCK_HDR_BYTES: usize = 6;
pub const PRE_SYMS: usize = 512;
pub const ZC_LEN: usize = 251;
pub const ZC_GUARD: usize = 10;
pub const HDR_SYMS: usize = 256;
pub const HDR_INFO_BITS: usize = 122;
pub const PILOT_PERIOD: usize = 32;
pub const FRAMES_PER_BURST: usize = 16;
pub const CTRL_PROFILE: usize = 1;
pub const CTRL_MAX_BLOCKS: usize = 5;
pub const RRC_SPAN: usize = 20;
pub const RRC_BETA: f32 = 0.25;

#[derive(Clone, Copy, Debug)]
pub struct WidthInfo {
    pub name: &'static str,
    pub sym_rate: f64,
    pub zc_root: i64,
    pub frame_symbols: usize,
}

pub const WIDTHS: [WidthInfo; 3] = [
    WidthInfo {
        name: "1 MHz",
        sym_rate: 800_000.0,
        zc_root: 13,
        frame_symbols: 32_000,
    },
    WidthInfo {
        name: "500 kHz",
        sym_rate: 400_000.0,
        zc_root: 11,
        frame_symbols: 32_000,
    },
    WidthInfo {
        name: "200 kHz",
        sym_rate: 160_000.0,
        zc_root: 7,
        frame_symbols: 16_000,
    },
];

#[derive(Clone, Copy, Debug)]
pub struct ProfileInfo {
    pub name: &'static str,
    pub modulation: Mod,
    pub rate: Rate,
    pub req_esn0_db: f64,
}

pub const PROFILES: [ProfileInfo; 10] = [
    ProfileInfo {
        name: "P0 BPSK 1/4",
        modulation: Mod::Bpsk,
        rate: Rate::R1_4,
        req_esn0_db: -0.75,
    },
    ProfileInfo {
        name: "P1 QPSK 1/4",
        modulation: Mod::Qpsk,
        rate: Rate::R1_4,
        req_esn0_db: 2.25,
    },
    ProfileInfo {
        name: "P2 QPSK 1/2",
        modulation: Mod::Qpsk,
        rate: Rate::R1_2,
        req_esn0_db: 1.5,
    },
    ProfileInfo {
        name: "P3 QPSK 3/4",
        modulation: Mod::Qpsk,
        rate: Rate::R3_4,
        req_esn0_db: 4.1,
    },
    ProfileInfo {
        name: "P4 16-QAM 3/4",
        modulation: Mod::Qam16,
        rate: Rate::R3_4,
        req_esn0_db: 10.0,
    },
    ProfileInfo {
        name: "P5 64-QAM 3/4",
        modulation: Mod::Qam64,
        rate: Rate::R3_4,
        req_esn0_db: 14.9,
    },
    ProfileInfo {
        name: "P6 256-QAM 3/4",
        modulation: Mod::Qam256,
        rate: Rate::R3_4,
        req_esn0_db: 19.8,
    },
    ProfileInfo {
        name: "P7 256-QAM 5/6",
        modulation: Mod::Qam256,
        rate: Rate::R5_6,
        req_esn0_db: 21.8,
    },
    ProfileInfo {
        name: "P8 1024-QAM 5/6",
        modulation: Mod::Qam1024,
        rate: Rate::R5_6,
        req_esn0_db: 26.9,
    },
    ProfileInfo {
        name: "P9 1024-QAM 9/10",
        modulation: Mod::Qam1024,
        rate: Rate::R9_10,
        req_esn0_db: 28.9,
    },
];

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum FrameType {
    #[default]
    Data = 0,
    Ctrl = 1,
    Ack = 2,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct FrameHeader {
    pub width: usize,
    pub profile: usize,
    pub kind: FrameType,
    pub session: u16,
    pub frame_no: u16,
    pub n_blocks: usize,
    pub frame_in_burst: usize,
    pub last_in_burst: bool,
    pub callsign: String,
}

// ---- block accounting ----
pub fn bits_per_symbol(p: usize) -> usize {
    PROFILES[p.min(9)].modulation.bits()
}
pub fn block_info_bits(p: usize) -> usize {
    kris::ldpc_k(BLOCK_BITS, PROFILES[p.min(9)].rate).unwrap_or(0)
}
pub fn payload_bytes(p: usize) -> usize {
    (block_info_bits(p) - CRC_BITS) / 8
}
pub fn data_bytes_per_block(p: usize) -> usize {
    payload_bytes(p) - BLOCK_HDR_BYTES
}
pub fn symbols_per_block(p: usize) -> usize {
    BLOCK_BITS / bits_per_symbol(p)
}
pub fn payload_symbols(p: usize, nb: usize) -> usize {
    let d = nb * symbols_per_block(p);
    d + (d + PILOT_PERIOD - 2) / (PILOT_PERIOD - 1)
}
pub fn frame_symbol_count(p: usize, nb: usize) -> usize {
    PRE_SYMS + HDR_SYMS + payload_symbols(p, nb)
}
pub fn max_blocks_per_frame(p: usize, w: usize) -> usize {
    let budget = WIDTHS[w.min(2)].frame_symbols;
    let mut nb = 1;
    while frame_symbol_count(p, nb + 1) <= budget {
        nb += 1;
    }
    nb
}

// ---- block coding ----
fn scramble(bits: &mut [u8], frame_no: u16, idx: usize) {
    let mut s = 0x4B41_4654_0000_0000u64
        ^ (u64::from(frame_no) << 24)
        ^ ((idx as u64 & 0xFFFF_FFFF) << 8)
        ^ 0x9E37_79B9_7F4A_7C15;
    s = s.wrapping_mul(0xD6E8_FEB8_6659_FD93);
    if s == 0 {
        s = 1;
    }
    let mut g = XorShift64::raw(s);
    for _ in 0..4 {
        g.next();
    }
    let mut w = 0u64;
    for (i, b) in bits.iter_mut().enumerate() {
        if i & 63 == 0 {
            w = g.next();
        }
        *b ^= ((w >> (i & 63)) & 1) as u8;
    }
}

pub fn encode_block(p: usize, frame_no: u16, idx: usize, payload: &[u8]) -> Vec<u8> {
    let k = block_info_bits(p);
    let pb = payload_bytes(p);
    let mut bytes = vec![0u8; pb + 4];
    let n = payload.len().min(pb);
    bytes[..n].copy_from_slice(&payload[..n]);
    let crc = kris::crc32(&bytes[..pb]);
    bytes[pb..].copy_from_slice(&crc.to_le_bytes());
    let mut info = kris::unpack_bits(&bytes);
    info.resize(k, 0);
    scramble(&mut info, frame_no, idx);
    let mut cw = vec![0u8; BLOCK_BITS];
    kris::ldpc_encode(BLOCK_BITS, PROFILES[p].rate, &info, &mut cw);
    cw
}

pub fn decode_block(p: usize, frame_no: u16, idx: usize, llr: &[f32]) -> Option<Vec<u8>> {
    let k = block_info_bits(p);
    let pb = payload_bytes(p);
    let mut info = vec![0u8; k];
    kris::ldpc_decode(BLOCK_BITS, PROFILES[p].rate, llr, &mut info, 50);
    scramble(&mut info, frame_no, idx);
    let bytes = kris::pack_bits(&info);
    if bytes.len() < pb + 4 {
        return None;
    }
    let got = u32::from_le_bytes([bytes[pb], bytes[pb + 1], bytes[pb + 2], bytes[pb + 3]]);
    (kris::crc32(&bytes[..pb]) == got).then(|| bytes[..pb].to_vec())
}

pub fn pack_data_block(offset: u32, data: &[u8]) -> Vec<u8> {
    let mut b = Vec::with_capacity(BLOCK_HDR_BYTES + data.len());
    b.extend_from_slice(&offset.to_le_bytes());
    b.extend_from_slice(&(data.len() as u16).to_le_bytes());
    b.extend_from_slice(data);
    b
}

pub fn unpack_data_block(p: &[u8]) -> Option<(u32, &[u8])> {
    if p.len() < BLOCK_HDR_BYTES {
        return None;
    }
    let off = u32::from_le_bytes([p[0], p[1], p[2], p[3]]);
    let len = usize::from(u16::from_le_bytes([p[4], p[5]]));
    if len > p.len() - BLOCK_HDR_BYTES {
        return None;
    }
    Some((off, &p[BLOCK_HDR_BYTES..BLOCK_HDR_BYTES + len]))
}

// ---- header ----
const CALL_CHARS: &[u8] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ/-.";

fn put(b: &mut Vec<u8>, v: u32, n: u32) {
    for i in (0..n).rev() {
        b.push(((v >> i) & 1) as u8);
    }
}

fn get(b: &[u8], pos: &mut usize, n: usize) -> u32 {
    let mut r = 0u32;
    for i in 0..n {
        r = (r << 1) | u32::from(b.get(*pos + i).copied().unwrap_or(0) & 1);
    }
    *pos += n;
    r
}

pub fn callsign_bits(cs: &str) -> Vec<u8> {
    let mut bits = Vec::with_capacity(36);
    let b = cs.as_bytes();
    let dash = CALL_CHARS.iter().position(|&c| c == b'-').unwrap_or(37) as u32 + 1;
    for i in 0..6 {
        let code = match b.get(i) {
            None => 0,
            Some(&c) => CALL_CHARS
                .iter()
                .position(|&x| x == c.to_ascii_uppercase())
                .map_or(dash, |p| p as u32 + 1),
        };
        put(&mut bits, code, 6);
    }
    bits
}

pub fn callsign_from_bits(bits: &[u8]) -> String {
    let mut s = String::new();
    let mut pos = 0;
    for _ in 0..6 {
        let code = get(bits, &mut pos, 6) as usize;
        if code == 0 {
            break;
        }
        if let Some(&c) = CALL_CHARS.get(code - 1) {
            s.push(c as char);
        }
    }
    s
}

pub fn encode_header_bits(h: &FrameHeader) -> Vec<u8> {
    let mut b = Vec::with_capacity(HDR_INFO_BITS);
    put(&mut b, h.width as u32, 2);
    put(&mut b, h.profile as u32, 4);
    put(&mut b, h.kind as u32, 2);
    put(&mut b, u32::from(h.session), 16);
    put(&mut b, u32::from(h.frame_no), 16);
    put(&mut b, h.n_blocks as u32 & 0xFF, 8);
    put(&mut b, h.frame_in_burst as u32 & 15, 4);
    put(&mut b, u32::from(h.last_in_burst), 1);
    b.extend(callsign_bits(&h.callsign));
    let c = kris::crc16(&kris::pack_bits(&b));
    put(&mut b, u32::from(c), 16);
    b.resize(HDR_INFO_BITS, 0);
    b
}

pub fn decode_header_bits(bits: &[u8]) -> Option<FrameHeader> {
    const BODY: usize = 89;
    if bits.len() < BODY + 16 {
        return None;
    }
    let mut pos = BODY;
    if get(bits, &mut pos, 16) != u32::from(kris::crc16(&kris::pack_bits(&bits[..BODY]))) {
        return None;
    }
    pos = 0;
    let width = get(bits, &mut pos, 2) as usize;
    let profile = get(bits, &mut pos, 4) as usize;
    let kind = match get(bits, &mut pos, 2) {
        0 => FrameType::Data,
        1 => FrameType::Ctrl,
        2 => FrameType::Ack,
        _ => return None,
    };
    if width > 2 || profile >= PROFILES.len() {
        return None;
    }
    let session = get(bits, &mut pos, 16) as u16;
    let frame_no = get(bits, &mut pos, 16) as u16;
    let n_blocks = get(bits, &mut pos, 8) as usize;
    let frame_in_burst = get(bits, &mut pos, 4) as usize;
    let last_in_burst = get(bits, &mut pos, 1) != 0;
    let callsign = callsign_from_bits(&bits[pos..]);
    Some(FrameHeader {
        width,
        profile,
        kind,
        session,
        frame_no,
        n_blocks,
        frame_in_burst,
        last_in_burst,
        callsign,
    })
}

pub fn header_symbols(h: &FrameHeader) -> Vec<Complex32> {
    let mut coded = kris::conv_encode(0, &encode_header_bits(h), true);
    coded.resize(HDR_SYMS, 0);
    kris::qam_map(&coded, Mod::Bpsk)
}

pub fn preamble(w: usize) -> &'static [Complex32] {
    static T: OnceLock<[Vec<Complex32>; 3]> = OnceLock::new();
    let t = T.get_or_init(|| {
        std::array::from_fn(|i| {
            let zc = kris::zadoff_chu(WIDTHS[i].zc_root, ZC_LEN);
            let mut p = zc[ZC_LEN - ZC_GUARD..].to_vec();
            p.extend_from_slice(&zc);
            p.extend_from_slice(&zc);
            p
        })
    });
    &t[w.min(2)]
}

pub fn pilots(n: usize) -> Vec<Complex32> {
    let mut g = XorShift64::raw(0xA5C3_961F_2B4D_7E81);
    let mut w = 0u64;
    (0..n)
        .map(|i| {
            if i & 63 == 0 {
                w = g.next();
            }
            Complex32::new(if (w >> (i & 63)) & 1 == 1 { -1.0 } else { 1.0 }, 0.0)
        })
        .collect()
}

/// Transmit / matched filter taps, sum of squares = SPS.
pub fn rrc_filter() -> &'static [f32] {
    static H: OnceLock<Vec<f32>> = OnceLock::new();
    H.get_or_init(|| {
        let mut t = kris::rrc_taps(RRC_BETA, SPS, RRC_SPAN);
        let e: f64 = t.iter().map(|&v| f64::from(v) * f64::from(v)).sum();
        let s = if e > 0.0 {
            (SPS as f64 / e).sqrt() as f32
        } else {
            1.0
        };
        for v in t.iter_mut() {
            *v *= s;
        }
        t
    })
}

pub fn rrc_shape(sym: &[Complex32]) -> Vec<Complex32> {
    let h = rrc_filter();
    let mut out = vec![Complex32::new(0.0, 0.0); sym.len() * SPS + h.len() - 1];
    for (i, s) in sym.iter().enumerate() {
        for (k, &t) in h.iter().enumerate() {
            out[i * SPS + k] += s * t;
        }
    }
    out
}

#[derive(Clone, Debug, Default)]
pub struct FrameSpec {
    pub header: FrameHeader,
    pub blocks: Vec<Vec<u8>>,
}

pub fn frame_symbols(f: &FrameSpec) -> Vec<Complex32> {
    let nb = f.blocks.len();
    let p = f.header.profile;
    if p >= PROFILES.len() || !(1..=255).contains(&nb) || f.header.width > 2 {
        return Vec::new();
    }
    let limit = if f.header.kind == FrameType::Data {
        max_blocks_per_frame(p, f.header.width)
    } else {
        CTRL_MAX_BLOCKS
    };
    if nb > limit {
        return Vec::new();
    }
    let mut h = f.header.clone();
    h.n_blocks = nb;
    let mut data = Vec::with_capacity(nb * symbols_per_block(p));
    for (b, pl) in f.blocks.iter().enumerate() {
        data.extend(kris::qam_map(
            &encode_block(p, h.frame_no, b, pl),
            PROFILES[p].modulation,
        ));
    }
    let mut out = Vec::with_capacity(frame_symbol_count(p, nb));
    out.extend_from_slice(preamble(h.width));
    out.extend(header_symbols(&h));
    let groups = (data.len() + PILOT_PERIOD - 2) / (PILOT_PERIOD - 1);
    let pil = pilots(groups);
    for (g, chunk) in data.chunks(PILOT_PERIOD - 1).enumerate() {
        out.push(pil[g]);
        out.extend_from_slice(chunk);
    }
    out
}

/// Frames back to back, shaped as one symbol stream at 4 samples per symbol.
pub fn build_burst(frames: &[FrameSpec]) -> Vec<Complex32> {
    let all: Vec<Complex32> = frames.iter().flat_map(frame_symbols).collect();
    if all.is_empty() {
        Vec::new()
    } else {
        rrc_shape(&all)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn header_and_blocks() {
        let h = FrameHeader {
            width: 2,
            profile: 7,
            kind: FrameType::Ctrl,
            session: 4242,
            frame_no: 0x1234,
            n_blocks: 3,
            frame_in_burst: 5,
            last_in_burst: true,
            callsign: "ONAIR".into(),
        };
        assert_eq!(decode_header_bits(&encode_header_bits(&h)), Some(h));
        for p in 0..10 {
            assert!(block_info_bits(p) > 0, "P{p}");
            let data: Vec<u8> = (0..payload_bytes(p)).map(|i| i as u8).collect();
            let cw = encode_block(p, 77, 2, &data);
            let llr: Vec<f32> = cw
                .iter()
                .map(|&b| if b == 1 { -4.0 } else { 4.0 })
                .collect();
            assert_eq!(decode_block(p, 77, 2, &llr), Some(data), "P{p}");
        }
        assert_eq!(max_blocks_per_frame(2, 2), 3);
    }
}
