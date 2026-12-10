// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The burst header and its bit layout.

use super::*;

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

pub(super) fn put(b: &mut Vec<u8>, v: u64, n: usize) {
    for i in (0..n).rev() {
        b.push(((v >> i) & 1) as u8);
    }
}

pub(super) fn get(b: &[u8], pos: &mut usize, n: usize) -> u64 {
    let mut v = 0u64;
    for _ in 0..n {
        v = (v << 1) | u64::from(b.get(*pos).copied().unwrap_or(0) & 1);
        *pos += 1;
    }
    v
}

pub(super) fn char_code(c: char) -> u64 {
    let c = c.to_ascii_uppercase();
    match c {
        'A'..='Z' => 1 + (c as u64 - 'A' as u64),
        '0'..='9' => 27 + (c as u64 - '0' as u64),
        '-' => 38,
        '.' => 39,
        _ => 37,
    }
}

pub(super) fn code_char(v: u64) -> Option<char> {
    match v {
        1..=26 => Some((b'A' + (v - 1) as u8) as char),
        27..=36 => Some((b'0' + (v - 27) as u8) as char),
        37 => Some('/'),
        38 => Some('-'),
        39 => Some('.'),
        _ => None,
    }
}

pub(super) const MODS: [Mod; 6] = [
    Mod::Bpsk,
    Mod::Qpsk,
    Mod::Qam16,
    Mod::Qam64,
    Mod::Qam256,
    Mod::Qam1024,
];
pub(super) const RATES: [Rate; 7] = [
    Rate::R1_4,
    Rate::R1_3,
    Rate::R1_2,
    Rate::R2_3,
    Rate::R3_4,
    Rate::R5_6,
    Rate::R9_10,
];

pub(super) fn bits_to_bytes(b: &[u8]) -> Vec<u8> {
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
