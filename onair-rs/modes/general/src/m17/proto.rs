// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! M17 protocol layers (M17 specification 2.0): callsign base-40, CRC-16 (0x5935), Golay (24,12) for the LICH, the K=5 convolutional
//! code with its three puncture patterns, the QPP interleaver, the randomizer, the LSF / stream / packet / BERT frames, the META
//! field (text blocks, GNSS, extended callsigns) and the 4FSK symbol map.

use std::sync::OnceLock;

pub const SYNC_LSF: u16 = 0x55F7;
pub const SYNC_STREAM: u16 = 0xFF5D;
pub const SYNC_PACKET: u16 = 0x75FF;
pub const SYNC_BERT: u16 = 0xDF55;
pub const SYNC_EOT: u16 = 0x555D;
pub const BROADCAST: u64 = 0xFFFF_FFFF_FFFF;

const RAND: [u8; 46] = [
    0xD6, 0xB5, 0xE2, 0x30, 0x82, 0xFF, 0x84, 0x62, 0xBA, 0x4E, 0x96, 0x90, 0xD8, 0x98, 0xDD, 0x5D,
    0x0C, 0xC8, 0x52, 0x43, 0x91, 0x1D, 0xF8, 0x6E, 0x68, 0x2F, 0x35, 0xDA, 0x14, 0xEA, 0xCD, 0x76,
    0x19, 0x8D, 0xD5, 0x80, 0xD1, 0x33, 0x87, 0x13, 0x57, 0x18, 0x2D, 0x29, 0x78, 0xC3,
];
fn rand_bit(k: usize) -> u8 {
    (RAND[k >> 3] >> (7 - (k & 7))) & 1
}
fn qpp(x: usize) -> usize {
    (45 * x + 92 * x * x) % 368
}

/// The rows of P in the Golay generator matrix, for data bit 0 (LSB) .. 11 (MSB).
const GOLAY_P: [u16; 12] = [
    0x8EB, 0x93E, 0xA97, 0xDC6, 0x367, 0x6CD, 0xD99, 0x3DA, 0x7B4, 0xF68, 0x63B, 0xC75,
];
fn golay_parity(d: u16) -> u16 {
    (0..12)
        .filter(|i| (d >> i) & 1 != 0)
        .fold(0, |p, i| p ^ GOLAY_P[i])
}

struct GolayTable {
    pat: Vec<u32>,
    w: Vec<u8>,
}
fn golay_table() -> &'static GolayTable {
    static T: OnceLock<GolayTable> = OnceLock::new();
    T.get_or_init(|| {
        let mut t = GolayTable {
            pat: vec![u32::MAX; 4096],
            w: vec![99; 4096],
        };
        let syn = |e: u32| (golay_parity((e >> 12) as u16) ^ (e & 0xFFF) as u16) as usize;
        let mut put = |e: u32, wt: u8| {
            let s = syn(e);
            if wt < t.w[s] {
                t.w[s] = wt;
                t.pat[s] = e;
            }
        };
        put(0, 0);
        for a in 0..24 {
            put(1 << a, 1);
            for b in a + 1..24 {
                put((1 << a) | (1 << b), 2);
                for c in b + 1..24 {
                    put((1 << a) | (1 << b) | (1 << c), 3);
                }
            }
        }
        t
    })
}

pub fn golay_encode(d: u16) -> u32 {
    let d = d & 0xFFF;
    (u32::from(d) << 12) | u32::from(golay_parity(d))
}

/// Corrects up to 3 errors: (data, errors); None when the word is beyond.
pub fn golay_decode(cw: u32) -> Option<(u16, u32)> {
    let cw = cw & 0xFF_FFFF;
    let s = (golay_parity((cw >> 12) as u16) ^ (cw & 0xFFF) as u16) as usize;
    let t = golay_table();
    if t.pat[s] == u32::MAX {
        return None;
    }
    Some((((cw ^ t.pat[s]) >> 12) as u16, u32::from(t.w[s])))
}

/// CRC-16 of M17: polynomial 0x5935, start 0xFFFF, MSB first, no final XOR (a frame with its CRC gives 0).
pub fn crc16(d: &[u8]) -> u16 {
    let mut c: u16 = 0xFFFF;
    for &b in d {
        c ^= u16::from(b) << 8;
        for _ in 0..8 {
            c = if c & 0x8000 != 0 {
                (c << 1) ^ 0x5935
            } else {
                c << 1
            };
        }
    }
    c
}

pub fn encode_callsign(cs: &str) -> u64 {
    if cs == "@ALL" {
        return BROADCAST;
    }
    let b = cs.as_bytes();
    let n = b.len().min(9);
    let mut v = 0u64;
    for k in (0..n).rev() {
        let c = b[k];
        let x = match c {
            b'A'..=b'Z' => c - b'A' + 1,
            b'a'..=b'z' => c - b'a' + 1,
            b'0'..=b'9' => c - b'0' + 27,
            b'-' => 37,
            b'/' => 38,
            b'.' => 39,
            _ => 0,
        };
        v = v * 40 + u64::from(x);
    }
    v
}

pub fn decode_callsign(mut v: u64) -> String {
    if v == BROADCAST {
        return "@ALL".into();
    }
    if v == 0 {
        return String::new();
    }
    if v >= 0xEE6B_2800_0000 {
        return format!("#{v:012X}");
    }
    const CS: &[u8; 40] = b" ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-/.";
    let mut s = String::new();
    while v != 0 {
        s.push(CS[(v % 40) as usize] as char);
        v /= 40;
    }
    s.trim_end().to_owned()
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Lsf {
    pub dst: u64,
    pub src: u64,
    pub typ: u16,
    pub meta: [u8; 14],
}

pub fn lsf_pack(l: &Lsf) -> [u8; 30] {
    let mut o = [0u8; 30];
    for i in 0..6 {
        o[i] = (l.dst >> (40 - 8 * i)) as u8;
        o[6 + i] = (l.src >> (40 - 8 * i)) as u8;
    }
    o[12] = (l.typ >> 8) as u8;
    o[13] = l.typ as u8;
    o[14..28].copy_from_slice(&l.meta);
    let c = crc16(&o[..28]);
    o[28] = (c >> 8) as u8;
    o[29] = c as u8;
    o
}

/// The fields, and whether the CRC holds.
pub fn lsf_unpack(i: &[u8; 30]) -> (Lsf, bool) {
    let mut l = Lsf::default();
    for k in 0..6 {
        l.dst = (l.dst << 8) | u64::from(i[k]);
        l.src = (l.src << 8) | u64::from(i[6 + k]);
    }
    l.typ = (u16::from(i[12]) << 8) | u16::from(i[13]);
    l.meta.copy_from_slice(&i[14..28]);
    (l, crc16(i) == 0)
}

pub fn make_type(stream: bool, data: u16, enc: u16, sub: u16, can: u16) -> u16 {
    u16::from(stream) | (data & 3) << 1 | (enc & 3) << 3 | (sub & 3) << 5 | (can & 15) << 7
}
pub fn type_stream(t: u16) -> bool {
    t & 1 != 0
}
/// 1 data, 2 voice (Codec 2 3200), 3 voice + data (Codec 2 1600).
pub fn type_data(t: u16) -> u16 {
    (t >> 1) & 3
}
/// 0 none, 1 scrambler, 2 AES, 3 other.
pub fn type_enc(t: u16) -> u16 {
    (t >> 3) & 3
}
/// Without encryption: the META contents, 0 text, 1 GNSS, 2 extended callsign.
pub fn type_enc_sub(t: u16) -> u16 {
    (t >> 5) & 3
}
pub fn type_can(t: u16) -> u16 {
    (t >> 7) & 15
}

pub fn type_text(t: u16) -> &'static str {
    if !type_stream(t) {
        return "packet";
    }
    match type_data(t) {
        1 => "data",
        2 => "voice 3200",
        3 => "voice + data 1600",
        _ => "reserved",
    }
}

pub fn enc_text(t: u16) -> String {
    if !type_stream(t) {
        return String::new();
    }
    let (e, s) = (type_enc(t), type_enc_sub(t));
    match e {
        1 if s == 3 => "scrambler".into(),
        1 => format!("scrambler {}-bit", 8 * (s + 1)),
        2 if s == 3 => "AES".into(),
        2 => format!("AES-{}", 128 + 64 * s),
        3 => "other".into(),
        _ => String::new(),
    }
}

pub fn station_text(st: u8) -> &'static str {
    match st {
        0 => "fixed",
        1 => "mobile",
        2 => "handheld",
        _ => "other",
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Gnss {
    pub source: u8,
    pub station: u8,
    pub pos_valid: bool,
    pub alt_valid: bool,
    pub vel_valid: bool,
    pub radius: u8,
    pub bearing: u16,
    pub lat: f64,
    pub lon: f64,
    pub alt_m: f64,
    pub speed_kmh: f64,
}

pub fn gnss_pack(g: &Gnss) -> [u8; 14] {
    let mut m = [0u8; 14];
    m[0] = (g.source & 15) << 4 | (g.station & 15);
    let val = (if g.pos_valid { 8 } else { 0 })
        | (if g.alt_valid { 4 } else { 0 })
        | (if g.vel_valid { 2 } else { 0 });
    let br = g.bearing.min(359);
    m[1] = (val << 4) | ((g.radius & 7) << 1) | (br >> 8) as u8;
    m[2] = br as u8;
    let s24 = |v: f64| {
        ((v * 8_388_607.0).round().clamp(-8_388_607.0, 8_388_607.0) as i32 as u32) & 0xFF_FFFF
    };
    let la = s24(g.lat / 90.0);
    let lo = s24(g.lon / 180.0);
    m[3] = (la >> 16) as u8;
    m[4] = (la >> 8) as u8;
    m[5] = la as u8;
    m[6] = (lo >> 16) as u8;
    m[7] = (lo >> 8) as u8;
    m[8] = lo as u8;
    let alt = ((g.alt_m + 500.0) * 2.0).round().clamp(0.0, 65535.0) as u32;
    m[9] = (alt >> 8) as u8;
    m[10] = alt as u8;
    let sp = (g.speed_kmh * 2.0).round().clamp(0.0, 4095.0) as u32;
    m[11] = (sp >> 4) as u8;
    m[12] = ((sp & 15) << 4) as u8;
    m
}

pub fn gnss_unpack(m: &[u8; 14]) -> Gnss {
    let s24 = |p: &[u8]| {
        let x = (i32::from(p[0]) << 16) | (i32::from(p[1]) << 8) | i32::from(p[2]);
        if x & 0x80_0000 != 0 {
            x - 0x100_0000
        } else {
            x
        }
    };
    Gnss {
        source: m[0] >> 4,
        station: m[0] & 15,
        pos_valid: m[1] & 0x80 != 0,
        alt_valid: m[1] & 0x40 != 0,
        vel_valid: m[1] & 0x20 != 0,
        radius: (m[1] >> 1) & 7,
        bearing: (u16::from(m[1] & 1) << 8) | u16::from(m[2]),
        lat: f64::from(s24(&m[3..6])) * 90.0 / 8_388_607.0,
        lon: f64::from(s24(&m[6..9])) * 180.0 / 8_388_607.0,
        alt_m: f64::from((u32::from(m[9]) << 8) | u32::from(m[10])) * 0.5 - 500.0,
        speed_kmh: f64::from((u32::from(m[11]) << 4) | u32::from(m[12] >> 4)) * 0.5,
    }
}

pub fn text_block_count(msg: &str) -> usize {
    msg.len().div_ceil(13).clamp(1, 4)
}

pub fn text_block_pack(msg: &str, block: usize, m: &mut [u8; 14]) {
    let n = text_block_count(msg);
    m[0] = (((1u8 << n) - 1) << 4) | (1 << (block & 3));
    let b = msg.as_bytes();
    for i in 0..13 {
        let k = block * 13 + i;
        m[1 + i] = b.get(k).copied().unwrap_or(b' ');
    }
}

mod coding;
pub use coding::*;

#[cfg(test)]
mod tests;
