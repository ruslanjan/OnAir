// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright 2011-2016 Philip Heron <phil@sanslogic.co.uk>
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// SSDV - Slow Scan Digital Video. Translation to Rust of third_party/ssdv/ssdv.c (fsphil/ssdv, GPL-3.0-or-later,
// credited in THIRD_PARTY.md): the packet check (CRC-32 and the Reed-Solomon code), the encoder (a baseline JPEG to
// 256-byte packets, re-coded with the standard tables) and the decoder (packets back to a JPEG, missing MCUs filled).
//
// Changes against the C: every table read and write is bounds checked, the MCU count is 32 bits (the C's 16-bit
// count wrapped for big pictures), a Huffman symbol that asks for more than 16 integer bits is an error (the C kept
// reading bits into a 32-bit word that overflowed), the output buffer is a Vec, the diagnostics are left out.

use super::rs8;

pub const PKT_SIZE: usize = 0x100;
const HEADER: usize = 0x0F;
const CRC_LEN: usize = 0x04;
const RS_LEN: usize = 0x20;
const TBL_LEN: usize = 546;
const HBUFF_LEN: usize = 16;
const MAX_CALLSIGN: usize = 6;
pub const TYPE_NORMAL: u8 = 0;
pub const TYPE_NOFEC: u8 = 1;

const J_TEM: u16 = 0xFF01;
const J_SOF0: u16 = 0xFFC0;
const J_SOF2: u16 = 0xFFC2;
const J_DHT: u16 = 0xFFC4;
const J_RST0: u16 = 0xFFD0;
const J_RST7: u16 = 0xFFD7;
const J_SOI: u16 = 0xFFD8;
const J_EOI: u16 = 0xFFD9;
const J_SOS: u16 = 0xFFDA;
const J_DQT: u16 = 0xFFDB;
const J_DRI: u16 = 0xFFDD;
const J_APP0: u16 = 0xFFE0;
const J_COM: u16 = 0xFFFE;

const APP0: [u8; 14] = [
    0x4A, 0x46, 0x49, 0x46, 0x00, 0x01, 0x01, 0x01, 0x00, 0x48, 0x00, 0x48, 0x00, 0x00,
];
const SOS: [u8; 10] = [0x03, 0x01, 0x00, 0x02, 0x11, 0x03, 0x11, 0x00, 0x3F, 0x00];
const DQT_SCALES: [u32; 8] = [5000, 357, 172, 116, 100, 58, 28, 0];

const STD_DQT0: [u8; 65] = [
    0x00, 0x10, 0x0C, 0x0C, 0x0E, 0x0C, 0x0A, 0x10, 0x0E, 0x0E, 0x0E, 0x12, 0x12, 0x10, 0x14, 0x18,
    0x28, 0x1A, 0x18, 0x16, 0x16, 0x18, 0x32, 0x24, 0x26, 0x1E, 0x28, 0x3A, 0x34, 0x3E, 0x3C, 0x3A,
    0x34, 0x38, 0x38, 0x40, 0x48, 0x5C, 0x4E, 0x40, 0x44, 0x58, 0x46, 0x38, 0x38, 0x50, 0x6E, 0x52,
    0x58, 0x60, 0x62, 0x68, 0x68, 0x68, 0x3E, 0x4E, 0x72, 0x7A, 0x70, 0x64, 0x78, 0x5C, 0x66, 0x68,
    0x64,
];
const STD_DQT1: [u8; 65] = {
    let mut t = [0x64u8; 65];
    let head = [
        0x01, 0x12, 0x12, 0x12, 0x16, 0x16, 0x16, 0x30, 0x1A, 0x1A, 0x30, 0x64, 0x42, 0x38, 0x42,
    ];
    let mut i = 0;
    while i < head.len() {
        t[i] = head[i];
        i += 1;
    }
    t
};
const STD_DHT00: [u8; 29] = [
    0x00, 0x00, 0x01, 0x05, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B,
];
const STD_DHT01: [u8; 29] = [
    0x01, 0x00, 0x03, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B,
];
const STD_DHT10: [u8; 179] = [
    0x10, 0x00, 0x02, 0x01, 0x03, 0x03, 0x02, 0x04, 0x03, 0x05, 0x05, 0x04, 0x04, 0x00, 0x00, 0x01,
    0x7D, 0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61,
    0x07, 0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xA1, 0x08, 0x23, 0x42, 0xB1, 0xC1, 0x15, 0x52, 0xD1,
    0xF0, 0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0A, 0x16, 0x17, 0x18, 0x19, 0x1A, 0x25, 0x26, 0x27,
    0x28, 0x29, 0x2A, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3A, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
    0x49, 0x4A, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5A, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68,
    0x69, 0x6A, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7A, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88,
    0x89, 0x8A, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9A, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6,
    0xA7, 0xA8, 0xA9, 0xAA, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6, 0xB7, 0xB8, 0xB9, 0xBA, 0xC2, 0xC3, 0xC4,
    0xC5, 0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xD2, 0xD3, 0xD4, 0xD5, 0xD6, 0xD7, 0xD8, 0xD9, 0xDA, 0xE1,
    0xE2, 0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xE8, 0xE9, 0xEA, 0xF1, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7,
    0xF8, 0xF9, 0xFA,
];
const STD_DHT11: [u8; 179] = [
    0x11, 0x00, 0x02, 0x01, 0x02, 0x04, 0x04, 0x03, 0x04, 0x07, 0x05, 0x04, 0x04, 0x00, 0x01, 0x02,
    0x77, 0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61,
    0x71, 0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xA1, 0xB1, 0xC1, 0x09, 0x23, 0x33, 0x52,
    0xF0, 0x15, 0x62, 0x72, 0xD1, 0x0A, 0x16, 0x24, 0x34, 0xE1, 0x25, 0xF1, 0x17, 0x18, 0x19, 0x1A,
    0x26, 0x27, 0x28, 0x29, 0x2A, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3A, 0x43, 0x44, 0x45, 0x46, 0x47,
    0x48, 0x49, 0x4A, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5A, 0x63, 0x64, 0x65, 0x66, 0x67,
    0x68, 0x69, 0x6A, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7A, 0x82, 0x83, 0x84, 0x85, 0x86,
    0x87, 0x88, 0x89, 0x8A, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9A, 0xA2, 0xA3, 0xA4,
    0xA5, 0xA6, 0xA7, 0xA8, 0xA9, 0xAA, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6, 0xB7, 0xB8, 0xB9, 0xBA, 0xC2,
    0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xD2, 0xD3, 0xD4, 0xD5, 0xD6, 0xD7, 0xD8, 0xD9,
    0xDA, 0xE2, 0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xE8, 0xE9, 0xEA, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7,
    0xF8, 0xF9, 0xFA,
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum R {
    Ok,
    FeedMe,
    BufferFull,
    Eoi,
    Error,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum St {
    Marker,
    MarkerLen,
    MarkerData,
    Huff,
    Int,
    Eoi,
}

fn irdiv(i: i32, div: i32) -> i32 {
    let div = div.max(1);
    let mut i = i.saturating_mul(2) / div;
    if i & 1 != 0 {
        i += if i > 0 { 1 } else { -1 };
    }
    i / 2
}

fn load_standard_dqt(table: &[u8; 65], quality: u8) -> Vec<u8> {
    let scale = DQT_SCALES[quality.min(7) as usize];
    let mut out = vec![table[0]];
    out.extend(
        table[1..]
            .iter()
            .map(|&t| ((t as u32 * scale + 50) / 100).clamp(1, 255) as u8),
    );
    out
}

/// CRC-32 (IEEE, reflected).
pub fn crc32(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &d in data {
        let mut x = (crc ^ d as u32) & 0xFF;
        for _ in 0..8 {
            x = if x & 1 != 0 {
                (x >> 1) ^ 0xEDB8_8320
            } else {
                x >> 1
            };
        }
        crc = (crc >> 8) ^ x;
    }
    crc ^ 0xFFFF_FFFF
}

/// The base-40 callsign code (at most 6 characters).
pub fn encode_callsign(call: &str) -> u32 {
    let c: Vec<u8> = call.bytes().take(MAX_CALLSIGN).collect();
    let mut x: u32 = 0;
    for &ch in c.iter().rev() {
        x = x.wrapping_mul(40);
        x = x.wrapping_add(match ch {
            b'A'..=b'Z' => (ch - b'A' + 14) as u32,
            b'a'..=b'z' => (ch - b'a' + 14) as u32,
            b'0'..=b'9' => (ch - b'0' + 1) as u32,
            _ => 0,
        });
    }
    x
}

pub fn decode_callsign(mut code: u32) -> String {
    let mut s = String::new();
    if code > 0xF423_FFFF {
        return s;
    }
    while code != 0 {
        let v = (code % 40) as u8;
        s.push(match v {
            0 => '-',
            1..=10 => (b'0' + v - 1) as char,
            11..=13 => '-',
            _ => (b'A' + v - 14) as char,
        });
        code /= 40;
    }
    s
}

fn jpeg_int(bits: i32, width: u32) -> i32 {
    let b = ((1i64 << width) - 1) as i32;
    if bits <= b >> 1 { -(bits ^ b) } else { bits }
}

fn jpeg_encode_int(value: i32) -> (i32, u8) {
    let mut v = value.unsigned_abs();
    let mut width = 0u8;
    while v != 0 {
        width += 1;
        v >>= 1;
    }
    let bits = if value < 0 {
        (-(value as i64) ^ ((1i64 << width) - 1)) as i32
    } else {
        value
    };
    (bits, width)
}

/// The fields of a packet header.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Info {
    pub typ: u8,
    pub callsign: u32,
    pub call: String,
    pub image_id: u8,
    pub packet_id: u16,
    pub width: u32,
    pub height: u32,
    pub eoi: bool,
    pub quality: u8,
    pub mcu_mode: u8,
    pub mcu_offset: u8,
    pub mcu_id: u16,
    pub mcu_count: u32,
}

/// The header of a packet (no check).
pub fn header(p: &[u8; PKT_SIZE]) -> Info {
    let callsign = u32::from_be_bytes([p[2], p[3], p[4], p[5]]);
    let mode = p[11] & 3;
    let mut mcu_count = p[9] as u32 * p[10] as u32;
    if mode == 1 || mode == 2 {
        mcu_count *= 2;
    } else if mode == 3 {
        mcu_count *= 4;
    }
    Info {
        typ: p[1].wrapping_sub(0x66),
        callsign,
        call: decode_callsign(callsign),
        image_id: p[6],
        packet_id: u16::from_be_bytes([p[7], p[8]]),
        width: (p[9] as u32) << 4,
        height: (p[10] as u32) << 4,
        eoi: (p[11] >> 2) & 1 != 0,
        quality: ((p[11] >> 3) & 7) ^ 4,
        mcu_mode: mode,
        mcu_offset: p[12],
        mcu_id: u16::from_be_bytes([p[13], p[14]]),
        mcu_count,
    }
}

fn crc_ok(pkt: &[u8; PKT_SIZE], crcdata: usize) -> bool {
    let x = crc32(&pkt[1..1 + crcdata]);
    let i = 1 + crcdata;
    x == u32::from_be_bytes([pkt[i], pkt[i + 1], pkt[i + 2], pkt[i + 3]])
}

/// Check a packet (C `ssdv_dec_is_packet`): the CRC of a no-FEC or normal packet, else the Reed-Solomon code then
/// the CRC; then sanity checks of the header. On success the packet is replaced by the corrected copy and the count
/// of corrected bytes is returned.
pub fn check(packet: &mut [u8; PKT_SIZE]) -> Option<usize> {
    let mut pkt = *packet;
    pkt[0] = 0x55;
    let mut typ = None;
    let mut errors = 0;
    let payload_nofec = PKT_SIZE - HEADER - CRC_LEN;
    let payload_normal = PKT_SIZE - HEADER - CRC_LEN - RS_LEN;
    if pkt[1] == 0x66 + TYPE_NOFEC {
        if crc_ok(&pkt, HEADER + payload_nofec - 1) {
            typ = Some(TYPE_NOFEC);
        }
    } else if pkt[1] == 0x66 + TYPE_NORMAL && crc_ok(&pkt, HEADER + payload_normal - 1) {
        typ = Some(TYPE_NORMAL);
    }
    let payload = if typ == Some(TYPE_NOFEC) {
        payload_nofec
    } else {
        payload_normal
    };
    if typ.is_none() {
        pkt[1] = 0x66 + TYPE_NORMAL;
        errors = rs8::decode(&mut pkt[1..], 0)?;
        if crc_ok(&pkt, HEADER + payload_normal - 1) {
            typ = Some(TYPE_NORMAL);
        }
    }
    let typ = typ?;
    let p = header(&pkt);
    if p.typ != typ || p.width == 0 || p.height == 0 {
        return None;
    }
    if p.mcu_id != 0xFFFF && (p.mcu_id as u32 >= p.mcu_count || p.mcu_offset as usize >= payload) {
        return None;
    }
    *packet = pkt;
    Some(errors)
}

#[derive(PartialEq, Eq, Clone, Copy)]
enum Mode {
    Encoding,
    Decoding,
}

struct Ssdv {
    typ: u8,
    pkt_size_payload: usize,
    pkt_size_crcdata: usize,
    pkt_size: usize,
    width: u32,
    height: u32,
    callsign: u32,
    image_id: u8,
    packet_id: u16,
    mcu_mode: u8,
    mcu_id: u32,
    mcu_count: u32,
    quality: u8,
    packet_mcu_id: u16,
    packet_mcu_offset: u8,
    in_skip: usize,
    workbits: u64,
    worklen: u32,
    out: Vec<u8>,
    outp: usize,
    out_len: usize,
    out_stuff: bool,
    outbits: u64,
    outlen: u32,
    state: St,
    marker: u16,
    marker_len: usize,
    marker_data: Vec<u8>,
    greyscale: bool,
    component: usize,
    ycparts: u8,
    mcupart: u8,
    acpart: u32,
    dc: [i32; 3],
    adc: [i32; 3],
    acrle: u32,
    accrle: u32,
    dri: u32,
    mode: Mode,
    reset_mcu: u32,
    next_reset_mcu: u32,
    needbits: u32,
    stbl_len: usize,
    sdht: [[Vec<u8>; 2]; 2],
    sdqt: [Vec<u8>; 2],
    ddht: [[Vec<u8>; 2]; 2],
    ddqt: [Vec<u8>; 2],
}

mod decode_packets;
mod ssdv;
mod ssdv_marker_data_inner;

pub use decode_packets::*;
pub use ssdv_marker_data_inner::*;
