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

impl Ssdv {
    fn blank(mode: Mode) -> Ssdv {
        Ssdv {
            typ: 0,
            pkt_size_payload: 0,
            pkt_size_crcdata: 0,
            pkt_size: PKT_SIZE,
            width: 0,
            height: 0,
            callsign: 0,
            image_id: 0,
            packet_id: 0,
            mcu_mode: 0,
            mcu_id: 0,
            mcu_count: 0,
            quality: 0,
            packet_mcu_id: 0,
            packet_mcu_offset: 0,
            in_skip: 0,
            workbits: 0,
            worklen: 0,
            out: Vec::new(),
            outp: 0,
            out_len: 0,
            out_stuff: false,
            outbits: 0,
            outlen: 0,
            state: St::Marker,
            marker: 0,
            marker_len: 0,
            marker_data: Vec::new(),
            greyscale: false,
            component: 0,
            ycparts: 0,
            mcupart: 0,
            acpart: 0,
            dc: [0; 3],
            adc: [0; 3],
            acrle: 0,
            accrle: 0,
            dri: 0,
            mode,
            reset_mcu: 0,
            next_reset_mcu: 0,
            needbits: 0,
            stbl_len: 0,
            sdht: Default::default(),
            sdqt: Default::default(),
            ddht: [
                [STD_DHT00.to_vec(), STD_DHT01.to_vec()],
                [STD_DHT10.to_vec(), STD_DHT11.to_vec()],
            ],
            ddqt: Default::default(),
        }
    }

    fn set_packet_conf(&mut self) {
        self.pkt_size_payload = match self.typ {
            TYPE_NOFEC => self.pkt_size - HEADER - CRC_LEN,
            _ => self.pkt_size - HEADER - CRC_LEN - RS_LEN,
        };
        self.pkt_size_crcdata = HEADER + self.pkt_size_payload - 1;
    }

    fn sdqt_v(&self) -> i32 {
        let t = &self.sdqt[(self.component != 0) as usize];
        *t.get(1 + self.acpart.min(63) as usize).unwrap_or(&1) as i32
    }
    fn ddqt_v(&self) -> i32 {
        let t = &self.ddqt[(self.component != 0) as usize];
        (*t.get(1 + self.acpart.min(63) as usize).unwrap_or(&1) as i32).max(1)
    }
    fn aadj(&self, i: i32) -> i32 {
        if self.sdqt_v() == self.ddqt_v() {
            i
        } else {
            irdiv(i, self.ddqt_v())
        }
    }
    fn uadj(&self, i: i32) -> i32 {
        if self.sdqt_v() == self.ddqt_v() {
            i
        } else {
            i.saturating_mul(self.sdqt_v())
        }
    }
    fn badj(&self, i: i32) -> i32 {
        if self.sdqt_v() == self.ddqt_v() {
            i
        } else {
            irdiv(i.saturating_mul(self.sdqt_v()), self.ddqt_v())
        }
    }

    fn dht_lookup(&self) -> std::result::Result<(u8, u32), R> {
        let dht = &self.sdht[(self.acpart != 0) as usize][(self.component != 0) as usize];
        if dht.len() < 17 {
            return Err(R::Error);
        }
        let mut code: u32 = 0;
        let mut ss = 17;
        for cw in 1..=16u32 {
            if cw > self.worklen {
                return Err(R::FeedMe);
            }
            for _ in 0..dht[cw as usize] {
                if (self.workbits >> (self.worklen - cw)) as u32 == code {
                    return dht.get(ss).map(|&s| (s, cw)).ok_or(R::Error);
                }
                ss += 1;
                code += 1;
            }
            code <<= 1;
        }
        Err(R::Error)
    }

    fn dht_lookup_symbol(&self, symbol: u8) -> Option<(u32, u32)> {
        let dht = &self.ddht[(self.acpart != 0) as usize][(self.component != 0) as usize];
        let mut code = 0u32;
        let mut ss = 17;
        for cw in 1..=16u32 {
            for _ in 0..*dht.get(cw as usize)? {
                if *dht.get(ss)? == symbol {
                    return Some((code, cw));
                }
                ss += 1;
                code += 1;
            }
            code <<= 1;
        }
        None
    }

    fn outbits(&mut self, bits: u32, length: u32) -> R {
        if length > 0 {
            self.outbits = (self.outbits << length) | (bits as u64 & ((1u64 << length) - 1));
            self.outlen += length;
        }
        while self.outlen >= 8 && self.out_len > 0 {
            let b = (self.outbits >> (self.outlen - 8)) as u8;
            if let Some(o) = self.out.get_mut(self.outp) {
                *o = b;
            }
            self.outp += 1;
            self.outlen -= 8;
            self.out_len -= 1;
            if self.out_stuff && b == 0xFF {
                self.outbits &= (1u64 << self.outlen) - 1;
                self.outlen += 8;
            }
        }
        // keep the bit buffer bounded when the output is full
        if self.outlen > 48 {
            self.outlen = 48;
            self.outbits &= (1u64 << 48) - 1;
        }
        if self.out_len > 0 {
            R::Ok
        } else {
            R::BufferFull
        }
    }

    fn outbits_sync(&mut self) -> R {
        let b = self.outlen % 8;
        if b != 0 {
            self.outbits(0xFF, 8 - b)
        } else {
            R::Ok
        }
    }

    fn out_jpeg_int(&mut self, rle: u32, value: i32) {
        let (intbits, intlen) = jpeg_encode_int(value);
        let (hb, hl) = self
            .dht_lookup_symbol((((rle & 15) << 4) | (intlen as u32 & 0x0F)) as u8)
            .unwrap_or((0, 0));
        self.outbits(hb, hl);
        if intlen > 0 {
            self.outbits(intbits as u32, intlen.min(16) as u32);
        }
    }

    fn dc_reset_part(&self) -> bool {
        self.reset_mcu == self.mcu_id && (self.mcupart == 0 || self.mcupart >= self.ycparts)
    }

    fn process(&mut self) -> R {
        if self.state == St::Huff {
            if self.mcupart == 0 && self.acpart == 0 && self.next_reset_mcu > self.reset_mcu {
                self.reset_mcu = self.next_reset_mcu;
            }
            let (symbol, width) = match self.dht_lookup() {
                Ok(v) => v,
                Err(r) => return r,
            };
            let c = self.component.min(2);
            if self.acpart == 0 {
                if symbol == 0 {
                    if self.dc_reset_part() {
                        if self.mode == Mode::Encoding {
                            self.out_jpeg_int(0, self.adc[c]);
                        } else {
                            self.out_jpeg_int(0, -self.dc[c]);
                            self.dc[c] = 0;
                        }
                    } else {
                        self.out_jpeg_int(0, 0);
                    }
                    self.acpart += 1;
                } else {
                    self.state = St::Int;
                    self.needbits = symbol as u32;
                }
            } else {
                self.acrle = 0;
                if symbol == 0x00 {
                    self.out_jpeg_int(0, 0);
                    self.acpart = 64;
                } else if symbol == 0xF0 {
                    self.out_jpeg_int(15, 0);
                    self.acpart += 16;
                } else {
                    self.state = St::Int;
                    self.acrle = (symbol >> 4) as u32;
                    self.acpart += self.acrle;
                    self.needbits = (symbol & 0x0F) as u32;
                }
            }
            if self.needbits > 16 {
                return R::Error;
            }
            self.worklen -= width;
            self.workbits &= (1u64 << self.worklen) - 1;
        } else if self.state == St::Int {
            if self.worklen < self.needbits {
                return R::FeedMe;
            }
            let raw = (self.workbits >> (self.worklen - self.needbits)) as i32;
            let mut i = jpeg_int(raw, self.needbits);
            let c = self.component.min(2);
            if self.acpart == 0 {
                if self.dc_reset_part() {
                    if self.mode == Mode::Encoding {
                        self.dc[c] = self.dc[c].saturating_add(self.uadj(i));
                        self.adc[c] = self.aadj(self.dc[c]);
                        self.out_jpeg_int(0, self.adc[c]);
                    } else {
                        self.out_jpeg_int(0, i.saturating_sub(self.dc[c]));
                        self.dc[c] = i;
                    }
                } else if self.mode == Mode::Decoding {
                    self.dc[c] = self.dc[c].saturating_add(self.uadj(i));
                    self.out_jpeg_int(0, i);
                } else {
                    self.dc[c] = self.dc[c].saturating_add(self.uadj(i));
                    i = self.aadj(self.dc[c]);
                    self.out_jpeg_int(0, i.saturating_sub(self.adc[c]));
                    self.adc[c] = i;
                }
            } else {
                i = self.badj(i);
                if i != 0 {
                    self.accrle += self.acrle;
                    while self.accrle >= 16 {
                        self.out_jpeg_int(15, 0);
                        self.accrle -= 16;
                    }
                    self.out_jpeg_int(self.accrle, i);
                    self.accrle = 0;
                } else if self.acpart >= 63 {
                    // the AC value got reduced to 0 in the table conversion
                    self.out_jpeg_int(0, 0);
                    self.accrle = 0;
                } else {
                    self.accrle += self.acrle + 1;
                }
            }
            self.acpart += 1;
            self.state = St::Huff;
            self.worklen -= self.needbits;
            self.workbits &= (1u64 << self.worklen) - 1;
        }

        if self.acpart >= 64 {
            self.mcupart += 1;
            if self.greyscale && self.mcupart == self.ycparts {
                // greyscale pictures: pad the 2x1 MCUs with empty colour blocks
                while self.mcupart < self.ycparts + 2 {
                    self.component = (self.mcupart - self.ycparts + 1) as usize;
                    self.acpart = 0;
                    self.out_jpeg_int(0, 0);
                    self.acpart = 1;
                    self.out_jpeg_int(0, 0);
                    self.mcupart += 1;
                }
            }
            if self.mcupart >= self.ycparts + 2 {
                self.mcupart = 0;
                self.mcu_id += 1;
                if self.mcu_id >= self.mcu_count {
                    self.outbits_sync();
                    return R::Eoi;
                }
                if self.mode == Mode::Encoding && self.packet_mcu_id == 0xFFFF {
                    // the first MCU of each packet is byte aligned
                    self.outbits_sync();
                    self.next_reset_mcu = self.mcu_id;
                    self.packet_mcu_id = self.mcu_id as u16;
                    self.packet_mcu_offset = (self.pkt_size_payload as i64 - self.out_len as i64
                        + (self.outlen as i64 + 7) / 8)
                        as u8;
                }
                if self.dri > 0 && self.mcu_id > 0 && self.mcu_id.is_multiple_of(self.dri) {
                    self.state = St::Marker;
                    return R::FeedMe;
                }
            }
            self.component = if self.mcupart < self.ycparts {
                0
            } else {
                (self.mcupart - self.ycparts + 1) as usize
            };
            self.acpart = 0;
            self.accrle = 0;
        }
        if self.out_len == 0 {
            return R::BufferFull;
        }
        R::Ok
    }

    // -------------------------------------------------------------------------------------------- encoder markers

    fn have_marker(&mut self) -> R {
        match self.marker {
            J_SOF0 | J_SOS | J_DRI | J_DHT | J_DQT => {
                if self.marker_len > TBL_LEN + HBUFF_LEN - self.stbl_len.min(TBL_LEN + HBUFF_LEN) {
                    return R::Error;
                }
                self.marker_data.clear();
                self.state = St::MarkerData;
                if self.marker_len == 0 {
                    return self.have_marker_data();
                }
            }
            J_SOF2 => return R::Error,
            J_EOI => self.state = St::Eoi,
            J_RST0..=J_RST7 => {
                self.dc = [0; 3];
                self.mcupart = 0;
                self.acpart = 0;
                self.component = 0;
                self.acrle = 0;
                self.accrle = 0;
                self.workbits = 0;
                self.worklen = 0;
                self.state = St::Huff;
            }
            _ => {
                self.in_skip = self.marker_len;
                self.state = St::Marker;
            }
        }
        R::Ok
    }

    fn have_marker_data(&mut self) -> R {
        let d = std::mem::take(&mut self.marker_data);
        let r = self.marker_data_inner(&d);
        self.marker_data = d;
        r
    }

    fn marker_data_inner(&mut self, d: &[u8]) -> R {
        let g = |i: usize| d.get(i).copied().unwrap_or(0);
        match self.marker {
            J_SOF0 => {
                self.width = ((g(3) as u32) << 8) | g(4) as u32;
                self.height = ((g(1) as u32) << 8) | g(2) as u32;
                if g(0) != 8 || (g(5) != 1 && g(5) != 3) {
                    return R::Error;
                }
                if self.width > 4080
                    || self.height > 4080
                    || self.width & 15 != 0
                    || self.height & 15 != 0
                {
                    return R::Error;
                }
                for i in 0..g(5) as usize {
                    let f = g(i * 3 + 7);
                    if i == 0 {
                        (self.mcu_mode, self.ycparts) = match f {
                            0x22 => (0, 4),
                            0x12 => (1, 2),
                            0x21 => (2, 2),
                            0x11 => (3, 1),
                            _ => return R::Error,
                        };
                    } else if f != 0x11 {
                        return R::Error;
                    }
                }
                if g(5) == 1 {
                    // greyscale pictures are turned into 2x1 colour pictures
                    self.greyscale = true;
                    self.mcu_mode = 2;
                    self.ycparts = 2;
                }
                let l = match self.mcu_mode {
                    0 => (self.width >> 4) * (self.height >> 4),
                    1 => (self.width >> 4) * (self.height >> 3),
                    2 => (self.width >> 3) * (self.height >> 4),
                    _ => (self.width >> 3) * (self.height >> 3),
                };
                if l > 0xFFFF {
                    return R::Error;
                }
                self.mcu_count = l;
            }
            J_SOS => {
                let n = g(0);
                if n != 1 && n != 3 {
                    return R::Error;
                }
                if self.sdqt[0].is_empty() || (n > 1 && self.sdqt[1].is_empty()) {
                    return R::Error;
                }
                if self.sdht[0][0].is_empty()
                    || (n > 1 && self.sdht[0][1].is_empty())
                    || self.sdht[1][0].is_empty()
                    || (n > 1 && self.sdht[1][1].is_empty())
                {
                    return R::Error;
                }
                self.state = St::Huff;
                return R::Ok;
            }
            J_DHT => {
                self.stbl_len += d.len();
                let mut p = 0;
                while p < d.len() {
                    let j = 17 + (1..=16).map(|i| g(p + i) as usize).sum::<usize>();
                    if p + j > d.len() {
                        return R::Error;
                    }
                    let t = d[p..p + j].to_vec();
                    match d[p] {
                        0x00 => self.sdht[0][0] = t,
                        0x01 => self.sdht[0][1] = t,
                        0x10 => self.sdht[1][0] = t,
                        0x11 => self.sdht[1][1] = t,
                        _ => {}
                    }
                    p += j;
                }
            }
            J_DQT => {
                self.stbl_len += d.len();
                let mut p = 0;
                while p < d.len() {
                    if p + 65 > d.len() {
                        return R::Error;
                    }
                    match d[p] {
                        0x00 => self.sdqt[0] = d[p..p + 65].to_vec(),
                        0x01 => self.sdqt[1] = d[p..p + 65].to_vec(),
                        _ => {}
                    }
                    p += 65;
                }
            }
            J_DRI => self.dri = ((g(0) as u32) << 8) + g(1) as u32,
            _ => {}
        }
        self.state = St::Marker;
        R::Ok
    }

    fn enc_set_buffer(&mut self) {
        self.out = vec![0; self.pkt_size];
        self.outp = HEADER;
        self.out_len = self.pkt_size_payload;
        self.outbits(0, 0);
    }

    /// One packet from the input (C `ssdv_enc_get_packet`). `pos` is the read position in `jpeg`.
    fn enc_get_packet(
        &mut self,
        jpeg: &[u8],
        pos: &mut usize,
    ) -> std::result::Result<Option<[u8; PKT_SIZE]>, ()> {
        if self.state == St::Eoi {
            return Ok(None);
        }
        if self.out_len == 0 {
            self.enc_set_buffer();
        }
        while *pos < jpeg.len() {
            let b = jpeg[*pos];
            *pos += 1;
            if self.in_skip > 0 {
                self.in_skip -= 1;
                continue;
            }
            match self.state {
                St::Marker => {
                    self.marker = (self.marker << 8) | b as u16;
                    if self.marker == J_TEM || (J_RST0..=J_EOI).contains(&self.marker) {
                        self.marker_len = 0;
                        if self.have_marker() != R::Ok {
                            return Err(());
                        }
                    } else if (J_SOF0..=J_COM).contains(&self.marker) {
                        self.marker_len = 0;
                        self.state = St::MarkerLen;
                        self.needbits = 16;
                    }
                }
                St::MarkerLen => {
                    self.marker_len = (self.marker_len << 8) | b as usize;
                    self.needbits = self.needbits.saturating_sub(8);
                    if self.needbits == 0 {
                        if self.marker_len < 2 {
                            return Err(());
                        }
                        self.marker_len -= 2;
                        if self.have_marker() != R::Ok {
                            return Err(());
                        }
                    }
                }
                St::MarkerData => {
                    self.marker_data.push(b);
                    if self.marker_data.len() >= self.marker_len && self.have_marker_data() != R::Ok
                    {
                        return Err(());
                    }
                }
                St::Huff | St::Int => {
                    if b == 0xFF {
                        self.in_skip += 1;
                    }
                    self.workbits = (self.workbits << 8) | b as u64;
                    self.worklen += 8;
                    if self.worklen > 56 {
                        return Err(());
                    }
                    let r = loop {
                        let r = self.process();
                        if r != R::Ok {
                            break r;
                        }
                    };
                    if r == R::BufferFull || r == R::Eoi {
                        return Ok(Some(self.finish_packet(r == R::Eoi)));
                    } else if r != R::FeedMe {
                        return Err(());
                    }
                }
                St::Eoi => {}
            }
        }
        // the input ended before the last MCU (as the C++ driver: no packet from what is left)
        Ok(None)
    }

    fn finish_packet(&mut self, eoi: bool) -> [u8; PKT_SIZE] {
        let mut mcu_id = self.packet_mcu_id;
        let mut mcu_offset = self.packet_mcu_offset;
        if mcu_offset != 0xFF && mcu_offset as usize >= self.pkt_size_payload {
            // the first MCU begins in the next packet
            mcu_id = 0xFFFF;
            mcu_offset = 0xFF;
            self.packet_mcu_offset = self
                .packet_mcu_offset
                .wrapping_sub(self.pkt_size_payload as u8);
        } else {
            self.packet_mcu_id = 0xFFFF;
            self.packet_mcu_offset = 0xFF;
        }
        let o = &mut self.out;
        o[0] = 0x55;
        o[1] = 0x66 + self.typ;
        o[2..6].copy_from_slice(&self.callsign.to_be_bytes());
        o[6] = self.image_id;
        o[7..9].copy_from_slice(&self.packet_id.to_be_bytes());
        o[9] = (self.width >> 4) as u8;
        o[10] = (self.height >> 4) as u8;
        o[11] =
            ((self.quality.wrapping_sub(4) & 7) << 3) | ((eoi as u8) << 2) | (self.mcu_mode & 3);
        o[12] = mcu_offset;
        o[13..15].copy_from_slice(&mcu_id.to_be_bytes());
        // fill what is left of the payload with noise
        let mut l = 0u8;
        let end = HEADER + self.pkt_size_payload;
        for v in &mut o[self.outp.min(end)..end] {
            l = l.wrapping_mul(245).wrapping_add(45);
            *v = l;
        }
        let x = crc32(&o[1..1 + self.pkt_size_crcdata]);
        let i = 1 + self.pkt_size_crcdata;
        o[i..i + 4].copy_from_slice(&x.to_be_bytes());
        if self.typ == TYPE_NORMAL {
            let mut parity = [0u8; 32];
            rs8::encode(&o[1..], &mut parity, PKT_SIZE - self.pkt_size);
            o[i + 4..i + 36].copy_from_slice(&parity);
        }
        self.packet_id = self.packet_id.wrapping_add(1);
        if eoi {
            self.state = St::Eoi;
        }
        let mut p = [0u8; PKT_SIZE];
        p.copy_from_slice(&o[..PKT_SIZE]);
        self.out_len = 0;
        p
    }

    // -------------------------------------------------------------------------------------------- decoder

    fn write_marker(&mut self, id: u16, data: &[u8]) {
        self.outbits(id as u32, 16);
        if !data.is_empty() {
            self.outbits(data.len() as u32 + 2, 16);
            for &b in data {
                self.outbits(b as u32, 8);
            }
        }
    }

    fn out_headers(&mut self) {
        self.write_marker(J_SOI, &[]);
        self.write_marker(J_APP0, &APP0);
        let q0 = self.ddqt[0].clone();
        let q1 = self.ddqt[1].clone();
        self.write_marker(J_DQT, &q0);
        self.write_marker(J_DQT, &q1);
        let f = match self.mcu_mode {
            0 => 0x22,
            1 => 0x12,
            2 => 0x21,
            _ => 0x11,
        };
        let b = [
            8,
            (self.height >> 8) as u8,
            self.height as u8,
            (self.width >> 8) as u8,
            self.width as u8,
            3,
            1,
            f,
            0x00,
            2,
            0x11,
            0x01,
            3,
            0x11,
            0x01,
        ];
        self.write_marker(J_SOF0, &b);
        self.write_marker(J_DHT, &STD_DHT00);
        self.write_marker(J_DHT, &STD_DHT10);
        self.write_marker(J_DHT, &STD_DHT01);
        self.write_marker(J_DHT, &STD_DHT11);
        self.write_marker(J_SOS, &SOS);
    }

    fn empty_block(&mut self) {
        self.component = if self.mcupart < self.ycparts {
            0
        } else {
            (self.mcupart - self.ycparts + 1) as usize
        };
        self.acpart = 0;
        self.out_jpeg_int(0, 0);
        self.acpart = 1;
        self.out_jpeg_int(0, 0);
    }

    fn fill_gap(&mut self, next_mcu: u32) {
        if self.mcupart > 0 || self.acpart > 0 {
            if self.acpart > 0 {
                self.out_jpeg_int(0, 0);
                self.mcupart += 1;
            }
            while self.mcupart < self.ycparts + 2 {
                self.empty_block();
                self.mcupart += 1;
            }
            self.mcu_id += 1;
        }
        let next = next_mcu.min(self.mcu_count);
        while self.mcu_id < next {
            self.mcupart = 0;
            while self.mcupart < self.ycparts + 2 {
                self.empty_block();
                self.mcupart += 1;
            }
            self.mcu_id += 1;
            if self.out_len == 0 {
                break;
            }
        }
    }

    fn dec_feed(&mut self, packet: &[u8; PKT_SIZE]) -> R {
        let packet_id = u16::from_be_bytes([packet[7], packet[8]]);
        self.packet_mcu_offset = packet[12];
        self.packet_mcu_id = u16::from_be_bytes([packet[13], packet[14]]);
        if self.packet_mcu_id != 0xFFFF {
            self.next_reset_mcu = self.packet_mcu_id as u32;
        }
        let mut i = 0usize;
        if self.packet_id == 0 && self.out_len == self.out.len() {
            // the first packet: the JPEG headers
            self.typ = packet[1].wrapping_sub(0x66);
            self.callsign = u32::from_be_bytes([packet[2], packet[3], packet[4], packet[5]]);
            self.image_id = packet[6];
            self.width = (packet[9] as u32) << 4;
            self.height = (packet[10] as u32) << 4;
            self.mcu_count = packet[9] as u32 * packet[10] as u32;
            self.quality = ((packet[11] >> 3) & 7) ^ 4;
            self.mcu_mode = packet[11] & 3;
            self.set_packet_conf();
            self.sdqt = [
                load_standard_dqt(&STD_DQT0, self.quality),
                load_standard_dqt(&STD_DQT1, self.quality),
            ];
            self.ddqt = self.sdqt.clone();
            match self.mcu_mode {
                0 => self.ycparts = 4,
                1 | 2 => {
                    self.ycparts = 2;
                    self.mcu_count *= 2;
                }
                _ => {
                    self.ycparts = 1;
                    self.mcu_count *= 4;
                }
            }
            self.out_headers();
            self.out_stuff = true;
        }
        if packet_id != self.packet_id {
            if packet_id < self.packet_id {
                // only packets in order
                return R::FeedMe;
            }
            // one or more packets were lost
            if self.packet_mcu_id == 0xFFFF {
                return R::FeedMe;
            }
            self.fill_gap(self.packet_mcu_id as u32);
            i = self.packet_mcu_offset as usize;
            self.state = St::Huff;
            self.component = 0;
            self.mcupart = 0;
            self.acpart = 0;
            self.accrle = 0;
            self.packet_id = packet_id;
        }
        while i < self.pkt_size_payload {
            if i == self.packet_mcu_offset as usize {
                // the first MCU in a packet is byte aligned: old bits are dropped
                self.workbits = 0;
                self.worklen = 0;
                if self.mcu_id != self.packet_mcu_id as u32 {
                    return R::FeedMe;
                }
            }
            let b = packet[HEADER + i];
            self.workbits = (self.workbits << 8) | b as u64;
            self.worklen += 8;
            if self.worklen > 56 {
                return R::Error;
            }
            let r = loop {
                let r = self.process();
                if r != R::Ok {
                    break r;
                }
            };
            match r {
                R::BufferFull => return R::Error,
                R::Eoi => return R::Ok,
                R::FeedMe => {}
                _ => return R::Error,
            }
            i += 1;
        }
        self.packet_id = self.packet_id.wrapping_add(1);
        R::FeedMe
    }

    fn dec_get_jpeg(&mut self) -> Vec<u8> {
        if self.mcu_id < self.mcu_count {
            self.fill_gap(self.mcu_count);
        }
        self.outbits_sync();
        self.out_stuff = false;
        self.write_marker(J_EOI, &[]);
        let n = self.outp.min(self.out.len());
        self.out.truncate(n);
        std::mem::take(&mut self.out)
    }
}

/// Encode a baseline JPEG into SSDV packets (C `ssdv_enc_*`). `quality` 0..7. Empty on a JPEG SSDV cannot take
/// (progressive, dimensions not a multiple of 16, over 4080 pixels, unusual sampling).
pub fn encode_packets(
    jpeg: &[u8],
    call: &str,
    image_id: u8,
    quality: u8,
    no_fec: bool,
) -> Vec<[u8; PKT_SIZE]> {
    let mut s = Ssdv::blank(Mode::Encoding);
    s.image_id = image_id;
    s.callsign = encode_callsign(call);
    s.typ = if no_fec { TYPE_NOFEC } else { TYPE_NORMAL };
    s.quality = quality.min(7);
    s.pkt_size = PKT_SIZE;
    s.set_packet_conf();
    s.ddqt = [
        load_standard_dqt(&STD_DQT0, s.quality),
        load_standard_dqt(&STD_DQT1, s.quality),
    ];
    s.packet_mcu_id = 0;
    s.packet_mcu_offset = 0;
    s.enc_set_buffer();
    let mut pos = 0;
    let mut out = Vec::new();
    for _ in 0..100_000 {
        match s.enc_get_packet(jpeg, &mut pos) {
            Ok(Some(p)) => out.push(p),
            Ok(None) => break,
            Err(()) => return Vec::new(),
        }
    }
    out
}

/// Rebuild the JPEG from packets of one picture, in packet order (C `ssdv_dec_*`). Missing packets leave grey MCUs.
pub fn decode_packets<'a>(packets: impl IntoIterator<Item = &'a [u8; PKT_SIZE]>) -> Vec<u8> {
    let mut it = packets.into_iter().peekable();
    let Some(first) = it.peek() else {
        return Vec::new();
    };
    let cap = ((first[9] as usize) << 4) * ((first[10] as usize) << 4) * 2 + 65536;
    let mut s = Ssdv::blank(Mode::Decoding);
    s.state = St::Huff;
    s.sdht = [
        [STD_DHT00.to_vec(), STD_DHT01.to_vec()],
        [STD_DHT10.to_vec(), STD_DHT11.to_vec()],
    ];
    s.out = vec![0; cap];
    s.outp = 0;
    s.out_len = cap;
    for p in it {
        if s.dec_feed(p) == R::Ok {
            break;
        }
    }
    let j = s.dec_get_jpeg();
    if j.len() < 4 { Vec::new() } else { j }
}
