// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Meteosat High Rate DCP message format and coding (port of `core/src/goesdcs/hrdcp_proto.cpp`), from EUMETSAT TD 16.
//!
//! Message: a 12-byte header (31-bit BCH platform address and a reserved bit, data length, sequence counter, engineering word with
//! version, type, compression and 10 health bits, 16 spare bits), the platform data and a CRC-32 (0x741B8CD7, MSB first).
//! Coding: 669-byte frames, Reed-Solomon (255,223) interleave 3 in the dual basis, the CCSDS randomiser, a tail byte, then the
//! K = 7 r = 1/2 convolutional code (G2 inverted). On air: 2 s of carrier, a 128-bit preamble and a 64-bit marker as BPSK at
//! 1200 symbol/s, then the code symbols as offset QPSK (G1 on I, /G2 on Q half a symbol later), root raised cosine 0.5.

use super::ccsds::{ConvEncoder, decode_frame, pn_xor, rs_encode};
use super::proto;
use std::f64::consts::PI;

pub const SYMBOL_RATE: f64 = 1200.0;
pub const CARRIER_SEC: f64 = 2.0;
pub const PREAMBLE_WORD: u32 = 0xA050_50A0;
pub const ASM: u64 = 0x0347_76C7_2728_95B0;
pub const HEADER_BYTES: usize = 12;
pub const CRC_BYTES: usize = 4;
pub const FRAME_DATA: usize = 669;
pub const FRAME_CODED: usize = 765;
pub const TAIL: u8 = 0x80;
pub const MAX_DATA: usize = 65535;

pub fn crc32(p: &[u8]) -> u32 {
    let mut c = 0u32;
    for &v in p {
        c ^= (v as u32) << 24;
        for _ in 0..8 {
            c = if c & 0x8000_0000 != 0 {
                (c << 1) ^ 0x741B_8CD7
            } else {
                c << 1
            };
        }
    }
    c
}

#[derive(Clone, Debug, PartialEq)]
pub struct Header {
    pub address: u32,
    pub reserved: bool,
    pub length: u16,
    pub sequence: u16,
    pub version: u16,
    pub kind: u16,
    pub compression: u16,
    pub health: u16,
    pub spare: u16,
}

impl Default for Header {
    fn default() -> Self {
        Header {
            address: 0,
            reserved: true,
            length: 0,
            sequence: 0,
            version: 1,
            kind: 0,
            compression: 0,
            health: 0,
            spare: 0,
        }
    }
}

pub fn put_header(h: &Header) -> [u8; HEADER_BYTES] {
    let a = ((h.address & 0x7FFF_FFFF) << 1) | h.reserved as u32;
    let e = ((h.version & 7) << 13)
        | ((h.kind & 1) << 12)
        | ((h.compression & 3) << 10)
        | (h.health & 0x3FF);
    let mut o = [0u8; HEADER_BYTES];
    o[..4].copy_from_slice(&a.to_be_bytes());
    o[4..6].copy_from_slice(&h.length.to_be_bytes());
    o[6..8].copy_from_slice(&h.sequence.to_be_bytes());
    o[8..10].copy_from_slice(&e.to_be_bytes());
    o[10..12].copy_from_slice(&h.spare.to_be_bytes());
    o
}

pub fn get_header(i: &[u8]) -> Header {
    let a = u32::from_be_bytes([i[0], i[1], i[2], i[3]]);
    let e = u16::from_be_bytes([i[8], i[9]]);
    Header {
        address: a >> 1,
        reserved: a & 1 != 0,
        length: u16::from_be_bytes([i[4], i[5]]),
        sequence: u16::from_be_bytes([i[6], i[7]]),
        version: e >> 13,
        kind: (e >> 12) & 1,
        compression: (e >> 10) & 3,
        health: e & 0x3FF,
        spare: u16::from_be_bytes([i[10], i[11]]),
    }
}

pub fn build_message(mut h: Header, data: &[u8]) -> Vec<u8> {
    h.length = data.len().min(MAX_DATA) as u16;
    let mut m = put_header(&h).to_vec();
    m.extend_from_slice(&data[..h.length as usize]);
    let c = crc32(&m);
    m.extend_from_slice(&c.to_be_bytes());
    m
}

pub fn frames_for(n: usize) -> usize {
    n.div_ceil(FRAME_DATA)
}

/// Message -> randomised Reed-Solomon frames and the tail byte(s).
pub fn coded_bytes(msg: &[u8], tail: usize) -> Vec<u8> {
    let mut out = Vec::new();
    for f in 0..frames_for(msg.len()).max(1) {
        let mut cod = vec![0u8; FRAME_CODED];
        for k in 0..3 {
            let mut d = [0u8; 223];
            for i in 0..223 {
                d[i] = msg.get(f * FRAME_DATA + i * 3 + k).copied().unwrap_or(0);
            }
            let par = rs_encode(&d, true);
            for i in 0..223 {
                cod[i * 3 + k] = d[i];
            }
            for i in 0..32 {
                cod[(223 + i) * 3 + k] = par[i];
            }
        }
        pn_xor(&mut cod);
        out.extend(cod);
    }
    out.extend(std::iter::repeat_n(TAIL, tail));
    out
}

/// Bits MSB first -> (G1, /G2) code symbols.
pub fn conv_encode(bytes: &[u8]) -> (Vec<u8>, Vec<u8>) {
    let mut e = ConvEncoder::new(true);
    let (mut i, mut q) = (Vec::new(), Vec::new());
    for &v in bytes {
        for k in (0..8).rev() {
            let (a, b) = e.push(v >> k & 1);
            i.push(a);
            q.push(b);
        }
    }
    (i, q)
}

#[derive(Clone, Debug, Default)]
pub struct Decoded {
    pub header_ok: bool,
    pub complete: bool,
    pub crc_ok: bool,
    pub hdr: Header,
    pub address_fixed: u32,
    pub frames: usize,
    pub frames_bad: usize,
    pub rs_corrected: usize,
    pub data: Vec<u8>,
}

/// The decoded info bytes after the marker -> the message. Returns the frames still missing (0 when done).
pub fn decode_message(info: &[u8], d: &mut Decoded) -> usize {
    *d = Decoded::default();
    let have = info.len() / FRAME_CODED;
    if have < 1 {
        return 1;
    }
    let mut msg = Vec::new();
    let mut fr = vec![0u8; FRAME_DATA];
    let r0 = decode_frame(&info[..FRAME_CODED], 3, true, &mut fr);
    d.frames = 1;
    d.frames_bad = r0.is_none() as usize;
    d.rs_corrected = r0.unwrap_or(0);
    msg.extend_from_slice(&fr);
    d.hdr = get_header(&msg);
    let addr = proto::address_decode(d.hdr.address);
    d.header_ok = r0.is_some() && addr.is_some() && d.hdr.version == 1;
    if !d.header_ok {
        return 0;
    }
    let (cw, ne) = addr.unwrap_or((d.hdr.address, 0));
    d.hdr.address = cw;
    d.address_fixed = ne;
    let total = HEADER_BYTES + d.hdr.length as usize + CRC_BYTES;
    let need = frames_for(total);
    for i in 1..need.min(have) {
        let r = decode_frame(
            &info[i * FRAME_CODED..(i + 1) * FRAME_CODED],
            3,
            true,
            &mut fr,
        );
        d.frames += 1;
        match r {
            Some(c) => d.rs_corrected += c,
            None => d.frames_bad += 1,
        }
        msg.extend_from_slice(&fr);
    }
    let got = msg.len().min(total);
    if got > HEADER_BYTES {
        d.data = msg[HEADER_BYTES..got.min(total - CRC_BYTES)].to_vec();
    }
    if have < need {
        return need - have;
    }
    d.complete = true;
    let mut chk = msg[..total - CRC_BYTES].to_vec();
    chk[..HEADER_BYTES].copy_from_slice(&put_header(&d.hdr));
    let rx = u32::from_be_bytes([
        msg[total - 4],
        msg[total - 3],
        msg[total - 2],
        msg[total - 1],
    ]);
    d.crc_ok = crc32(&chk) == rx;
    0
}

pub fn health_text(h: u16) -> String {
    (0..10)
        .rev()
        .map(|i| if h >> i & 1 != 0 { '1' } else { '0' })
        .collect()
}

/// The 192 known symbols: +1 for a 0 bit, -1 for a 1 bit.
pub fn ref_symbols() -> Vec<i8> {
    let mut v = Vec::with_capacity(192);
    for _ in 0..4 {
        for i in (0..32).rev() {
            v.push(if PREAMBLE_WORD >> i & 1 != 0 { -1 } else { 1 });
        }
    }
    for i in (0..64).rev() {
        v.push(if ASM >> i & 1 != 0 { -1 } else { 1 });
    }
    v
}

/// Root raised cosine, t in symbols.
pub fn rrc(t: f64, a: f64) -> f64 {
    if t.abs() < 1e-9 {
        return 1.0 - a + 4.0 * a / PI;
    }
    if a > 0.0 && (t.abs() - 1.0 / (4.0 * a)).abs() < 1e-9 {
        return a / 2f64.sqrt()
            * ((1.0 + 2.0 / PI) * (PI / (4.0 * a)).sin()
                + (1.0 - 2.0 / PI) * (PI / (4.0 * a)).cos());
    }
    ((PI * t * (1.0 - a)).sin() + 4.0 * a * t * (PI * t * (1.0 + a)).cos())
        / (PI * t * (1.0 - 16.0 * a * a * t * t))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn crc_and_frames() {
        assert_eq!(crc32(b"CatMouse987654321"), 0x1FC0_DFEC);
        let h = Header {
            address: proto::address_word(0x2C412),
            sequence: 7,
            health: 0x155,
            ..Header::default()
        };
        let data: Vec<u8> = (0..900u32).map(|i| (i * 37 + 11) as u8).collect();
        let m = build_message(h.clone(), &data);
        let mut c = coded_bytes(&m, 1);
        assert_eq!(c.len(), 2 * FRAME_CODED + 1);
        for i in (0..200).step_by(13) {
            c[i] ^= 0x5A;
        }
        let mut d = Decoded::default();
        assert_eq!(decode_message(&c, &mut d), 0);
        assert!(d.header_ok && d.complete && d.crc_ok);
        assert_eq!(d.data, data);
        assert_eq!(d.hdr.sequence, 7);
        assert_eq!(d.hdr.health, 0x155);
        assert!(d.rs_corrected > 10);
    }
}
