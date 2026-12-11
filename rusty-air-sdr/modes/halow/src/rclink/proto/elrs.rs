// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Packet layers of the radio-control and mesh links (no radio): Reticulum over RNode LoRa, ExpressLRS OTA frames, MAVLink v1 / v2
// inside SiK radio packets (plain and Golay coded), FrSky D8 / D16, FlySky AFHDS / AFHDS 2A and Futaba S-FHSS. Receive only.
// Port of core/src/rclink/rc_proto.cpp. Sources (formats read, re-implemented): RNS Packet.py / Identity.py, RNode_Firmware,
// ExpressLRS OTA.h / OTA.cpp, mavlink.io, SiK radio firmware, DIY-Multiprotocol-TX-Module (FrSky, FlySky, Futaba layouts).

use super::*;

// ---------------------------------------------------------------- ExpressLRS

pub const ELRS_OTA_VERSION: u16 = 4;

pub const ELRS_CRC14_POLY: u16 = 0x2E57;

pub const ELRS_CRC16_POLY: u16 = 0x3D65;

pub(super) fn md5(msg: &[u8]) -> [u8; 16] {
    const K: [u32; 64] = [
        0xd76aa478, 0xe8c7b756, 0x242070db, 0xc1bdceee, 0xf57c0faf, 0x4787c62a, 0xa8304613,
        0xfd469501, 0x698098d8, 0x8b44f7af, 0xffff5bb1, 0x895cd7be, 0x6b901122, 0xfd987193,
        0xa679438e, 0x49b40821, 0xf61e2562, 0xc040b340, 0x265e5a51, 0xe9b6c7aa, 0xd62f105d,
        0x02441453, 0xd8a1e681, 0xe7d3fbc8, 0x21e1cde6, 0xc33707d6, 0xf4d50d87, 0x455a14ed,
        0xa9e3e905, 0xfcefa3f8, 0x676f02d9, 0x8d2a4c8a, 0xfffa3942, 0x8771f681, 0x6d9d6122,
        0xfde5380c, 0xa4beea44, 0x4bdecfa9, 0xf6bb4b60, 0xbebfbc70, 0x289b7ec6, 0xeaa127fa,
        0xd4ef3085, 0x04881d05, 0xd9d4d039, 0xe6db99e5, 0x1fa27cf8, 0xc4ac5665, 0xf4292244,
        0x432aff97, 0xab9423a7, 0xfc93a039, 0x655b59c3, 0x8f0ccc92, 0xffeff47d, 0x85845dd1,
        0x6fa87e4f, 0xfe2ce6e0, 0xa3014314, 0x4e0811a1, 0xf7537e82, 0xbd3af235, 0x2ad7d2bb,
        0xeb86d391,
    ];
    const S: [u32; 16] = [7, 12, 17, 22, 5, 9, 14, 20, 4, 11, 16, 23, 6, 10, 15, 21];
    let mut m = msg.to_vec();
    m.push(0x80);
    while m.len() % 64 != 56 {
        m.push(0);
    }
    m.extend_from_slice(&((msg.len() as u64) * 8).to_le_bytes());
    let mut h = [0x67452301u32, 0xefcdab89, 0x98badcfe, 0x10325476];
    for blk in m.chunks(64) {
        let w: Vec<u32> = blk
            .chunks(4)
            .map(|c| u32::from_le_bytes([c[0], c[1], c[2], c[3]]))
            .collect();
        let (mut a, mut b, mut c, mut d) = (h[0], h[1], h[2], h[3]);
        for i in 0..64 {
            let (f, g) = match i / 16 {
                0 => ((b & c) | (!b & d), i),
                1 => ((d & b) | (!d & c), (5 * i + 1) % 16),
                2 => (b ^ c ^ d, (3 * i + 5) % 16),
                _ => (c ^ (b | !d), (7 * i) % 16),
            };
            let t = d;
            d = c;
            c = b;
            let x = a.wrapping_add(f).wrapping_add(K[i]).wrapping_add(w[g]);
            b = b.wrapping_add(x.rotate_left(S[(i / 16) * 4 + i % 4]));
            a = t;
        }
        h[0] = h[0].wrapping_add(a);
        h[1] = h[1].wrapping_add(b);
        h[2] = h[2].wrapping_add(c);
        h[3] = h[3].wrapping_add(d);
    }
    let mut o = [0u8; 16];
    for i in 0..4 {
        o[i * 4..i * 4 + 4].copy_from_slice(&h[i].to_le_bytes());
    }
    o
}

/// The UID of a binding phrase: MD5 of `-DMY_BINDING_PHRASE="phrase"`, first six bytes.
pub fn elrs_uid_from_phrase(phrase: &str) -> [u8; 6] {
    let d = md5(format!("-DMY_BINDING_PHRASE=\"{phrase}\"").as_bytes());
    let mut u = [0u8; 6];
    u.copy_from_slice(&d[..6]);
    u
}

pub fn elrs_crc(bits: u32, poly: u16, p: &[u8], init: u16) -> u16 {
    let mask = (1u32 << bits) - 1;
    let high = 1u32 << (bits - 1);
    let mut c = u32::from(init);
    for &b in p {
        let mut t = (((c >> (bits - 8)) ^ u32::from(b)) & 0xFF) << (bits - 8);
        for _ in 0..8 {
            t = (t << 1) ^ if t & high != 0 { u32::from(poly) } else { 0 };
        }
        c = (c << 8) ^ t;
    }
    (c & mask) as u16
}

pub fn elrs_crc_init(uid4: u8, uid5: u8) -> u16 {
    (u16::from(uid4) << 8 | u16::from(uid5)) ^ (ELRS_OTA_VERSION << 8)
}

pub(super) fn elrs_crc_ok(p: &[u8], init: u16) -> bool {
    if p.len() == 8 {
        let mut m = [0u8; 7];
        m.copy_from_slice(&p[..7]);
        m[0] &= 3;
        let c = u16::from(p[0] >> 2) << 8 | u16::from(p[7]);
        return elrs_crc(14, ELRS_CRC14_POLY, &m, init) == c;
    }
    let c = u16::from(p[11]) | u16::from(p[12]) << 8;
    elrs_crc(16, ELRS_CRC16_POLY, &p[..11], init) == c
}

#[derive(Clone, Debug, Default)]
pub struct ElrsLink {
    pub known: bool,
    pub phrase: bool,
    pub uid4: u8,
    pub uid5: u8,
    pub uid: [u8; 6],
}

/// An 8 or 13 byte OTA frame. SYNC frames check themselves; others need a known link (any of the 256 nonces).
pub fn elrs_parse(p: &[u8], link: &mut ElrsLink) -> Decoded {
    let mut d = Decoded::new(ELRS);
    let n = p.len();
    if n != 8 && n != 13 {
        return d;
    }
    let ty = p[0] & 3;
    if ty == 2 {
        let s = &p[1..];
        let (u4, u5) = (s[4], s[5]);
        if !elrs_crc_ok(p, elrs_crc_init(u4, u5)) {
            return d;
        }
        if !(link.phrase && (link.uid[4] != u4 || link.uid[5] != u5)) {
            link.known = true;
            link.uid4 = u4;
            link.uid5 = u5;
        }
        d.ok = true;
        d.id = format!("{u4:02X}{u5:02X}");
        d.kind = "SYNC".into();
        d.detail = format!("hop {}, nonce {}, rate index {}", s[0], s[1], s[2]);
        return d;
    }
    if !link.known {
        return d;
    }
    let init = elrs_crc_init(link.uid4, link.uid5);
    let Some(nonce) = (0..256u16).find(|&k| elrs_crc_ok(p, init ^ k)) else {
        return d;
    };
    d.ok = true;
    d.id = format!("{:02X}{:02X}", link.uid4, link.uid5);
    d.kind = if ty == 1 { "DATA" } else { "RC or link stats" }.into();
    d.detail = format!("{n} bytes, nonce {nonce}");
    d.encrypted = !link.phrase;
    if link.phrase && ty == 0 {
        let raw = &p[1..];
        let mut ch = [0u32; 4];
        let (mut acc, mut have, mut idx) = (0u32, 0, 0);
        for &b in raw.iter().take(5) {
            acc |= u32::from(b) << have;
            have += 8;
            while have >= 10 && idx < 4 {
                ch[idx] = acc & 1023;
                idx += 1;
                acc >>= 10;
                have -= 10;
            }
        }
        let armed = if n == 8 { p[6] >> 7 & 1 } else { p[0] >> 7 & 1 };
        d.detail = format!(
            "ch1-4 {} {} {} {}, armed {armed}",
            ch[0], ch[1], ch[2], ch[3]
        );
    }
    d
}

/// Builds an 8 or 13 byte OTA frame for the tests and the test signal: byte 0 is `first` (packet type in bits 0 - 1; in the
/// 13 byte frame also the flags above them), `body` fills the bytes up to the CRC, and the CRC is seeded with the link's UID
/// bytes and `nonce`. Nothing here transmits.
pub fn elrs_build(len: usize, first: u8, body: &[u8], uid4: u8, uid5: u8, nonce: u8) -> Vec<u8> {
    let len = if len == 8 { 8 } else { 13 };
    let mut p = vec![0u8; len];
    p[0] = if len == 8 { first & 3 } else { first };
    let n = body.len().min(if len == 8 { 6 } else { 10 });
    p[1..1 + n].copy_from_slice(&body[..n]);
    let init = elrs_crc_init(uid4, uid5) ^ u16::from(nonce);
    if len == 8 {
        let c = elrs_crc(14, ELRS_CRC14_POLY, &p[..7], init);
        p[0] |= ((c >> 8) << 2) as u8;
        p[7] = c as u8;
    } else {
        let c = elrs_crc(16, ELRS_CRC16_POLY, &p[..11], init);
        p[11] = c as u8;
        p[12] = (c >> 8) as u8;
    }
    p
}

/// The bytes of four 10 bit RC channels, packed from the lowest bit (the layout `elrs_parse` reads).
pub fn elrs_pack_channels(ch: [u16; 4]) -> [u8; 5] {
    let mut acc = 0u64;
    for (i, &c) in ch.iter().enumerate() {
        acc |= u64::from(c & 1023) << (10 * i);
    }
    core::array::from_fn(|i| (acc >> (8 * i)) as u8)
}
