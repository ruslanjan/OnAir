// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! PilotAware P3i packet: the 24 byte payload and the radio frame around it (port of `core/src/p3i/p3i_proto.cpp`).
//!
//! Facts (all from the public SoftRF source, software/firmware/source/SoftRF/src/protocol/radio/P3I.{h,cpp} and
//! driver/radio/radiolib.cpp, Copyright (C) 2017-2026 Linar Yusupov, GPL-3.0-or-later; the CRC-8 table is from
//! libraries/CRC/lib_crc.cpp, Lammert Bies): 869.525 MHz, 2-FSK 38.4 kbit/s, deviation 10 kHz. Frame: preamble 0xAA...,
//! sync b4 2b, net ID (4 bytes, 0), length 0x18, CRC seed 0x71, 24 payload bytes each XORed with a fixed 58 byte pattern,
//! CRC-8 (x^8+x^2+x+1, seeded 0x71) over the 24 whitened bytes. Payload: '$', ICAO 24 bit, longitude float32, latitude
//! float32, altitude uint16 (metres, GNSS), track uint16 (degrees), 4 sequencer bytes, speed uint16 (knots), aircraft type
//! byte, XOR of all 24 bytes = 0. No vertical speed is sent; the aircraft type numbering is not public, so the raw byte is shown.

pub const PAYLOAD: usize = 24;
/// Bytes after the sync word: net ID, length, seed, payload, CRC.
pub const AFTER_SYNC: usize = 4 + 1 + 1 + PAYLOAD + 1;
pub const BIT_RATE: f64 = 38400.0;
pub const DEVIATION_HZ: f64 = 10000.0;
pub const SYNC: [u8; 2] = [0xb4, 0x2b];
pub const SEED: u8 = 0x71;
pub const LEN: u8 = 0x18;

const WHITE: [u8; 56] = [
    0x05, 0xb4, 0x05, 0xae, 0x14, 0xda, 0xbf, 0x83, 0xc4, 0x04, 0xb2, 0x04, 0xd6, 0x4d, 0x87, 0xe2,
    0x01, 0xa3, 0x26, 0xac, 0xbb, 0x63, 0xf1, 0x01, 0xca, 0x07, 0xbd, 0xaf, 0x60, 0xc8, 0x12, 0xed,
    0x04, 0xbc, 0xf6, 0x12, 0x2c, 0x01, 0xd9, 0x04, 0xb1, 0xd5, 0x03, 0xab, 0x06, 0xcf, 0x08, 0xe6,
    0xf2, 0x07, 0xd0, 0x12, 0xc2, 0x09, 0x34, 0x20,
];

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Packet {
    pub icao: u32,
    pub lat: f64,
    pub lon: f64,
    pub alt_m: u32,
    pub track_deg: u32,
    pub speed_kt: u32,
    pub ac_type: u8,
    pub msd: [u8; 4],
}

/// CRC-8, polynomial 0x07, MSB first, from `c`.
pub fn crc8(d: &[u8], mut c: u8) -> u8 {
    for &b in d {
        c ^= b;
        for _ in 0..8 {
            c = if c & 0x80 != 0 {
                (c << 1) ^ 0x07
            } else {
                c << 1
            };
        }
    }
    c
}

/// The 24 payload bytes (not whitened) to a packet: false-y (None) when the checks fail.
pub fn parse_payload(p: &[u8]) -> Option<Packet> {
    if p.len() < PAYLOAD || p[..PAYLOAD].iter().fold(0u8, |a, &b| a ^ b) != 0 || p[0] != b'$' {
        return None;
    }
    let f = |i: usize| f32::from_le_bytes([p[i], p[i + 1], p[i + 2], p[i + 3]]);
    let (lon, lat) = (f(4), f(8));
    if !lon.is_finite() || !lat.is_finite() || lat.abs() > 90.0 || lon.abs() > 180.0 {
        return None;
    }
    let u16le = |i: usize| u32::from(p[i]) | u32::from(p[i + 1]) << 8;
    Some(Packet {
        icao: u32::from(p[1]) | u32::from(p[2]) << 8 | u32::from(p[3]) << 16,
        lat: f64::from(lat),
        lon: f64::from(lon),
        alt_m: u16le(12),
        track_deg: u16le(14),
        msd: [p[16], p[17], p[18], p[19]],
        speed_kt: u16le(20),
        ac_type: p[22],
    })
}

pub fn build_payload(a: &Packet) -> [u8; PAYLOAD] {
    let mut p = [0u8; PAYLOAD];
    p[0] = b'$';
    p[1..4].copy_from_slice(&a.icao.to_le_bytes()[..3]);
    p[4..8].copy_from_slice(&(a.lon as f32).to_le_bytes());
    p[8..12].copy_from_slice(&(a.lat as f32).to_le_bytes());
    p[12..14].copy_from_slice(&(a.alt_m as u16).to_le_bytes());
    p[14..16].copy_from_slice(&(a.track_deg as u16).to_le_bytes());
    p[16..20].copy_from_slice(&a.msd);
    p[20..22].copy_from_slice(&(a.speed_kt as u16).to_le_bytes());
    p[22] = a.ac_type;
    p[23] = p[..23].iter().fold(0, |x, &b| x ^ b);
    p
}

/// The 31 bytes after the sync word to a packet.
pub fn parse_frame(f: &[u8]) -> Option<Packet> {
    if f.len() < AFTER_SYNC || f[..4] != [0; 4] || f[4] != LEN || f[5] != SEED {
        return None;
    }
    if crc8(&f[6..6 + PAYLOAD], SEED) != f[6 + PAYLOAD] {
        return None;
    }
    let mut p = [0u8; PAYLOAD];
    for i in 0..PAYLOAD {
        p[i] = f[6 + i] ^ WHITE[i];
    }
    parse_payload(&p)
}

pub fn build_frame(a: &Packet) -> [u8; AFTER_SYNC] {
    let mut f = [0u8; AFTER_SYNC];
    f[4] = LEN;
    f[5] = SEED;
    let p = build_payload(a);
    for i in 0..PAYLOAD {
        f[6 + i] = p[i] ^ WHITE[i];
    }
    f[6 + PAYLOAD] = crc8(&f[6..6 + PAYLOAD], SEED);
    f
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn public_example_and_round_trip() {
        // the example packet of the public source (icao=374780, lon 38.9, lat 56.5, alt 138, type 0x1f)
        let ex = [
            0x24, 0x80, 0x47, 0x37, 0x9a, 0x99, 0x1b, 0x42, 0x00, 0x00, 0x62, 0x42, 0x8a, 0x00, 0,
            0, 0, 0, 0, 0, 0, 0, 0x1f, 0x3b,
        ];
        let p = parse_payload(&ex).unwrap();
        assert_eq!((p.icao, p.alt_m, p.ac_type), (0x374780, 138, 0x1f));
        assert!((p.lon - 38.9).abs() < 1e-4 && (p.lat - 56.5).abs() < 1e-4);
        let q = Packet {
            icao: 0xABCDEF,
            lat: -33.5,
            lon: 151.25,
            alt_m: 300,
            track_deg: 180,
            speed_kt: 120,
            ac_type: 3,
            msd: [0xf, 5, 0, 0],
        };
        let mut f = build_frame(&q);
        assert_eq!(parse_frame(&f), Some(q));
        f[10] ^= 1;
        assert!(parse_frame(&f).is_none());
        assert_eq!(crc8(b"123456789", 0), 0xF4);
    }
}
