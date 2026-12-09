// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DECT (cordless telephones, 1880 - 1900 MHz in Europe): the parts every base station broadcasts in the clear.
//! Port of `core/include/dect2/dect/dect_proto.h`. Receive only.
//!
//! Ten carriers 1.728 MHz apart (carrier n at 1897.344 - 1.728 n MHz), 1.152 Mbit/s GFSK, a frame of 10 ms with 24
//! slots. A full slot starts with the S-field (16 preamble bits then a 16-bit sync word: 0xE98A from a base station
//! (RFP), 0x1675 from a handset (PP)), then the 64-bit A-field: an 8-bit header (tail type TA 3 bits, Q1, BA 3 bits,
//! Q2), 40 tail bits and a 16-bit CRC over the first 48. The B-field (voice or data, scrambled, and encrypted once a
//! call has keys) is not decoded. EN 300 175-3.

/// Bit rate, bit/s.
pub const BIT_RATE: f64 = 1_152_000.0;
/// Centre of carrier 0 of the European band, MHz.
pub const CARRIER0_MHZ: f64 = 1897.344;
/// Carrier spacing, MHz.
pub const SPACING_MHZ: f64 = 1.728;
/// Carriers of the European band.
pub const CARRIERS: usize = 10;
/// Slots per frame.
pub const SLOTS: usize = 24;
/// Frame length, s.
pub const FRAME_SEC: f64 = 0.010;
/// Preamble and sync word of a base station (RFP), first bit sent = most significant.
pub const SYNC_RFP: u32 = 0xAAAA_E98A;
/// Preamble and sync word of a handset (PP).
pub const SYNC_PP: u32 = 0x5555_1675;

/// Centre of carrier `n` of the European band, MHz.
pub fn carrier_mhz_eu(n: usize) -> f64 {
    CARRIER0_MHZ - SPACING_MHZ * n as f64
}

/// A regional band. Every DECT carrier sits on one raster, 1.728 MHz apart (EN 300 175-2 clause 5.2 and annex F).
/// A band lists the carriers whose whole 1.728 MHz channel lies inside the allocation; carrier n of a band counts
/// from 0 at its first entry (the ETSI carrier number is not used: it differs per RF band).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Band {
    /// Short code.
    pub id: &'static str,
    /// For the user.
    pub name: &'static str,
    /// Centre of carrier 0, MHz.
    pub first_mhz: f64,
    /// +1: carriers go up from carrier 0, -1: down (Europe counts down from 1897.344).
    pub dir: i32,
    pub count: usize,
}

/// The regional bands (Korea, Taiwan, Japan and China are not listed: EN 300 175-2 gives no carrier plan for them).
pub const BANDS: [Band; 5] = [
    Band {
        id: "eu",
        name: "Europe 1880-1900 MHz",
        first_mhz: CARRIER0_MHZ,
        dir: -1,
        count: 10,
    },
    Band {
        id: "us",
        name: "US / Canada 1920-1930 MHz (DECT 6.0)",
        first_mhz: 1881.792 + 23.0 * SPACING_MHZ,
        dir: 1,
        count: 5,
    },
    Band {
        id: "br",
        name: "Brazil 1910-1920 MHz",
        first_mhz: 1881.792 + 17.0 * SPACING_MHZ,
        dir: 1,
        count: 5,
    },
    Band {
        id: "la",
        name: "Latin America 1910-1930 MHz",
        first_mhz: 1881.792 + 17.0 * SPACING_MHZ,
        dir: 1,
        count: 11,
    },
    Band {
        id: "us900",
        name: "US ISM 902-928 MHz (DECT in ISM)",
        first_mhz: 903.744,
        dir: 1,
        count: 14,
    },
];

/// Centre of carrier `n` of band `b`, MHz.
pub fn carrier_mhz(b: usize, n: usize) -> f64 {
    let x = &BANDS[b.min(BANDS.len() - 1)];
    x.first_mhz + f64::from(x.dir) * SPACING_MHZ * n as f64
}

/// The carrier of band `b` whose centre is within 0.2 carrier spacings of `mhz`.
pub fn carrier_of(b: usize, mhz: f64) -> Option<usize> {
    let x = BANDS.get(b)?;
    let v = f64::from(x.dir) * (mhz - x.first_mhz) / SPACING_MHZ;
    if !v.is_finite() {
        return None;
    }
    let n = v.round();
    if n >= 0.0 && (n as usize) < x.count && (v - n).abs() < 0.2 {
        Some(n as usize)
    } else {
        None
    }
}

/// The first band that has a carrier at `mhz`: (band, carrier).
pub fn band_of(mhz: f64) -> Option<(usize, usize)> {
    (0..BANDS.len()).find_map(|b| carrier_of(b, mhz).map(|n| (b, n)))
}

/// The A-field CRC: x^16 + x^10 + x^8 + x^7 + x^3 + 1 over 48 bits (first bit sent = bit 47), register from zero.
pub fn rcrc(v48: u64) -> u16 {
    let mut reg: u16 = 0;
    for i in (0..48).rev() {
        let fb = ((reg >> 15) & 1) as u64 ^ ((v48 >> i) & 1);
        reg <<= 1;
        if fb != 0 {
            reg ^= 0x0589;
        }
    }
    reg
}

/// Tail types (TA).
pub const TA_CT0: u8 = 0;
pub const TA_CT1: u8 = 1;
pub const TA_NT: u8 = 2;
pub const TA_NT_CL: u8 = 3;
pub const TA_QT: u8 = 4;
pub const TA_ESCAPE: u8 = 5;
pub const TA_MT: u8 = 6;
pub const TA_PT: u8 = 7;

/// Name of a tail type.
pub fn tail_name(ta: u8) -> &'static str {
    const N: [&str; 8] = [
        "Ct (data 0)",
        "Ct (data 1)",
        "Nt (identity)",
        "Nt (connectionless)",
        "Qt (system info)",
        "escape",
        "Mt (MAC control)",
        "Pt (paging)",
    ];
    N[usize::from(ta & 7)]
}

/// One A-field.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct AField {
    /// The 64 bits, first bit sent = bit 63.
    pub raw: u64,
    pub ta: u8,
    pub q1: u8,
    pub ba: u8,
    pub q2: u8,
    /// 40 bits.
    pub tail: u64,
    pub crc: u16,
    /// The CRC agrees (as sent or complemented).
    pub crc_ok: bool,
    /// ...and it was the complemented one.
    pub crc_inverted: bool,
}

/// Splits 64 A-field bits and checks the CRC.
pub fn parse_afield(raw: u64) -> AField {
    let c = rcrc(raw >> 16);
    let crc = (raw & 0xFFFF) as u16;
    let crc_ok = c == crc || !c == crc;
    AField {
        raw,
        ta: ((raw >> 61) & 7) as u8,
        q1: ((raw >> 60) & 1) as u8,
        ba: ((raw >> 57) & 7) as u8,
        q2: ((raw >> 56) & 1) as u8,
        tail: (raw >> 16) & 0xFF_FFFF_FFFF,
        crc,
        crc_ok,
        crc_inverted: crc_ok && c != crc,
    }
}

/// Builds an A-field with a correct CRC (the generator and tests); `inverted`: the complemented CRC.
pub fn make_afield(ta: u8, q1: u8, ba: u8, q2: u8, tail40: u64, inverted: bool) -> u64 {
    let head = (u64::from(ta & 7) << 5)
        | (u64::from(q1 & 1) << 4)
        | (u64::from(ba & 7) << 1)
        | u64::from(q2 & 1);
    let v48 = (head << 40) | (tail40 & 0xFF_FFFF_FFFF);
    let mut c = rcrc(v48);
    if inverted {
        c = !c;
    }
    (v48 << 16) | u64::from(c)
}

/// The base station identity (RFPI, 40 bits) carried by Nt: the E bit, the PARI (3-bit access rights class, then for
/// class A the 16-bit manufacturer code EMC and the 17-bit fixed part number FPN) and the 3-bit RPN (EN 300 175-6
/// clause 5).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Rfpi {
    pub value: u64,
    /// The E bit: more than one system shares this PARI.
    pub e: bool,
    /// Access rights class (0 = A, residential).
    pub arc: u8,
    /// Manufacturer code (class A).
    pub emc: Option<u16>,
    /// Fixed part number (class A).
    pub fpn: Option<u32>,
    /// Radio fixed part number (class A: the base station of a multi-cell system).
    pub rpn: Option<u8>,
}

/// Splits an RFPI.
pub fn rfpi_of(tail40: u64) -> Rfpi {
    let v = tail40 & 0xFF_FFFF_FFFF;
    let arc = ((v >> 36) & 7) as u8;
    let a = arc == 0;
    Rfpi {
        value: v,
        e: (v >> 39) & 1 != 0,
        arc,
        emc: a.then_some(((v >> 20) & 0xFFFF) as u16),
        fpn: a.then_some(((v >> 3) & 0x1FFFF) as u32),
        rpn: a.then_some((v & 7) as u8),
    }
}

/// Letter of an access rights class.
pub fn arc_name(arc: u8) -> &'static str {
    ["A", "B", "C", "D", "E", "F", "G", "H"][usize::from(arc & 7)]
}

/// 40 bits as ten hex digits.
pub fn hex40(v: u64) -> String {
    format!("{:010X}", v & 0xFF_FFFF_FFFF)
}
