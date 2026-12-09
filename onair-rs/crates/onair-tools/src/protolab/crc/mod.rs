// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Protocol Lab: CRC models and the search for the CRC of an unknown
//! protocol: the catalogue first, then simple sums, then the difference
//! method of CRC RevEng (for messages of equal length the init and xorout
//! cancel in m1 ^ m2, so the polynomial can be solved from the packets
//! alone).

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::sync::OnceLock;

mod models;
mod search;

pub use models::crc_compute;
use models::{fast_crc, m, mask_of, models, name_of, read_crc, reflect, starts_for};
pub use search::search_crc;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CrcModel {
    pub name: &'static str,
    pub width: u32,
    pub poly: u32,
    pub init: u32,
    pub refin: bool,
    pub refout: bool,
    pub xorout: u32,
}

pub const CRC_CATALOG: &[CrcModel] = &[
    m("CRC-8", 8, 0x07, 0x00, false, 0x00),
    m("CRC-8/CDMA2000", 8, 0x9B, 0xFF, false, 0x00),
    m("CRC-8/DARC", 8, 0x39, 0x00, true, 0x00),
    m("CRC-8/DVB-S2", 8, 0xD5, 0x00, false, 0x00),
    m("CRC-8/EBU", 8, 0x1D, 0xFF, true, 0x00),
    m("CRC-8/I-CODE", 8, 0x1D, 0xFD, false, 0x00),
    m("CRC-8/ITU", 8, 0x07, 0x00, false, 0x55),
    m("CRC-8/MAXIM (Dallas 1-Wire)", 8, 0x31, 0x00, true, 0x00),
    m("CRC-8/ROHC", 8, 0x07, 0xFF, true, 0x00),
    m("CRC-8/WCDMA", 8, 0x9B, 0x00, true, 0x00),
    m("CRC-8/SAE-J1850", 8, 0x1D, 0xFF, false, 0xFF),
    m("CRC-8/AUTOSAR", 8, 0x2F, 0xFF, false, 0xFF),
    m("CRC-8/BLUETOOTH", 8, 0xA7, 0x00, true, 0x00),
    m(
        "CRC-8/NRSC-5 (poly 0x31, init 0xFF)",
        8,
        0x31,
        0xFF,
        false,
        0x00,
    ),
    m("CRC-8 (poly 0x31, init 0)", 8, 0x31, 0x00, false, 0x00),
    m("CRC-16/ARC", 16, 0x8005, 0x0000, true, 0x0000),
    m("CRC-16/CCITT-FALSE", 16, 0x1021, 0xFFFF, false, 0x0000),
    m("CRC-16/XMODEM", 16, 0x1021, 0x0000, false, 0x0000),
    m(
        "CRC-16/KERMIT (CCITT-TRUE)",
        16,
        0x1021,
        0x0000,
        true,
        0x0000,
    ),
    m(
        "CRC-16/X-25 (HDLC, PPP FCS)",
        16,
        0x1021,
        0xFFFF,
        true,
        0xFFFF,
    ),
    m("CRC-16/GENIBUS", 16, 0x1021, 0xFFFF, false, 0xFFFF),
    m("CRC-16/AUG-CCITT", 16, 0x1021, 0x1D0F, false, 0x0000),
    m("CRC-16/MODBUS", 16, 0x8005, 0xFFFF, true, 0x0000),
    m("CRC-16/USB", 16, 0x8005, 0xFFFF, true, 0xFFFF),
    m("CRC-16/MAXIM", 16, 0x8005, 0x0000, true, 0xFFFF),
    m("CRC-16/DNP", 16, 0x3D65, 0x0000, true, 0xFFFF),
    m(
        "CRC-16/EN-13757 (wM-Bus)",
        16,
        0x3D65,
        0x0000,
        false,
        0xFFFF,
    ),
    m("CRC-16/T10-DIF", 16, 0x8BB7, 0x0000, false, 0x0000),
    m("CRC-16/TELEDISK", 16, 0xA097, 0x0000, false, 0x0000),
    m("CRC-16/CDMA2000", 16, 0xC867, 0xFFFF, false, 0x0000),
    m("CRC-16/DECT-X", 16, 0x0589, 0x0000, false, 0x0000),
    m("CRC-16/DECT-R", 16, 0x0589, 0x0000, false, 0x0001),
    m("CRC-16/MCRF4XX", 16, 0x1021, 0xFFFF, true, 0x0000),
    m("CRC-16/RIELLO", 16, 0x1021, 0xB2AA, true, 0x0000),
    m("CRC-16/TMS37157", 16, 0x1021, 0x89EC, true, 0x0000),
    m("CRC-16/ISO-IEC-14443-3-A", 16, 0x1021, 0xC6C6, true, 0x0000),
    m("CRC-16/DDS-110", 16, 0x8005, 0x800D, false, 0x0000),
    m("CRC-16/BUYPASS", 16, 0x8005, 0x0000, false, 0x0000),
    m("CRC-16/CMS", 16, 0x8005, 0xFFFF, false, 0x0000),
    m(
        "CRC-32/ISO-HDLC (Ethernet, zip)",
        32,
        0x04C1_1DB7,
        0xFFFF_FFFF,
        true,
        0xFFFF_FFFF,
    ),
    m(
        "CRC-32/BZIP2",
        32,
        0x04C1_1DB7,
        0xFFFF_FFFF,
        false,
        0xFFFF_FFFF,
    ),
    m("CRC-32/MPEG-2", 32, 0x04C1_1DB7, 0xFFFF_FFFF, false, 0),
    m(
        "CRC-32C (Castagnoli)",
        32,
        0x1EDC_6F41,
        0xFFFF_FFFF,
        true,
        0xFFFF_FFFF,
    ),
    m("CRC-32/JAMCRC", 32, 0x04C1_1DB7, 0xFFFF_FFFF, true, 0),
    m(
        "CRC-32/POSIX (cksum)",
        32,
        0x04C1_1DB7,
        0,
        false,
        0xFFFF_FFFF,
    ),
    m("CRC-32/XFER", 32, 0x0000_00AF, 0, false, 0),
    m("CRC-32D", 32, 0xA833_982B, 0xFFFF_FFFF, true, 0xFFFF_FFFF),
    m("CRC-32Q", 32, 0x8141_41AB, 0, false, 0),
];

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct CrcHit {
    /// The catalogue name, or "CRC-16/unnamed".
    pub name: String,
    pub width: u32,
    pub poly: u32,
    pub init: u32,
    pub xorout: u32,
    pub refin: bool,
    pub refout: bool,
    /// Byte order of the CRC value in the packet.
    pub crc_big_endian: bool,
    /// The first covered byte (0: the first byte of the packet, sync included).
    pub data_start: usize,
    /// Bytes after the CRC.
    pub end_slack: usize,
    /// Bytes the CRC covers (in the first packet that has it).
    pub covered_bytes: usize,
    pub matches: usize,
    pub total: usize,
    /// A plain sum or XOR, not a CRC.
    pub is_checksum: bool,
}

#[derive(Debug, Clone)]
pub struct CrcOptions {
    pub generic: bool,
    pub max_start: usize,
    pub max_slack: usize,
    pub min_packets: usize,
    pub min_width: u32,
}

#[derive(Clone, Copy)]
struct Geo {
    w: u32,
    d: usize,
    s: usize,
    be: bool,
}

/// A catalogue model with its table, for the fast search.
struct Fast {
    m: CrcModel,
    tab: [u32; 256],
    init_reg: u32,
}

#[cfg(test)]
mod tests;
