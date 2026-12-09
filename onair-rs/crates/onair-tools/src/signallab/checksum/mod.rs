// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Stage 5b: the checksum catalogue (Rocksoft-model CRCs, Fletcher, plain
//! sums) and the search that finds a checksum in the frames: every coverage
//! start, every checksum position, both bit orders inside the bytes, both
//! byte orders of the stored value and both polarities. A hit needs most
//! frames to agree and the covered data to vary.

use super::Bits;
use super::linecode::invert;
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;
use std::sync::OnceLock;

mod search;

pub use search::{checksum, find_checksums, pack_bytes};
use search::{crc, sum};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum CheckKind {
    Crc,
    Fletcher16,
    Sum8,
    Xor8,
    Sum16,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CheckAlgo {
    pub name: &'static str,
    pub kind: CheckKind,
    pub width: u32,
    pub poly: u32,
    pub init: u32,
    pub refin: bool,
    pub refout: bool,
    pub xorout: u32,
    /// The value over "123456789" (the catalogue self-test).
    pub check: u32,
}

pub const CHECK_ALGOS: &[CheckAlgo] = &[
    crc("CRC-8", 8, 0x07, 0x00, false, 0x00, 0xF4),
    crc("CRC-8/MAXIM-DOW", 8, 0x31, 0x00, true, 0x00, 0xA1),
    crc("CRC-8/SAE-J1850", 8, 0x1D, 0xFF, false, 0xFF, 0x4B),
    crc("CRC-8/DVB-S2", 8, 0xD5, 0x00, false, 0x00, 0xBC),
    crc("CRC-8/AUTOSAR", 8, 0x2F, 0xFF, false, 0xFF, 0xDF),
    crc("CRC-8/WCDMA", 8, 0x9B, 0x00, true, 0x00, 0x25),
    crc(
        "CRC-16/IBM-3740 (CCITT-FALSE)",
        16,
        0x1021,
        0xFFFF,
        false,
        0x0000,
        0x29B1,
    ),
    crc("CRC-16/XMODEM", 16, 0x1021, 0x0000, false, 0x0000, 0x31C3),
    crc("CRC-16/KERMIT", 16, 0x1021, 0x0000, true, 0x0000, 0x2189),
    crc(
        "CRC-16/IBM-SDLC (X-25)",
        16,
        0x1021,
        0xFFFF,
        true,
        0xFFFF,
        0x906E,
    ),
    crc("CRC-16/GENIBUS", 16, 0x1021, 0xFFFF, false, 0xFFFF, 0xD64E),
    crc("CRC-16/MCRF4XX", 16, 0x1021, 0xFFFF, true, 0x0000, 0x6F91),
    crc("CRC-16/ARC", 16, 0x8005, 0x0000, true, 0x0000, 0xBB3D),
    crc("CRC-16/MODBUS", 16, 0x8005, 0xFFFF, true, 0x0000, 0x4B37),
    crc("CRC-16/USB", 16, 0x8005, 0xFFFF, true, 0xFFFF, 0xB4C8),
    crc(
        "CRC-16/UMTS (BUYPASS)",
        16,
        0x8005,
        0x0000,
        false,
        0x0000,
        0xFEE8,
    ),
    crc("CRC-16/DNP", 16, 0x3D65, 0x0000, true, 0xFFFF, 0xEA82),
    crc("CRC-16/EN-13757", 16, 0x3D65, 0x0000, false, 0xFFFF, 0xC2B7),
    crc(
        "CRC-32/ISO-HDLC",
        32,
        0x04C1_1DB7,
        0xFFFF_FFFF,
        true,
        0xFFFF_FFFF,
        0xCBF4_3926,
    ),
    crc(
        "CRC-32/BZIP2",
        32,
        0x04C1_1DB7,
        0xFFFF_FFFF,
        false,
        0xFFFF_FFFF,
        0xFC89_1918,
    ),
    crc(
        "CRC-32/MPEG-2",
        32,
        0x04C1_1DB7,
        0xFFFF_FFFF,
        false,
        0,
        0x0376_E6E7,
    ),
    crc(
        "CRC-32/CKSUM",
        32,
        0x04C1_1DB7,
        0,
        false,
        0xFFFF_FFFF,
        0x765E_7680,
    ),
    crc(
        "CRC-32C (ISCSI)",
        32,
        0x1EDC_6F41,
        0xFFFF_FFFF,
        true,
        0xFFFF_FFFF,
        0xE306_9283,
    ),
    sum("Fletcher-16", CheckKind::Fletcher16, 16, 0x1EDE),
    sum("Sum-8", CheckKind::Sum8, 8, 0xDD),
    sum("XOR-8", CheckKind::Xor8, 8, 0x31),
    sum("Sum-16", CheckKind::Sum16, 16, 0x01DD),
];

/// A running checksum: feed bytes, read the value at any point.
#[derive(Clone)]
struct Run {
    a: &'static CheckAlgo,
    tab: &'static [u32; 256],
    reg: u32,
    s1: u32,
    s2: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct ChecksumHit {
    /// Index into [`CHECK_ALGOS`].
    pub algo: usize,
    /// Bits from the frame start, or from the sync word's start when it
    /// covers the sync word.
    pub cover_start: usize,
    pub covers_sync: bool,
    /// The checksum starts here, bits from the frame start (fixed length).
    pub cover_end: usize,
    /// Bit order inside bytes.
    pub lsb_first: bool,
    /// The frames were inverted.
    pub inverted: bool,
    /// The stored value's low byte comes first.
    pub little_endian: bool,
    /// Variable-length frames: the checksum is at the end, `tail_bits` before it.
    pub length_from_end: bool,
    pub tail_bits: usize,
    pub matched: usize,
    pub tested: usize,
}

#[cfg(test)]
mod tests;
