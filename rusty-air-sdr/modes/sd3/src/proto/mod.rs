// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The layers above the demodulator of the table links, in both directions so the test signals are built with the code that
//! checks them (port of core/src/sd3/sd3_proto.cpp): frames with Reed-Solomon and the randomiser, AOS / TM frame ids, space
//! packets across M_PDU zones, the CRCs, GVAR blocks, and the frames of the UHF cubesats (Geoscan, Lucky-7, Spino).
//!
//! Frame layouts, sync words, scramblers and the GVAR format are taken from SatDump's plugins goes_support, gk2a_support,
//! cubesat_support, spacex_support and resources/pipelines (https://github.com/SatDump/SatDump, GPL-3.0, Copyright Aang23 and
//! contributors). Written for RustyAirSDR; see THIRD_PARTY.md.

use crate::links::Link;
use crate::rs::Rs;
use rusty_air_sdr_mode_wxsat::ccsds::pn_xor;
use std::sync::LazyLock;

mod aos_demux;
mod gvar_build_frame;

pub use aos_demux::*;
pub use gvar_build_frame::*;

// ------------------------------------------------------------------ AOS M_PDU -> space packets

/// One space packet.
#[derive(Clone, Debug, Default)]
pub struct Packet {
    pub apid: u16,
    pub seq_flag: u8,
    pub seq: u16,
    pub sec_hdr: bool,
    /// The whole packet, the 6 byte header first.
    pub raw: Vec<u8>,
}

/// AOS M_PDU to space packets, one per virtual channel. The CADU: sync word 4, VCDU header 6, first header pointer 2, then
/// `mpdu` data bytes.
#[derive(Clone, Debug)]
pub struct AosDemux {
    mpdu: usize,
    sec_extends: bool,
    buf: Vec<u8>,
    have: bool,
    last_count: Option<u32>,
    pub dropped: u64,
}

const MAX_PACKET: usize = 70_000;

// ------------------------------------------------------------------ GVAR

pub const GVAR_BYTES: usize = 32786;
pub const GVAR_VIS_WIDTH: usize = 20944;
pub const GVAR_IR_WIDTH: usize = 5236;
pub const GVAR_LINES: usize = 1354;
/// The 64-bit GVAR sync word (SatDump gvar_deframer.h).
pub const GVAR_SYNC: u64 = 0x1BE7_D01F_BF80_FFFE;
/// The 10-bit words after the three headers.
const GVAR_DATA_WORDS: usize = (GVAR_BYTES - (8 + 30 * 3)) / 5 * 4;

static GVAR_TAB: LazyLock<Vec<u8>> = LazyLock::new(|| {
    let mut t = vec![0u8; GVAR_BYTES];
    let mut sh: u16 = 0b101_0011_1011_0101;
    let (mut cur, mut have, mut oo) = (0u8, 0, 0usize);
    for i in 0..262_288 {
        let out = ((sh >> 14) ^ (sh >> 7)) & 1;
        sh = (sh << 1) | out;
        if i >= 10032 {
            cur = (cur << 1) | out as u8;
            have += 1;
            if have == 8 {
                if oo < t.len() {
                    t[oo] = cur;
                }
                oo += 1;
                have = 0;
            }
        }
    }
    t
});

/// The block header.
#[derive(Clone, Copy, Debug, Default)]
pub struct GvarBlock {
    pub id: u8,
    pub word_size: u8,
    pub word_count: u16,
    pub count: u16,
    pub crc_ok: bool,
}

// ------------------------------------------------------------------ UHF cubesats

pub const GEOSCAN_DATA: usize = 66;
pub const LUCKY7_BITS: usize = 312;

static PN9: LazyLock<Vec<u8>> = LazyLock::new(|| {
    let mut t = vec![0u8; 1024];
    let mut b: u16 = 0x1FF;
    for i in 0..8192 {
        let bit = (b & 1) as u8;
        let x = (b & 1) ^ ((b >> 5) & 1);
        b = if x != 0 { (b >> 1) | 0x0100 } else { b >> 1 };
        t[i >> 3] |= bit << (i & 7);
    }
    t
});

const SI4462: [u8; 64] = [
    0x87, 0xb8, 0x59, 0xb7, 0xa1, 0xcc, 0x24, 0x57, 0x5e, 0x4b, 0x9c, 0x0e, 0xe9, 0xea, 0x50, 0x2a,
    0xbe, 0xb4, 0x1b, 0xb6, 0xb0, 0x5d, 0xf1, 0xe6, 0x9a, 0xe3, 0x45, 0xfd, 0x2c, 0x53, 0x18, 0x0c,
    0xca, 0xc9, 0xfb, 0x49, 0x37, 0xe5, 0xa8, 0x51, 0x3b, 0x2f, 0x61, 0xaa, 0x72, 0x18, 0x84, 0x02,
    0x23, 0x23, 0xab, 0x63, 0x89, 0x51, 0xb3, 0xe7, 0x8b, 0x72, 0x90, 0x4c, 0xe8, 0xfb, 0xc1, 0xff,
];

/// Spino frames: the sync word, a 16 byte header, a 16-bit little endian size, the body and a CRC-16 CCITT (from 0, little endian).
#[derive(Clone, Debug, Default)]
pub struct SpinoDeframer {
    sr: u32,
    inside: bool,
    bit: u32,
    by: u8,
    f: Vec<u8>,
    pub bad: u64,
}

#[cfg(test)]
mod tests;
