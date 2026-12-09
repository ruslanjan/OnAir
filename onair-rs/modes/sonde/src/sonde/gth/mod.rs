// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Chinese GTH family (HT03G-1U / GTH3 / GTH6, and the CF-06-AH frame of the same layout) and the Lockheed Martin LMS6-1680
//! (Sippican MK2A telemetry).
//!
//! GTH: 2400 baud GFSK, 109 byte frames: preamble AA x5, sync 2D D4 63, 101 data bytes, bits LSB first, CRC-16 (reflected 0x1021,
//! start 0) over the 97 bytes after the sync, GPS position as little endian 32 bit floats in radians. CF-06-AH: marked by AA AA
//! at bytes 10 and 11, a CRC-16 (0x1021 MSB first) over bytes 12..51, int32 position. Facts from zilog80's RS (cf06ht03mod.c).
//! LMS6-1680: UART 8N1 at 9616 baud, GPS subframe 24 52 54 with a CRC-16 (0x1021, start 0) over the frame before it; facts from
//! rs1729/RS mk2a/mk2a_lms1680.c. Validated on simulated frames only.

use super::bits::*;
use super::extra::{uart, utc_today};

mod lms6;

pub use lms6::*;

const FRAME_LEN: usize = 109;
const OFS: usize = 5;
const HEAD: [u8; 8] = [0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0x2D, 0xD4, 0x63];
const DATA_BITS: usize = (FRAME_LEN - 8) * 8;

pub struct Gth {
    hdr: u64,
    word: u64,
    run: bool,
    inv: bool,
    bits: Vec<u8>,
}

// ---------------------------------------------------------------- LMS6-1680

const LMS_BAUD: f64 = 9616.0;
const LMS_B60: f64 = 11930464.0 / 90.0;
const P_ID: usize = 4;
const P_FRAME: usize = 6;
const P_TOW: usize = 10;
const P_LAT: usize = 0x12;
const P_LON: usize = 0x16;
const P_ALT: usize = 0x1A;
const P_VE: usize = 0x1E;
const P_VN: usize = 0x21;
const P_VU: usize = 0x24;
const P_FULLID: usize = 0x32;

pub struct Lms6 {
    bit_idx: u32,
    byte: u8,
    stream: Vec<u8>,
    full_id: u32,
}

#[cfg(test)]
mod tests;
