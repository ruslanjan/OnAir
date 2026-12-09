// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Meteor-M LRPT, the layers above the Viterbi decoder (port of core/src/meteor/meteor_proto.cpp):
//! VCDU (892 bytes) -> M_PDU (882 bytes, first header pointer) -> space packets -> MSU-MR packets of
//! APID 64 - 69: a time stamp, the MCU number, the quality factor, then 14 8x8 blocks coded as baseline
//! JPEG (standard luminance Huffman tables, the DC predictor restarting in each packet, the standard
//! quantisation table scaled by the quality factor) -> a strip of 8 lines by 112 pixels.

use std::f64::consts::PI;
use std::sync::LazyLock;

mod decode_image_packet;

pub use decode_image_packet::*;

pub const VCDU_BYTES: usize = 892;
pub const MPDU_DATA: usize = 882;
pub const IMAGE_WIDTH: usize = 1568;
pub const MCU_PER_PACKET: usize = 14;
pub const MCU_PER_LINE: usize = 196;
pub const FIRST_APID: u16 = 64;
pub const NUM_CHANNELS: usize = 6;
pub const INTER_BRANCHES: usize = 36;
pub const INTER_DELAY: usize = 2048;
pub const MARKER_STRIDE: usize = 80;
pub const MARKER: u8 = 0x27;

pub struct Vcdu<'a> {
    pub scid: u32,
    pub vcid: usize,
    pub counter: u32,
    pub fhp: usize,
    pub data: &'a [u8],
}

// ------------------------------------------------------------------ JPEG pieces
const ZZ: [usize; 64] = [
    0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48, 41, 34, 27, 20,
    13, 6, 7, 14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51, 58, 59,
    52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
];
const Q50: [u8; 64] = [
    16, 11, 10, 16, 24, 40, 51, 61, 12, 12, 14, 19, 26, 58, 60, 55, 14, 13, 16, 24, 40, 57, 69, 56,
    14, 17, 22, 29, 51, 87, 80, 62, 18, 22, 37, 56, 68, 109, 103, 77, 24, 35, 55, 64, 81, 104, 113,
    92, 49, 64, 78, 87, 103, 121, 120, 101, 72, 92, 95, 98, 112, 100, 103, 99,
];
const DC_BITS: [u8; 16] = [0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0];
const DC_VALS: [u8; 12] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
const AC_BITS: [u8; 16] = [0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d];
const AC_VALS: [u8; 162] = [
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
    0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xa1, 0x08, 0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0,
    0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28,
    0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
    0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
    0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
    0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7,
    0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5,
    0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2,
    0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa,
];

struct Huff {
    maxcode: [i32; 17],
    mincode: [i32; 17],
    valptr: [i32; 17],
    vals: Vec<u8>,
    code: [u16; 256],
    len: [u8; 256],
}

static DC: LazyLock<Huff> = LazyLock::new(|| Huff::new(&DC_BITS, &DC_VALS));
static AC: LazyLock<Huff> = LazyLock::new(|| Huff::new(&AC_BITS, &AC_VALS));
static COS: LazyLock<[f32; 64]> = LazyLock::new(|| {
    let mut t = [0f32; 64];
    for x in 0..8 {
        for u in 0..8 {
            let cu = if u > 0 { 1.0 } else { 0.5f64.sqrt() };
            t[x * 8 + u] = (cu * ((2 * x + 1) as f64 * u as f64 * PI / 16.0).cos() * 0.5) as f32;
        }
    }
    t
});

struct BitReader<'a> {
    p: &'a [u8],
    pos: usize,
    over: bool,
}

#[derive(Default)]
struct BitWriter {
    out: Vec<u8>,
    acc: u32,
    n: u32,
}

pub struct McuStrip {
    pub mcu: usize,
    pub q: i32,
    pub day: u32,
    pub ms: u32,
    pub px: [[u8; MCU_PER_PACKET * 8]; 8],
}

/// The picture row (strip of 8 lines) of each image packet, by the on-board time once the time of a
/// row is known, else by the block positions and the shared counter (43 packets a row).
#[derive(Clone, Debug)]
pub struct StripRows {
    cur: i64,
    last_seq: i32,
    last_pos: [i32; NUM_CHANNELS],
    row_start_ms: i64,
    row_ms: f64,
}

#[cfg(test)]
mod tests;
