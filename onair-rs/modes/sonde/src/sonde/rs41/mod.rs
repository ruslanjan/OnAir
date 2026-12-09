// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Vaisala RS41: frame decoder from hard symbols, and the frame builder for the test signal.
//! Facts (frame layout, whitening mask, CRC, RS code, field positions, temperature / humidity formulas) are from rs1729/RS
//! (demod/mod/rs41mod.c, rs41/rs41ptu.c, demod/mod/bch_ecc_mod.c).
//!
//! On air: 4800 bit/s GFSK, a 320 bit preamble of alternating bits, then the frame, each byte LSB first, every byte XORed with a
//! 64 byte mask. 320 byte frame (518 when byte 0x38 is 0xF0): header 8, RS parity 2 x 24, frame type, blocks (id, length, data,
//! CRC-16 LE). Two interleaved RS(255,231) codewords: even data bytes from 0x38 form codeword 1, odd ones codeword 2.

use super::bits::*;
use super::{geo, rs};

mod rs41_impl;

pub use rs41_impl::*;

pub const FRAME_LEN: usize = 320;
pub const FRAME_LEN_EXT: usize = 518;
pub const CAL_FRAMES: usize = 51;

pub const MASK: [u8; 64] = [
    0x96, 0x83, 0x3E, 0x51, 0xB1, 0x49, 0x08, 0x98, 0x32, 0x05, 0x59, 0x0E, 0xF9, 0x44, 0xC6, 0x26,
    0x21, 0x60, 0xC2, 0xEA, 0x79, 0x5D, 0x6D, 0xA1, 0x54, 0x69, 0x47, 0x0C, 0xDC, 0xE8, 0x5C, 0xF1,
    0xF7, 0x76, 0x82, 0x7F, 0x07, 0x99, 0xA2, 0x2C, 0x93, 0x7C, 0x30, 0x63, 0xF5, 0x10, 0x2E, 0x61,
    0xD0, 0xBC, 0xB4, 0xB6, 0x06, 0xAA, 0xF4, 0x23, 0x78, 0x6E, 0x3B, 0xAE, 0xBF, 0x7B, 0x4C, 0xC1,
];
const HEADER: [u8; 8] = [0x86, 0x35, 0xF4, 0x40, 0x93, 0xDF, 0x1A, 0x60];

const OF_RF1: usize = 61;
const OF_RF2: usize = 65;
const OF_CO1: usize = 77;
const OF_CALT1: usize = 89;
const OF_CALH: usize = 117;

struct TCal {
    rf1: f64,
    rf2: f64,
    co: [f64; 3],
    ca: [f64; 3],
    cal_h0: f64,
}

const RH_A0: f64 = 7.5;
const RH_T1: f64 = -20.0;
const RH_T2: f64 = -40.0;

pub struct Rs41 {
    sr: u64,
    hdr: u64,
    collecting: bool,
    inverted: bool,
    bit_count: usize,
    want_bits: usize,
    cur: u8,
    frame: Vec<u8>,
    last_time: f64,
    serial: String,
    cal: Vec<u8>,
    chk: [bool; CAL_FRAMES],
    cal_done: usize,
    freq_hz: f64,
    kill_s: Option<i32>,
    sgp: bool,
}

const TF1: u32 = 132630;
const TF2: u32 = 193349;
const HF1: u32 = 464547;
const HF2: u32 = 532098;

#[cfg(test)]
mod tests;
