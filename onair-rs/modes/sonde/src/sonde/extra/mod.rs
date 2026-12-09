// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Decoders and frame builders for iMet-1 / iMet-4 (Bell 202 AFSK, UART), iMet-54 (4800 baud UART, Hamming(8,4) with a block
//! interleaver, soft decisions), Meisei iMS-100 (biphase-S, BCH(46,34)) and MRZ (MP3-H1, Manchester).
//! Protocol knowledge from zilog80's RS demodulators (github.com/rs1729/RS, GPL-3.0); the code is our own.
//! Validated on simulated signals only.

use super::bits::*;
use super::geo;

mod imet;
mod imet54;
mod meisei;

pub use imet::*;
pub use imet54::*;
pub use meisei::*;

#[derive(PartialEq, Clone, Copy)]
enum UState {
    Hunt,
    Start,
    Data,
    Stop,
}

pub struct Imet {
    state: UState,
    ones: u32,
    bit: u32,
    byte: u8,
    buf: [u8; 64],
    pos: usize,
    fix: Fix,
    have_fix: bool,
}

const MRZ_PAT: u64 = 0x99999999999AA & ((1 << 44) - 1);
const MRZ_MASK: u64 = (1 << 44) - 1;

pub struct Mrz {
    sync: u64,
    bits: Vec<u8>,
    run: bool,
    inv: bool,
    phase: usize,
    pair: [u8; 2],
    soft_pair: [f32; 2],
    cfg_c: Option<u32>,
    cfg_d: Option<u32>,
    last: i64,
    /// NTC and ADC calibration words of config sub-frames 0..5, and which of them arrived.
    cal: [f32; 6],
    cal_seen: u32,
    cfg_t: f64,
    t_push: f64,
}

/// Test-signal calibration of the MRZ NTC (10 kOhm at 25 C, B = 3450 K): R0, B, offset, and an ADC polynomial (identity).
pub const MRZ_TEST_CAL: [f32; 6] = [0.094_324_31, 3450.0, 0.0, 0.0, 1.0, 0.0];

const CHASE: usize = 6;

pub struct Imet54 {
    hdr: u64,
    pat: u64,
    run: bool,
    inv: bool,
    bits: Vec<f32>,
    realign: bool,
    cw: [u8; 16],
}

// ---------------------------------------------------------------- Meisei iMS-100

const MEISEI_GEN: u64 = (1 << 12) | (1 << 10) | (1 << 8) | (1 << 5) | (1 << 4) | (1 << 3) | 1;
const SYNC0: u64 = 0b101010101011010100101011001101001100101011001101;
const SYNC1: u64 = 0b110011001101001101001101010100101010110010101010;

pub struct Meisei {
    hdr: u64,
    run: bool,
    raw: Vec<u8>,
    which: u8,
    inv: bool,
    syn: [u32; 46],
    cfg: [f32; 64],
    sn: i64,
    cnt: i64,
    ms: i64,
    hh: i64,
    mm: i64,
    date: i64,
    cfg_t: f64,
    t_push: f64,
    pos: Option<(f64, f64, f64)>,
    v_h: f64,
    v_d: f64,
    v_u: f64,
}

#[cfg(test)]
mod tests;
