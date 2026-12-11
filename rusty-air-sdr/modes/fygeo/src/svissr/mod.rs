// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! FY-2 S-VISSR (port of the S-VISSR parts of core/src/fygeo: fygeo_proto.cpp, fygeo_rx.cpp and
//! fygeo_gen.cpp; the layout follows SatDump, GPL-3.0, see THIRD_PARTY.md).
//!
//! BPSK 660 ksym/s, differential NRZ-M (a 1 changes the level), no error correction. A frame is a 10000
//! bit PN preamble (15 bit LFSR, x^15 + x^14 + 1) and 354848 bits (44356 bytes) scrambled by the
//! continuation of the same PN sequence (odd bytes inverted). A frame is one scan line: IR1 - IR3 (8
//! bit), IR4 (10 bit) and four lines of VIS (6 bit); the line counter is at bytes 67 and 68.
//!
//! Receiver: the BPSK demodulator (demod.rs), NRZ-M bits, a free-running copy of the PN generator
//! that joins the stream when it stops agreeing with it; when it holds the sync window and the 10000
//! bits behind agree with the preamble (bit error ratio at most 0.42), the frame behind is collected,
//! descrambled and written into five pictures (IR1 .. IR4, and VIS at half resolution). The bit error
//! ratio comes from the known preamble and from the zero spare field of the frame.

use crate::demod::{Demod, Mod};
use crate::util::{PulseTable, Rng};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ImageOut, ModeId, Param, Receiver, Result, RxOutput,
    RxStatus,
};
use std::f64::consts::PI;
use std::sync::OnceLock;

mod svissr_gen;
mod svissr_receiver;

pub use svissr_gen::*;

pub const ID: ModeId = ModeId("fy_2_s_vissr");
pub const RATE: f64 = 2_400_000.0;
pub const SYM_RATE: f64 = 660e3;
pub const FRAME_BYTES: usize = 44356;
pub const FRAME_BITS: usize = 354_848;
pub const PREAMBLE: usize = 10000;
pub const IR_WIDTH: usize = 2291;
pub const VIS_WIDTH: usize = 9160;
pub const MAX_LINES: usize = 2501;
pub const MARKER: u64 = 0b0100101110111011101110011001100110010101010101010111111111111111;
pub const PN_SEED: u64 = 0b011001110011111;
const IR_BLOCK_BITS: usize = 20408;
const VIS_BLOCK_BITS: usize = 57060;
const IR4_BIT: usize = 329_874;
const VIS_BASE: usize = IR_BLOCK_BITS * 4;
const SPARE: std::ops::RangeInclusive<usize> = 2114..=2292;
const MAX_SIDE: usize = 2048;
const CHANNELS: [&str; 5] = [
    "IR1 10.8 um",
    "IR2 12 um",
    "IR3 6.75 um",
    "IR4 3.75 um",
    "VIS 0.725 um (half resolution)",
];

/// One scan line of a clear frame: IR1 .. IR4 (8 bit, `IR_WIDTH` each) and four VIS lines.
pub struct Line {
    pub ir: [Vec<u8>; 4],
    pub vis: [Vec<u8>; 4],
}

// ------------------------------------------------------------------------------- generator

/// The S-VISSR test signal: `lines` scan lines from `first_line` on, again and again.
pub struct SvissrGen {
    pulse: PulseTable,
    syms: std::collections::VecDeque<f32>,
    ring: [f32; 64],
    sym_n: i64,
    out_n: i64,
    step: f64,
    scale: f64,
    sigma: f32,
    phase: f64,
    dph: f64,
    rng: Rng,
    level: f32,
    first_line: usize,
    lines: usize,
    line: usize,
    pub frames: u64,
}

// ------------------------------------------------------------------------------- receiver

/// One of the five pictures being built.
struct Pic {
    w: usize,
    h: usize,
    pix: Vec<u8>,
    rows: usize,
    max_row: Option<usize>,
    dirty: bool,
}

pub struct SvissrReceiver {
    rate: f64,
    dem: Demod,
    syms: Vec<(f32, f32)>,
    prev_re: Option<f32>,
    hist: Vec<u8>,
    hist_pos: usize,
    pn: u64,
    raw_sh: u64,
    pn_count: i32,
    collecting: bool,
    collected: usize,
    frame: Vec<u8>,
    bits_locked: i64,
    last_pre_ber: f64,
    line_buf: Line,
    pics: Option<Vec<Pic>>,
    pic_no: u32,
    last_line: Option<usize>,
    first_line: usize,
    lines_in_pic: usize,
    pub ok: u64,
    pub bad: u64,
    pub syncs: u64,
    pub rejected: u64,
    pub usable: u64,
    ber_pre: f64,
    ber_data: f64,
    pub line: Option<usize>,
    n_in: u64,
    next_pub: u64,
    last_ok_at: u64,
    pending: Vec<Decode>,
}

#[cfg(test)]
mod tests;
