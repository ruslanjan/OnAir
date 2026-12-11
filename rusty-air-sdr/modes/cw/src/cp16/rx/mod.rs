// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! CP16 receiver (port of core/src/cp16/cp16_rx.cpp) on 8 kHz complex samples centred on the dial: upper sideband
//! carriers at +f, lower sideband at -f. Every second the last 20 s are measured again:
//!   carriers  a 4096-point spectrum averaged over the window; the comb of 16 equally spaced lines (5 .. 30 Hz) that
//!             stands out most against the gaps between its lines; a comb below 0 Hz is a lower sideband signal
//!   rows      each carrier through a box filter one spacing long, the edges of all 16 envelopes, and the period
//!             (25 .. 500 ms) and phase in which they line up best; the longest period that lines up is taken
//! Each row is then the mean of the box-filtered carriers over the row, scaled between the blank and the inked level:
//! that is the picture. Characters are read from every 16 rows after the first inked row against the glyphs, at the
//! alignment and the comb arrangement (the outer columns of a glyph are often blank) that fit best.

use super::proto::{self, CARRIERS, CELL_ROWS, ROWS};
use crate::common::FftPlan;
use rusty_air_sdr_core::Complex32;
use std::collections::VecDeque;
use std::f64::consts::PI;

pub const FS: f64 = 8000.0;
const N: usize = 4096;
const BIN: f64 = FS / N as f64;
const HIST_SEC: f64 = 32.0;
const WIN_SEC: f64 = 20.0;
const FIRST_SEC: f64 = 5.0;
const EVERY_SEC: f64 = 1.0;
const STEP: usize = 4;
/// the comb can sit this many carriers off (the built-in Latin glyphs light only the middle columns)
const MAX_SHIFT: i32 = 8;
const POS: usize = CARRIERS + 2 * MAX_SHIFT as usize;
const NUM_ARR: usize = 2 * MAX_SHIFT as usize + 1;
const COMB_MIN: f32 = 0.12;
const TIME_RATIO: f32 = 6.0;
const CONC_MIN: f64 = 0.25;
pub const SURE: f32 = 0.62;
pub const SURE_MARGIN: f32 = 0.03;
pub const SHOW: f32 = 0.40;
const BIG: usize = 1 << 16;

fn arr_shift(a: usize) -> i32 {
    // 0, -1, 1, -2, 2, ...
    let k = a.div_ceil(2) as i32;
    if a % 2 == 1 { -k } else { k }
}

#[derive(Clone)]
pub struct Row {
    pub serial: u64,
    pub t: f64,
    v: [f32; POS],
    d: [f32; POS],
}

/// A character read.
#[derive(Debug, Clone)]
pub struct Char {
    pub ch: char,
    pub score: f32,
    pub margin: f32,
    pub sure: bool,
    pub time_sec: f64,
    /// a gap of a cell or more before it
    pub space_before: bool,
}

pub struct Cp16Rx {
    hist: Vec<Complex32>,
    hist_start: i64,
    next_est: i64,
    fft: FftPlan,
    big: FftPlan,
    win: Vec<f32>,
    a: Vec<f32>,
    pub comb_ok: bool,
    pub time_ok: bool,
    lost: u32,
    pub comb_f: f64,
    pub comb_d: f64,
    pub lsb: bool,
    pub period: f64,
    row_at: f64,
    row_serial: u64,
    rows: VecDeque<Row>,
    levels: VecDeque<f32>,
    n0: f32,
    a1: f32,
    pub snr_db: f32,
    read_ptr: u64,
    last_end: u64,
    any_char: bool,
    pub arr: usize,
    arr_fixed: bool,
    arr_score: [f64; NUM_ARR],
    arr_votes: u32,
    /// new picture rows (16 dots 0 .. 255 each)
    pub picture: Vec<[u8; CARRIERS]>,
    pub chars: Vec<Char>,
    pub events: Vec<String>,
}

impl Default for Cp16Rx {
    fn default() -> Self {
        Self::new()
    }
}

mod cp16_rx;
mod cp16_rx_best_start;

use cp16_rx_best_start::*;
