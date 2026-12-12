// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-T demodulator, after `core/src/dvbt/dvbt_rx.cpp`: blind FFT size and guard interval detection from the cyclic
//! prefix, fractional and integer carrier offset, symbol timing (a PI loop on the cyclic-prefix correlation peak),
//! TPS (differential BPSK, sync word, BCH), the common phase and the sub-sample timing from the continual pilots,
//! channel estimation from the scattered pilots (linear in time over four symbols, windowed sinc in frequency) and
//! the channel decoder of `fec`. Samples at the OFDM rate in, transport packets out.
use super::core::*;
use super::fec::{FecDecoder, FecOut};
use crate::fft::Fft;
use crate::ofdm::{GridInterp, corr, energy, rotate, wrap_half};
use rusty_air_sdr_core::Complex32;
use std::collections::VecDeque;
use std::f64::consts::PI;

/// Direction of the window-step correction.
const WIN_SIGN: f64 = -1.0;

/// What the receiver has found.
#[derive(Clone, Debug, Default)]
pub struct DvbtStatus {
    /// 0 searching, 1 a cyclic prefix found, 2 TPS decoded, 3 transport stream flowing.
    pub level: u8,
    pub params: Option<Params>,
    pub snr_db: f32,
    pub cfo_hz: f64,
    pub clock_ppm: f64,
    pub packets: u64,
    pub rs_failed: u64,
    pub rs_corrected: u64,
    pub cell_id: Option<u16>,
    /// TPS blocks (whole frames) that passed and failed the BCH check since TPS was found.
    pub tps_ok_frames: u64,
    pub tps_bad_frames: u64,
}

struct Held {
    y: Vec<Complex32>,
    abs: u64,
    sym: usize,
    frame: usize,
}

/// Pilot observations of one grid carrier (every third carrier): (absolute symbol, value), newest last.
#[derive(Clone, Default)]
struct GridHist {
    obs: VecDeque<(u64, Complex32)>,
}

pub struct DvbtDemod {
    fs: f64,
    buf: Vec<Complex32>,
    base: i64,
    acq_next: i64,
    // geometry
    state: u8,
    mode: u8,
    gi: u8,
    n: usize,
    g: usize,
    k: usize,
    kc: usize,
    back: usize,
    sym_start: f64,
    timing_acc: f64,
    timing_drift: f64,
    prev_win: Option<i64>,
    win_shift: i64,
    /// Whole-sample steps of the FFT window since the lock, taken out of the carriers as a phase slope.
    win_cum: i64,
    eps: f64,
    phase_acc: f64,
    rho_avg: f64,
    low_run: usize,
    int_shift: i64,
    int_range: i64,
    int_locked: bool,
    int_score: Vec<f64>,
    int_syms: usize,
    prev_raw: Vec<Complex32>,
    agree: (u8, u8, usize),
    abs_sym: u64,
    fft: Option<Fft>,
    fbuf: Vec<Complex32>,
    y: Vec<Complex32>,
    // TPS
    tps_bits: Vec<i8>,
    tps_base: u64,
    prev_tps: Vec<Complex32>,
    prev_cp: Vec<Complex32>,
    prev_valid: bool,
    tps_ok: bool,
    prm: Params,
    frame_start: u64,
    frame_ref_abs: u64,
    frame_ref_idx: usize,
    tps_fail: usize,
    cell_hi: Option<u8>,
    cell_id: Option<u16>,
    // channel
    cum_a: f64,
    prev_cp_eq: Vec<Complex32>,
    grid: Vec<GridHist>,
    held: VecDeque<Held>,
    interp: GridInterp,
    h: Vec<Complex32>,
    grid_now: Vec<Complex32>,
    sigma2: f64,
    sig_pow: f64,
    snr_db: f32,
    roles: Vec<u8>,
    cells: Vec<Complex32>,
    n0: Vec<f32>,
    pub fec: FecDecoder,
    lp: bool,
    /// Partial band (the radio sees only part of the channel): the integer offset is searched over the whole band
    /// and only the TPS is read (no equalisation, no channel decoder).
    narrow: bool,
    /// Partial band: the close continual-pilot pairs' score of every shift (see `narrow`).
    pair_score: Vec<f64>,
    tps_ok_frames: u64,
    tps_bad_frames: u64,
}

mod acquire;
mod equalise_and_decode;
mod narrow;
