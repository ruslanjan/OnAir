// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! One Inmarsat-C channel, samples to messages (port of the channel part of inmc_rx.cpp).
//! Chain: mix the channel to 0 Hz, 3-stage CIC decimator to about 96 ksps (r1), carrier search by squaring and an FFT (the squared
//! BPSK signal has a line at twice the carrier offset), carrier mixer driven by a Costas loop, root raised cosine matched filter that
//! also decimates to about 9.6 ksps (r2), Gardner timing with a cubic interpolator, soft symbols. Frames are found by their 128
//! unique-word symbols, which also give the polarity (and repair one carrier slip inside a frame); then deinterleave, Viterbi,
//! descramble and the packet parser.

use super::code::{self, COLS, FRAME_SYMS, ROWS, SYMBOL_RATE, UW};
use super::pkt::{FrameParser, Message};
use crate::util::FftF;
use rusty_air_sdr_core::Complex32 as C;
use std::f64::consts::PI;

mod chan;
mod search;

const ACQ_N: usize = 32768;
const UW_TOLERANCE: usize = 30;
const RING: usize = 16384;
const CARRIER_BN_HZ: f64 = 15.0;
pub const MAX_CFO_HZ: f64 = 20000.0;
const TIMING_KP: f64 = 0.012;
const TIMING_KI: f64 = 0.00002;

struct Search {
    n: usize,
    fft: FftF,
    win: Vec<f32>,
    pw: Vec<f32>,
    blocks: u32,
}

/// What the channel reports.
#[derive(Clone, Debug, Default)]
pub struct ChanStats {
    pub frames_found: u64,
    pub frames_ok: u64,
    pub frames_bad: u64,
    pub uw_errors_avg: f32,
    pub symbol_error_rate: f32,
    pub polarity_slips: u64,
    pub frame_number: u32,
}

pub struct Chan {
    pub rate: f64,
    pub offset_hz: f64,
    pub age_sec: f64,
    pub since_good: f64,
    pub parser: FrameParser,
    pub stats: ChanStats,
    d1: usize,
    m: usize,
    r1: f64,
    sps_r1: f64,
    ts_nom: f64,
    nco: (f64, f64),
    nco_step: (f64, f64),
    nco_count: u32,
    ci: [[u64; 2]; 3],
    cz: [[u64; 2]; 3],
    cic_count: usize,
    cic_scale: f32,
    taps: Vec<f32>,
    hist: Vec<C>,
    hpos: usize,
    mcount: usize,
    pub acquired: bool,
    pub carrier_lock: bool,
    phase: f64,
    w_sym: f64,
    lock_ema: f64,
    since_lock: f64,
    acq: Vec<C>,
    acq_n: usize,
    long_search: Search,
    short_search: Search,
    ztmp: Vec<C>,
    ybuf: [C; 32],
    n2: i64,
    next_pos: f64,
    ts: f64,
    prev_sym: C,
    agc_pow: f32,
    soft: Vec<f32>,
    hard: Vec<u8>,
    sc: i64,
    m2: f64,
    m4: f64,
    tracking: bool,
    last_end: i64,
    misses: u32,
    best_err: usize,
    best_end: i64,
    best_rev: bool,
    best_slip: usize,
    esn0: f64,
    have_snr: bool,
    pub frame_lock: bool,
    consec_bad: u32,
    frame_buf: Vec<f32>,
    /// messages completed since the last call of take_done
    done: Vec<Message>,
}
