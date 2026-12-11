// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Argos receiver (port of `ArgosReceiver` in `core/src/argos/argos_rx.cpp`). Two links, picked from the tuning or by hand:
//!
//! * uplink, 401.650 MHz: burst finder at 128 kHz (4096 point spectra, a line well over the median bin that was not there a moment
//!   ago, or a weaker line in the same bin in 3 blocks in a row), the PTT-A2 demodulator, the message fields and a per-platform list
//!   of burst frequencies (the Doppler and drift curve). Bursts with another modulation are counted, not decoded.
//! * downlink, 465.9875 MHz: carrier acquisition on the squared signal within +-14 kHz, a squaring loop that follows the Doppler,
//!   400 bit/s Manchester bits, HDLC deframing three ways (NRZ, inverted, NRZI) with the FCS.

use super::demod::demod_uplink_burst;
use super::proto::{A2Message, HdlcDeframer, hex, parse_a2};
use crate::util::{FftBox, nth, parabolic};
use rusty_air_sdr_core::{
    Complex32, Decode, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use std::collections::VecDeque;
use std::f64::consts::PI;

mod block;
mod data_block;

type Cd = num_complex::Complex<f64>;

/// The receiver's input rate (the C++ burst finder's rate).
pub const RATE: f64 = 128_000.0;
const RING: usize = 262_144;
const BLOCK: usize = 4096;
const WEAK_LINE: f32 = 8.0;
const DL: f64 = 64_000.0;
const ACQ_N: usize = 8192;
const ACQ_AVG: u32 = 4;
/// Line over the median of the squared spectrum that locks (the C++ uses 40; noise alone stays under about 6).
const ACQ_THRESHOLD: f32 = 20.0;
/// Coherence of the squared signal over 0.25 s under which the loop counts as lost (the C++ uses 0.15, which drops a lock
/// below about 10 dB C/N in 2.4 kHz; noise alone gives about 0.01).
const COH_MIN: f64 = 0.06;
const SPB: usize = 160;
const LOOP_HZ: f64 = 60.0;
const PTT_MAX: usize = 200;
const FREQ_MAX: usize = 64;

#[derive(Clone, Debug)]
pub struct Ptt {
    pub id: u32,
    pub id_hex: String,
    pub count: u32,
    pub last_data: String,
    pub freq: Vec<(f64, f64)>,
    pub drift_hz_per_min: f64,
}

pub struct ArgosReceiver {
    mode: ModeId,
    link_set: u8,
    link: u8,
    dial: Hz,
    // uplink
    ring: Vec<Complex32>,
    n128: u64,
    win: Vec<f32>,
    fft: FftBox,
    buf: Vec<Complex32>,
    bg: Vec<f32>,
    warm: u32,
    active: bool,
    miss: u32,
    dets: u32,
    cand_run: u32,
    cand_pk: usize,
    cand_start: u64,
    first_block_start: u64,
    peaks: Vec<f64>,
    peak_snr: f32,
    peak_level: f32,
    // downlink
    half: Option<Complex32>,
    n64: u64,
    locked: bool,
    acq_buf: Vec<Complex32>,
    acq_mag: Vec<f32>,
    acq_half: Vec<f32>,
    acq_count: u32,
    acq_fft: FftBox,
    acq_win: Vec<f32>,
    th: f64,
    om: f64,
    coh_sum: Cd,
    coh_mag: f64,
    coh_n: u32,
    bad_win: u32,
    blk: Vec<Cd>,
    alpha_prev: f64,
    have_alpha: bool,
    sb: VecDeque<f32>,
    sb_base: u64,
    bit_pos: f64,
    prev_bit: u8,
    dfr: [HdlcDeframer; 3],
    dl_cnr_db: f32,
    dl_bits: u64,
    dl_coding: i32,
    // results
    ptts: Vec<Ptt>,
    bursts: u64,
    other_bursts: u64,
    blocks_ok: u64,
    blocks_bad: u64,
    cfo_hz: f64,
    snr_db: f32,
    level_db: f32,
    last_text: String,
    dirty: bool,
}
