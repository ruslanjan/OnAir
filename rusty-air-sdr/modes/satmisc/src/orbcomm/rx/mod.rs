// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Orbcomm subscriber downlink receiver (port of `core/src/orbcomm/orbcomm_rx.cpp`): decodes up to two downlinks in the
//! passband at once.
//!
//! A spectrum of the input (Hann, about 60 Hz bins, averaged, smoothed over 5 kHz) finds the downlinks: peaks 4 dB over
//! the median floor, narrower than 15 kHz (the APT weather satellites nearby are wider), inside 137.15 - 137.85 MHz when
//! the tuned frequency is known. Each downlink gets a decoder: mixed to 0 Hz, filtered and decimated in two steps to
//! about 50 kHz, the carrier from the square of the signal (SDPSK is a BPSK at +-1200 Hz: the square holds two lines
//! 4800 Hz apart), then a fine mixer steered by a frequency locked loop on the differential phase, AGC, the RRC matched
//! filter, a symbol clock with interpolation, differential detection, the sync word search in both polarities, 12-byte
//! packets with their Fletcher checksum, 600-byte frames. A decoder without frames for some seconds lets its downlink go.

use super::*;
use crate::common::{FwdFft, clean, db, hann};
use num_complex::Complex64;
use rusty_air_sdr_core::{
    Complex32, Decode, Hz, ModeId, Param, Receiver, RxOutput, RxStatus, TableOut, TextOut,
};
use std::collections::{BTreeMap, VecDeque};
use std::f64::consts::PI;

mod acquire;
mod dec_default;
mod orbcomm_rx_receiver;
mod packet;

use dec_default::*;

pub const CHANNELS: usize = 2;
const HIST: usize = 256;
const ACQ_FFT: usize = 2048;
const ACQ_BLOCKS: usize = 4;
const ACQ_N: usize = ACQ_FFT * ACQ_BLOCKS;
const PUB_SEC: f64 = 0.5;
const HOUSE: u64 = 4096;
const ID: ModeId = ModeId("orbcomm");

/// Decimating FIR on a doubled ring.
#[derive(Clone, Default)]
struct Fir {
    h: Vec<f32>,
    buf: Vec<Complex32>,
    pos: usize,
    d: usize,
    ph: usize,
}

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug, Default)]
pub enum DecState {
    #[default]
    Free,
    Acquiring,
    Tracking,
    Locked,
}

#[derive(Clone)]
struct Dec {
    state: DecState,
    fc: f64,
    rot_a: Complex64,
    step_a: Complex64,
    rot_n: u32,
    fa: Option<Fir>,
    fb: Fir,
    rrc: Fir,
    fd: f64,
    ph_b: f64,
    acq: Vec<Complex32>,
    attempts: u32,
    tried: Vec<f64>,
    pw: f32,
    sym_pw: f32,
    hist: [Complex32; HIST],
    n_s: i64,
    t_next: f64,
    sps_adj: f64,
    sps_avg: f64,
    y_prev: Complex32,
    have_prev: bool,
    th_avg: f64,
    var: f64,
    win: VecDeque<u8>,
    locked: bool,
    pol: u8,
    pkt_idx: usize,
    bit_count: usize,
    missed: u32,
    bits: [u8; 96],
    sat: i32,
    start_track: f64,
    last_good: f64,
    frames: u64,
    pkt_ok: u64,
    pkt_bad: u64,
    sync_lost: u64,
    level_db: f32,
}

/// What is known about one satellite.
#[derive(Clone, Debug, Default)]
pub struct OrbcommSat {
    pub id: i32,
    pub chan: i32,
    pub freq_hz: f64,
    pub nominal_hz: f64,
    pub doppler_hz: f64,
    pub snr_db: f32,
    pub last_heard: f64,
    pub packets: u64,
    pub bad: u64,
    pub frames: u64,
    pub has_pos: bool,
    pub lat: f64,
    pub lon: f64,
    pub alt_km: f64,
    pub pos_time: f64,
    pub has_elements: bool,
    pub incl_deg: f32,
    pub raan_deg: f32,
    pub arg_lat_deg: f32,
    pub period_min: f32,
    pub downlinks_mhz: Vec<f64>,
    pub uplinks_mhz: Vec<f64>,
    last_pos_decode: f64,
}

/// A decoder's state as shown.
#[derive(Clone, Debug, Default)]
pub struct OrbcommChannel {
    pub state: DecState,
    pub offset_hz: f64,
    pub freq_hz: f64,
    pub doppler_hz: f64,
    pub snr_db: f32,
    pub sat: i32,
    pub clock_ppm: f64,
    pub pkt_ok: u64,
    pub pkt_bad: u64,
    pub frames: u64,
}

pub struct OrbcommRx {
    r: f64,
    center: f64,
    max_ch: usize,
    fs1: f64,
    sps: f64,
    d_a: usize,
    d_b: usize,
    taps_a: Vec<f32>,
    taps_b: Vec<f32>,
    taps_r: Vec<f32>,
    nd: usize,
    dec: [Dec; CHANNELS],
    n_in: u64,
    dbuf: Vec<Complex32>,
    dwork: Vec<Complex32>,
    psd: Vec<f32>,
    win: Vec<f32>,
    dpos: usize,
    dblocks: u64,
    dacc: u32,
    fft_d: FwdFft,
    fft_a: FwdFft,
    black: Vec<(f64, f64)>,
    sats: BTreeMap<i32, OrbcommSat>,
    type_count: [u64; TYPE_SLOTS],
    messages: u64,
    blocks_ok: u64,
    blocks_bad: u64,
    msg_parts: BTreeMap<i32, (String, u8)>,
    next_pub: u64,
    level: f64,
    // output gathered between process calls
    decodes: Vec<Decode>,
    log: String,
}
