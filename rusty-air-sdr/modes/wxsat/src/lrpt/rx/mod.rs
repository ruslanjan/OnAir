// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Meteor-M LRPT receiver (port of core/src/meteor/meteor_rx.cpp).
//!
//! Mixed to 0 Hz and decimated to 3 - 5 samples a symbol; a coarse carrier search (for OQPSK the two
//! lines of the squared signal, else the raised-cosine shape fitted to the averaged spectrum); root
//! raised cosine (alpha 0.6), Gardner timing with cubic interpolation, a Costas loop whose frequency is
//! handed to the mixer (Doppler), soft symbols. QPSK 72k (N2), OQPSK 72k with NRZ-M (N2-3, N2-4) or
//! OQPSK 80k with NRZ-M, sync markers and the 36 x 2048 convolutional interleaver; automatic tries them
//! in turn. The phase ambiguity is settled with the encoded sync word, then Viterbi, frames,
//! Reed-Solomon (conventional basis), packets and the JPEG-coded MSU-MR strips.

use super::proto::*;
use crate::apt::parse_bool;
use crate::ccsds::{self, PacketDemux, Viterbi, xform};
use crate::util::{Picture, finite, sat8};
use rusty_air_sdr_core::{Complex32, Error, ImageOut, ModeId, Param, Receiver, Result, RxOutput, RxStatus};
use rustfft::FftPlanner;
use rustfft::num_complex::Complex64;
use std::f64::consts::PI;

mod ambiguity_search;
mod fir;
mod got_frame;
mod line_sample;

use fir::*;

pub const ID: ModeId = ModeId("meteor_m_lrpt");
pub const RATE: f64 = 288_000.0;

const ALPHA: f64 = 0.6;
const PUB_SEC: f64 = 0.25;
const HAND_OVER: f64 = 0.003;
const HIST: usize = 4096;
const ACQ_LOG2: u32 = 10;
const ACQ_N: usize = 1 << ACQ_LOG2;
const ACQ_BLOCKS: usize = 48;
const LINE_HOLD: f64 = 300.0;
const LINE_HOLD_SEC: f64 = 1.0;
const ASM_ERR: u32 = 10;
const LINE_BN: f64 = 0.002;
const LINE_KP: f64 = 0.25;
const NARROW_BN: f64 = 0.002;
const NARROW_KP: f64 = 0.25;
const LINE_N: usize = 1 << 15;
const MAX_ROWS: usize = 1000;
const FRAME_SYMS: usize = 8192;

pub const VIEWS: [&str; 12] = [
    "automatic",
    "123",
    "125",
    "1",
    "2",
    "3",
    "4",
    "5",
    "6",
    "124",
    "vegetation",
    "avhrr221",
];

#[derive(Clone, Debug)]
struct Fir {
    h: Vec<f32>,
    buf: Vec<Complex32>,
    n: usize,
    pos: usize,
    d: usize,
    ph: usize,
}

pub struct LrptReceiver {
    pub rate: f64,
    mod_setting: u8,
    md: u8,
    rs: f64,
    oqpsk: bool,
    diff: bool,
    inter: bool,
    // front end
    rot: Complex64,
    step: Complex64,
    coarse_hz: f64,
    fd: f64,
    sps: f64,
    lpf: Fir,
    rrc: Fir,
    hist: Vec<Complex32>,
    h_n: i64,
    tau: f64,
    sps_est: f64,
    theta: f64,
    omega: f64,
    alpha: f64,
    beta: f64,
    kp: f64,
    ki: f64,
    amp: f32,
    prev_i: f32,
    prev_q: f32,
    n_sym: i64,
    lock_avg: f32,
    var_avg: f32,
    m2: f64,
    m4: f64,
    coarse_done: bool,
    acq_buf: Vec<Complex32>,
    psd: Vec<f32>,
    acq_blocks: usize,
    ln_z: Vec<Complex32>,
    ln_tries: u32,
    ln_start: i64,
    hold_sym: i64,
    line_hz: f64,
    line_hold: bool,
    narrowed: bool,
    // chain
    diff_prev_a: i32,
    diff_prev_b: i32,
    mk_ring: Vec<i8>,
    mk_n: i64,
    mk_last: i64,
    mk_lock: bool,
    mk_t: usize,
    mk_pos: usize,
    mk_bad: u32,
    mk_err: u32,
    mk_pair: u8,
    mk_pair_buf: i8,
    deint: Vec<i8>,
    de_j: i64,
    de_half: u8,
    de_first: i8,
    skip_to_marker: bool,
    pairs: Vec<i8>,
    pairs_since: usize,
    search_lock: bool,
    xt: usize,
    raw_t: Option<usize>,
    slip: bool,
    held_b: i8,
    bad_run: u32,
    nrzm_prev: u8,
    vit: Viterbi,
    sr: u32,
    in_frame: bool,
    inv: bool,
    frame_lock: bool,
    frame_bits: usize,
    misses: u32,
    frame: Vec<u8>,
    since_frame: i64,
    last_good: f64,
    last_asm: f64,
    mod_start: f64,
    lock_lost: f64,
    demux: Vec<PacketDemux>,
    // picture
    pic: Picture,
    ch_packets: [u64; NUM_CHANNELS],
    rows: StripRows,
    view: String,
    // counters
    n_in: i64,
    next_report: i64,
    pub frames_ok: u64,
    pub frames_bad: u64,
    rs_corrected: u64,
    packets: u64,
    scid: Option<u32>,
    last_q: i32,
    power: f64,
    n_power: u64,
    level_db: f32,
}

const MOD_CHOICES: [&str; 4] = ["automatic", "oqpsk72", "qpsk72", "oqpsk80"];
