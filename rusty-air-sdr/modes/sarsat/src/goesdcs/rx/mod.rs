// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GOES / Meteosat DCS receiver (port of `core/src/goesdcs/goesdcs_live.cpp`).
//!
//! * Scanner: averaged 4096-point spectra of the whole band (about 0.08 s each), a local noise floor, carrier lines that persist
//!   for three spectra (the data sidebands of a stronger carrier are not taken).
//! * Slot (up to 8): one followed carrier, mixed to 0 Hz and CIC-decimated to 9.6 kHz; a carrier loop with a decision-directed
//!   detector (the carrier is half way between the +-60 degree states); data = the quadrature part. Five bit rate / coding
//!   hypotheses with eight bit phases each search for the alternating preamble and the frame sync; the candidates' addresses are
//!   BCH checked and the one with the fewest corrections takes the carrier; then the characters until EOT.

use super::proto::{self, DcsMessage, Plan};
use crate::util::{Cic4, FftBox, nth, parabolic};
use rusty_air_sdr_core::{
    Complex32, Decode, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use std::f64::consts::PI;

mod baseband;
mod receiver_impl;

use receiver_impl::*;

const SLOT_RATE: f64 = 9600.0;
const MAX_SLOTS: usize = 8;
const PHASES: usize = 8;
const HYPS: [(u32, bool); 5] = [
    (100, true),
    (300, true),
    (1200, true),
    (1200, false),
    (300, false),
];
const NHYP: usize = 5;
const PLAT_MAX: usize = 300;
const CS: usize = 8192;
/// Bits a candidate keeps while the others collect their addresses.
const CAND_KEEP: usize = 31 + 12 * 31 + 64;

#[derive(Clone, Default)]
struct Track {
    t_prev: f64,
    t_next: f64,
    hist: u64,
    nb: u32,
    cand: bool,
    pol: u8,
    ne: i32,
    bits: Vec<u8>,
    /// Sum of |bit metric| over the candidate's bits: largest on the bit phase that is right.
    strength: f64,
}

struct Slot {
    freq: f64,
    ph: Complex32,
    rot: Complex32,
    renorm: u32,
    cic: Cic4,
    rs: f64,
    theta: f64,
    integ: f64,
    mavg: Complex32,
    acq_left: u32,
    acq_sum: Complex32,
    boxv: [Complex32; 16],
    box_sum: Complex32,
    w_hist: [Complex32; 16],
    box_n: u32,
    reff: f32,
    lost_run: u32,
    ns: u64,
    cs: Vec<f64>,
    tr: Vec<Vec<Track>>,
    state: u8,
    lock_hyp: usize,
    lock_tr: usize,
    pol: u8,
    bps: u32,
    man: bool,
    bits: Vec<u8>,
    snr: f32,
    last_seen: f64,
    born: f64,
    pending: i32,
    addr_word: u32,
    addr_fixed: u32,
}

#[derive(Clone)]
struct Cand {
    f: f64,
    seen: u32,
    snr: f64,
}

#[derive(Clone, Debug)]
pub struct Platform {
    pub address: u32,
    pub count: u32,
    pub channel: i32,
    pub bps: u32,
    pub snr_db: f32,
    pub last_sec: f64,
    pub last: String,
}

pub struct DcsReceiver {
    mode: ModeId,
    rate: f64,
    name: &'static str,
    // scanner
    n: usize,
    m: u32,
    frames: u32,
    fft: FftBox,
    win: Vec<f32>,
    fr: Vec<Complex32>,
    fill: usize,
    acc: Vec<f64>,
    bin_hz: f64,
    cands: Vec<Cand>,
    black: Vec<(f64, f64)>,
    slots: Vec<Slot>,
    // results
    plats: Vec<Platform>,
    ok_n: u64,
    /// The lock: messages with a good CRC, held for a minute of input.
    lock_hold: rusty_air_sdr_core::lock::LockHold,
    bad_n: u64,
    carriers_seen: u64,
    n_in: u64,
    time_sec: f64,
    noise_db: f32,
    centre: f64,
    plan_set: i32,
    thr_db: f64,
    last_text: String,
    dirty: bool,
}
