// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Meteosat HRDCP receiver (port of `core/src/goesdcs/hrdcp_live.cpp`).
//!
//! * Scanner: averaged spectra (about 60 Hz bins); the 2 s carrier that opens every message is a line over the noise.
//! * Slot (up to 6): one message, mixed to 0 Hz and CIC-decimated to 9.6 kHz. The carrier frequency from the carrier (lag
//!   products on a 16-sample average), a root raised cosine matched filter, the preamble and marker found by correlation in six
//!   pieces (phase, frequency, level, timing), then offset QPSK with a carrier loop and a Gardner timing loop, soft Viterbi, the
//!   Reed-Solomon frames and the CRC. A message is output only with every frame decoded and the CRC good.

use super::ccsds::Viterbi;
use super::hrdcp_proto::{self as hp, Decoded};
use super::proto::{self, DcsMessage, Plan};
use crate::util::{Cic4, FftBox, nth, parabolic};
use rusty_air_sdr_core::{
    Complex32, Decode, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use std::f64::consts::PI;

mod finish;
mod interp;
mod receiver_impl;

use interp::*;

type Cd = num_complex::Complex<f64>;

const SLOT_RATE: f64 = 9600.0;
const MAX_SLOTS: usize = 6;
const MF_SPAN: f64 = 5.0;
const NREF: usize = 192;
const CHUNKS: usize = 6;
const CHUNK: usize = NREF / CHUNKS;
const PLAT_MAX: usize = 300;
/// The longest message followed (s): 11 frames (a 7 kB report) are 70 s.
const MAX_MSG_SEC: f64 = 70.0;

struct Slot {
    freq: f64,
    ph: Complex32,
    rot: Complex32,
    renorm: u32,
    cic: Cic4,
    rs: f64,
    p: f64,
    snr: f32,
    zb: i64,
    z: Vec<Complex32>,
    y: Vec<Complex32>,
    y_next: i64,
    have_f: bool,
    f0: f64,
    dph: Complex32,
    drot: Complex32,
    state: u8,
    tries: u32,
    t: f64,
    pn: f64,
    theta: f64,
    omega: f64,
    amp: f32,
    prev_b: Complex32,
    prev_i: f32,
    prev_q: f32,
    have_prev: bool,
    nsym: u64,
    vit: Viterbi,
    hdr_done: bool,
    need_frames: usize,
    evm: f64,
    h: Vec<f32>,
    l: i64,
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
    pub sequence: u16,
    pub snr_db: f32,
    pub last: String,
}

pub struct HrdcpReceiver {
    mode: ModeId,
    rate: f64,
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
    ignore: Vec<(f64, f64)>,
    slots: Vec<Slot>,
    plats: Vec<Platform>,
    ok_n: u64,
    /// The lock: messages with a good CRC, held for a minute of input.
    lock_hold: rusty_air_sdr_core::lock::LockHold,
    bad_n: u64,
    n_in: u64,
    time_sec: f64,
    noise_db: f32,
    centre: f64,
    thr_db: f64,
    last_text: String,
    dirty: bool,
}
