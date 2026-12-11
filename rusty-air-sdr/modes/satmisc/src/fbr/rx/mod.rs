// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Fleet Broadcast monitor (port of `core/src/fbr/fbr_rx.cpp`); see [`super`] for what is public and what is not.
//!
//! Chain: mix by the tracked carrier offset, integrate-and-dump by D = round(rate / 19200) to about 19.2 kHz (16 samples
//! per symbol); acquisition: square the baseband (BPSK loses its phase, the carrier shows as a line at twice its
//! offset), a Hann FFT of 8192 samples finds the line; symbol clock: the energy of a BPSK signal with transitions has a
//! line at the symbol rate, its phase gives the symbol centre and a first-order loop pulls the sampling instants to it;
//! bits: a box integral over one symbol, differential detection (a bit 1 is a phase change), a frequency loop on the
//! decisions; frames: every 1024 bits the last 4096 are cut into 16 columns and each is classified. The one column
//! that repeats (period 3 .. 64 frames, 80% agreement) is taken for channel 0.

use super::*;
use crate::common::{FwdFft, clean, db};
use num_complex::Complex64;
use rusty_air_sdr_core::{
    Complex32, Decode, Hz, ModeId, Param, Receiver, RxOutput, RxStatus, TableOut, TextOut,
};
use std::collections::VecDeque;
use std::f64::consts::PI;

mod analyse;
mod step;

use step::*;

const ID: ModeId = ModeId("fleet_broadcast_uhf_satcom");
const FS_TARGET: f64 = 19200.0;
const ACQ_N: usize = 8192;
const BIT_WINDOW: usize = 4096;
const BIT_MIN: usize = 2048;
const ANALYSE_EVERY: u64 = 1024;
const TIMING_THRESH: f64 = 0.015;
const FRAMES_SHOWN: usize = 24;
const PUB_SEC: f64 = 0.5;
const RS: usize = 64;

/// What one of the 16 time-division channels looks like. Only the bit pattern is classified.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FbrChannel {
    /// 'S' repeating pattern (the sync channel), 'r' reversals, 'i' idle, 'e' random-looking, '-' not enough data.
    pub cls: char,
    pub activity: f32,
    pub period: usize,
    pub ones: f32,
    /// The last 64 bits as hex, oldest first.
    pub hex: String,
}

pub struct FbrRx {
    rate: f64,
    center: f64,
    invert: bool,
    d: usize,
    fs: f64,
    sps: f64,
    box_count: usize,
    box_acc: Complex64,
    mix_ph: Complex64,
    mix_rot: Complex64,
    mix_n: u32,
    cfo: f64,
    level: f64,
    acq: Vec<Complex32>,
    fft: FwdFft,
    bring: [Complex64; RS],
    yring: [Complex64; RS],
    n_cur: u64,
    x_acc: Complex64,
    x_ph: Complex64,
    x_rot: Complex64,
    s0: f64,
    x_decay: f64,
    t_strobe: f64,
    strobe_on: bool,
    ppm_acc: f64,
    prev_s: Complex64,
    have_prev: bool,
    abs_re: f64,
    im_sq: f64,
    since_acq: u64,
    bad_timing: u64,
    bits: VecDeque<u8>,
    bit_count: u64,
    since_analysis: u64,
    frame_base: u64,
    sync_col: Option<usize>,
    lost_count: u32,
    n_in: u64,
    next_pub: u64,
    // shown
    pub state: u8,
    tone_db: f32,
    symbols: u64,
    framed: bool,
    ambiguous: bool,
    sync_period: usize,
    sync_quality: u32,
    frames: u64,
    blocks_bad: u64,
    status: String,
    ch: Vec<FbrChannel>,
    frame_log: Vec<String>,
    events: String,
    decodes: Vec<Decode>,
}
