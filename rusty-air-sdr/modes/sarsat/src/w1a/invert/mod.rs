// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Voice inversion scrambler (port of `core/src/w1a/w1a_voice.cpp`): detector, descrambler and the speech-like test signal.
//!
//! Full-band frequency inversion maps an audio frequency f to fc - f. The detector measures the long-term spectrum of the voiced
//! frames of the narrow-FM audio and fits it to the long-term average speech spectrum, as heard and flipped about every candidate
//! fc. Where the flipped spectrum fits, the audio is inverted again (a mixer at fc and a low-pass) and played; with a forced
//! carrier (the `carrier_hz` setting) that one is used. One decode each time inverted speech is found (or the carrier changes).
//! Split-band inversion and rolling-code scramblers are not covered.

use super::{Fir, RATE, Up4};
use crate::util::Rng;
use rusty_air_sdr_core::{
    AudioBlock, Complex32, Decode, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
};
use std::f64::consts::PI;

mod invert_receiver;
mod receiver_impl;

pub use receiver_impl::*;

const FRAME: usize = 240;
const BINS: usize = 97;
const BIN_HZ: f64 = 50.0;

pub struct InvertReceiver {
    mode: ModeId,
    win: Vec<f32>,
    cs: Vec<f32>,
    sn: Vec<f32>,
    frame: [f32; FRAME],
    fill: usize,
    /// Samples of the frame with no change of phase at all (no input, a steady carrier, a stuck converter).
    dead: usize,
    p: [f64; BINS],
    nspec: [f64; BINS],
    aw: f64,
    n_init: bool,
    floor: f64,
    active: u64,
    since_eval: u32,
    inverted: bool,
    fc: f64,
    pend_fc: f64,
    confirm: u32,
    forced: f64,
    prev: Complex32,
    dc: f32,
    ph: f64,
    snr: f64,
    corr_c: f64,
    corr_i: f64,
    judged: u64,
    speech: bool,
    db: Vec<f64>,
    lpf: Fir,
    lpf_cut: f64,
    state: u8,
    last_mode: u8,
    found: u64,
    up: Up4,
}

/// Test generator options.
#[derive(Clone, Debug)]
pub struct InvertOptions {
    pub seed: u64,
    pub seconds: f64,
    /// 0: clear speech.
    pub invert_hz: f64,
    pub deviation_hz: f64,
}
