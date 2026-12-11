// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Project Horus demodulators: the tone estimator (an averaged spectrum), sliding tone correlators, the non-coherent 4FSK
//! demodulator with its symbol clock, the binary deframer (preamble + unique word, layer 2 decode, CRC) and the RTTY demodulator
//! (two-tone correlators; asynchronous framers for 50 / 100 / 300 baud, 7 and 8 data bits, both polarities).

use std::collections::VecDeque;
use std::f64::consts::PI;
use std::sync::Arc;

use num_complex::Complex64;
use rusty_air_sdr_core::Complex32;
use rustfft::{Fft, FftPlanner};

use super::proto::*;

mod rtty_demod;
mod tone_estimator;

/// Averaged power spectrum (Hann, 50 % overlap, about 3 s memory) and the tone search on it.
pub struct ToneEstimator {
    fs: f64,
    n: usize,
    hop: usize,
    frames: u32,
    buf: Vec<Complex32>,
    win: Vec<f32>,
    avg: Vec<f32>,
    fft: Arc<dyn Fft<f32>>,
}

/// Sliding correlators: the energy of the last L samples at a few tone frequencies.
pub struct ToneBank {
    l: usize,
    pos: usize,
    since_exact: usize,
    raw: Vec<Complex32>,
    mixed: Vec<Vec<Complex32>>,
    sum: Vec<Complex64>,
    w: Vec<f64>,
    ph: Vec<f64>,
}

/// Non-coherent 4FSK: four correlators one symbol long, the symbol clock where the strongest tone stands out most.
pub struct Fsk4Demod {
    fs: f64,
    hz: [f64; 4],
    have: bool,
    l: usize,
    phase: usize,
    best: usize,
    since_emit: usize,
    bank: ToneBank,
    timing: Vec<f32>,
}

struct Pend {
    variant: usize,
    start: i64,
    stage: usize,
}

const SIZES: [usize; 2] = [V1_BYTES, V2_BYTES];

/// Binary frames from the symbol stream: four mappings of tones to bits (mirrored spectrum, swapped bit order) are watched
/// for the last preamble byte and the unique word, three bit errors allowed.
#[derive(Default)]
pub struct Deframer {
    reg: [u32; 4],
    syms: VecDeque<u8>,
    sig: VecDeque<[f32; 2]>,
    base: i64,
    nbits: i64,
    pend: Vec<Pend>,
    pub syncs: u64,
    pub fails: u64,
}

struct Framer {
    baud: u32,
    rate: usize,
    nbits: u32,
    pol: f32,
    state: u8,
    k: u32,
    ch: u32,
    ts: f64,
    lb: f64,
    prev: f32,
    line: String,
}

struct Rate {
    bank: ToneBank,
    d: f32,
    s_acc: f64,
    n_acc: f64,
}

/// RTTY: two tones, framers for 50 / 100 / 300 baud, 7 or 8 data bits and both polarities; whole sentences with a good CRC.
pub struct RttyDemod {
    fs: f64,
    lo: f64,
    hi: f64,
    have: bool,
    n: u64,
    rates: Vec<Rate>,
    framers: Vec<Framer>,
}

const BAUDS: [u32; 3] = [50, 100, 300];
