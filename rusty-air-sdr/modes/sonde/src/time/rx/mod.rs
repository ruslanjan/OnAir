// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The time signal receiver.
//!
//! At 8 kHz: a 1 s FFT finds the carrier and a mixer brings it to 0 Hz (then a phase difference tracks it). A 20 ms box filter
//! gives the carrier envelope at 1 kHz (LF stations), and for WWV / HLA the 100 Hz subcarrier envelope of the AM audio
//! (demodulated coherently against the box's carrier phase, so it has no threshold at low SNR). Each
//! second the envelope is averaged into a 1000-bin profile of the second; its edge (the carrier drop, JJY's rise, the subcarrier
//! pulse's start) gives the phase of the seconds and its levels the high and low marks. Each second is then read against them
//! (the carrier or pulse level in the tenths of the second) to a symbol, and the last frame of symbols is tried as a minute.

use std::collections::VecDeque;
use std::sync::Arc;

use num_complex::Complex64;
use rusty_air_sdr_core::{Complex32, Decode, Error, Param, Receiver, Result, RxOutput, RxStatus};
use rustfft::{Fft, FftPlanner};

use super::proto::*;
use super::{ID, RATE};
use crate::util::clean;

mod box_sum;
mod classify;
mod read_second;

use box_sum::*;

const CAR: usize = 160; // 20 ms
const R1: usize = 4096; // 4 s at 1 kHz
const LAG: i64 = 9; // a 1 kHz sample i stands for signal time (i - 9) ms
const ACQ_N: usize = 8192;
const MAX_OFFSET_HZ: f64 = 500.0;

/// A complex moving sum.
struct BoxSum {
    r: Vec<Complex64>,
    s: Complex64,
    i: usize,
    wraps: u32,
}

pub struct TimeRx {
    req: Option<Station>,
    dial_hz: f64,
    st: Station,
    year_hint: i64,
    fft: Arc<dyn Fft<f32>>,
    acq: Vec<Complex32>,
    since_acq: u64,
    cfo: f64,
    ph: f64,
    k8: u64,
    car: BoxSum,
    sub: BoxSum,
    m100: Vec<Complex64>,
    dc: f64,
    env: Vec<f32>,
    /// WWV / HLA: the complex 100 Hz subcarrier at 1 kHz, its phase reference and levels
    envc: Vec<Complex32>,
    sub_ref: Complex64,
    sub_hi: f64,
    sub_lo: f64,
    n1k: i64,
    zprev: Complex64,
    cfo_acc: Complex64,
    prof: Vec<f32>,
    prof_secs: u32,
    locked: bool,
    phase: f64,
    hi: f64,
    lo: f64,
    depth: f64,
    next_sec: f64,
    sec_count: i64,
    syms: VecDeque<u8>,
    anchor: Option<(i64, i64)>,
    last_utc: i64,
    frames_ok: u64,
    level_db: f32,
    snr_db: f32,
    last_text: String,
    pending: Vec<Decode>,
}
