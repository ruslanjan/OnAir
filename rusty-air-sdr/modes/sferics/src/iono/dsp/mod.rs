// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! HF chirp sounders (ionosondes, oblique sounders): the sweep detector and the ionogram. Port of
//! core/src/iono/iono_dsp.cpp and iono_dechirp.h.
//!
//! A sounder sweeps 0 .. 30 MHz linearly at a known rate (100, 125, 150, 200 or 500 kHz/s) and starts each sweep at a
//! known offset in its period. Detection: a short Hann FFT (about 3 ms) of the captured span; each strong bin at RF
//! frequency f at time t says "a sweep of rate r passed 0 MHz at t - f / r". Hits of every candidate rate are counted
//! per 10 ms of that start time; a start time that keeps getting hits long enough is a sweep (rounded to the whole
//! second when the timing is locked). Ionogram: the samples are dechirped with the model chirp, so an echo delayed by
//! tau becomes a tone at -r tau; a boxcar decimation and a 256-point FFT over 20 kHz of sweep give the delay profile,
//! accumulated per 50 kHz column (delay 0 .. 10 ms in 0.05 ms bins). Once the period is known the next sweeps are
//! expected and dechirped from the moment they enter the span.

use crate::util::{Fft32, clean};
use num_complex::Complex;
use rusty_air_sdr_core::Complex32;
use std::collections::{BTreeMap, HashMap};
use std::f64::consts::PI;

type Cd = Complex<f64>;

/// km/s
pub const C_KM: f64 = 299_792.458;
pub const RATES: [f64; 5] = [100e3, 125e3, 150e3, 200e3, 500e3];
pub const BAND_HZ: f64 = 30e6;
pub const COL_HZ: f64 = 50e3;
pub const COLS: usize = 600;
pub const DELAY_BIN: f64 = 50e-6;
pub const ROWS: usize = 200;
/// The usable span: +-0.45 x the sample rate around the centre.
pub const EDGE: f64 = 0.45;

const M: usize = 256;
const KEY: f64 = 0.01;
const PEAKS: usize = 8;
const THR_DB: f64 = 11.0;
const WIN_LO: f64 = -0.012;
const WIN_HI: f64 = 0.040;
const TIMELINE_MAX: usize = 300;

pub fn group_range_km(delay_s: f64) -> f64 {
    C_KM * delay_s
}
pub fn row_delay(row: usize) -> f64 {
    row as f64 * DELAY_BIN
}

/// A chirp sounder heard at least once.
#[derive(Clone, Debug, Default)]
pub struct Sounder {
    pub id: i32,
    pub rate_hz: f64,
    /// 0 until two sweeps were seen.
    pub period_s: f64,
    pub offset_s: f64,
    pub last_t0: f64,
    pub last_seen: f64,
    pub next_t0: f64,
    pub snr_db: f64,
    pub f_lo_hz: f64,
    pub f_hi_hz: f64,
    pub sweeps: i32,
    pub missed: i32,
    pub active: bool,
}

/// One sweep heard (the timeline).
#[derive(Clone, Copy, Debug, Default)]
pub struct Event {
    pub t0: f64,
    pub sounder: i32,
    pub rate_hz: f64,
    pub f_lo_hz: f64,
    pub f_hi_hz: f64,
    pub snr_db: f64,
    pub predicted: bool,
}

#[derive(Clone, Copy, Default)]
struct Acc {
    count: i32,
    frames: i32,
    last_frame: u64,
    w: f64,
    wtz: f64,
    last: f64,
    snr: f64,
}

struct SounderAcc {
    info: Sounder,
    rate_idx: usize,
    ion: Vec<f64>,
    cnt: Vec<u32>,
    armed_for: f64,
}

struct Sweep {
    rate_idx: usize,
    r: f64,
    t0: f64,
    sounder: Option<usize>,
    predicted: bool,
    confirmed: bool,
    done: bool,
    hits: i32,
    snr_sum: f64,
    f_lo: f64,
    f_hi: f64,
    g_entry: u64,
    g_exit: u64,
    d: usize,
    fd: f64,
    z: Cd,
    w: Cd,
    dw: Cd,
    acc: Cd,
    dc: usize,
    block_g: u64,
    blk: Vec<Complex32>,
    temp: BTreeMap<usize, Vec<f64>>,
}

/// The ionogram of one sounder: ROWS x COLS dB over each column's median (NaN where never swept).
#[derive(Clone, Debug, Default)]
pub struct Ionogram {
    pub db: Vec<f32>,
    pub swept: Vec<bool>,
}

pub struct Processor {
    fs: f64,
    fc: f64,
    origin: f64,
    pub locked: bool,
    pub selected: Option<usize>,
    g: u64,
    n: usize,
    fft: Fft32,
    fft_m: Fft32,
    win: Vec<f32>,
    win_m: Vec<f32>,
    buf: Vec<Complex32>,
    tmp: Vec<Complex32>,
    tmp_m: Vec<Complex32>,
    pw: Vec<f32>,
    scratch: Vec<f32>,
    frame_dur: f64,
    acc: [HashMap<i64, Acc>; 5],
    min_span: [f64; 5],
    min_hits: [i32; 5],
    sweeps: Vec<Sweep>,
    sounders: Vec<SounderAcc>,
    timeline: Vec<Event>,
    covered: Vec<bool>,
    frames: u64,
    hits: u64,
    p_acc: f64,
    p_n: u64,
    power_db: f64,
    retuned: bool,
}

mod processor;
mod processor_promote;

pub use processor_promote::*;
