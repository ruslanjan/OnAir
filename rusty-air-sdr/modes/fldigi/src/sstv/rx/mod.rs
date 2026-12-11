// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! SSTV decoder (core/src/hfdig/hfdig_sstv.cpp). The 8 kHz audio is mixed down by 1900 Hz, low-passed and turned into an
//! unwrapped phase kept in a ring: any mean frequency over any stretch of time is one subtraction. Idle: the VIS header
//! state machine on the 4 ms mean frequency, and a log of 1200 Hz pulses (five at the line period of a mode start it without
//! a header; the log is kept for several tuning errors, so a signal up to 300 Hz off starts too). Receiving: each line's sync
//! pulse is searched near where the previous ones predict it; a straight line through the line starts gives the slant; when
//! the pulses are lost and come back at another place (samples lost on the way) the line starts follow them; a line is cut into pixels when its time has passed. Picture filter: a 7-pixel Wiener
//! filter along each line with the tone noise measured on the sync pulses, then a 3x3 Wiener (Lee) filter with the noise of
//! each colour measured on the picture (median |Laplacian|), clicks replaced by the median on very noisy pictures.

use super::modes::{Comp, Kind, Scan, Spec, clamp8, table, yuv_to_rgb};
use crate::common::kaiser_lowpass;
use std::f64::consts::PI;

const FS: f64 = 8000.0;
const CENTER: f64 = 1900.0;
const TAPS: usize = 63;
const LOWPASS_HZ: f64 = 950.0;
const RING: usize = 1 << 17;
const BOX: u64 = 32;
const LAP_BINS: usize = 1024;

use pulses::{GUESSES, PulseLog};

#[derive(Clone, Copy, PartialEq, Eq)]
enum Vs {
    Idle,
    Lead1,
    Break,
    Lead2,
    Bits,
}

/// One picture.
#[derive(Clone, Debug)]
pub struct SstvImage {
    pub mode: &'static str,
    pub width: usize,
    pub height: usize,
    pub lines: usize,
    pub complete: bool,
    pub vis: Option<u32>,
    pub slant_ppm: f64,
    pub offset_hz: f64,
    pub rgb: Vec<u8>,
}

#[derive(Default)]
struct Rx {
    sp: usize,
    vis: bool,
    c0: f64,
    off: f64,
    period: f64,
    detect: usize,
    extract: usize,
    n_fit: usize,
    sk: f64,
    sc: f64,
    skk: f64,
    skc: f64,
    a: f64,
    b: f64,
    missed: u32,
    slant: f64,
    rgb: Vec<u8>,
    raw: Vec<u8>,
    rows: usize,
    lap_rows: usize,
    filt_rows: usize,
    noise_hz2: f64,
    noise_l: f64,
    lap_hist: [Vec<u32>; 3],
    y_pend: Vec<f64>,
    ry_pend: Vec<f64>,
    pend_line: Option<usize>,
}

pub struct SstvDecoder {
    taps: Vec<f32>,
    osc: Vec<(f32, f32)>,
    hr: Vec<f32>,
    hi: Vec<f32>,
    hpos: usize,
    zprev: (f32, f32),
    phase: f64,
    ph: Vec<f64>,
    n: u64,
    vs: Vs,
    lead_count: u32,
    trans: u32,
    lead_sum: f64,
    lead_mean: f64,
    edge1: f64,
    edge2: f64,
    edge3: f64,
    /// The 1200 Hz pulses seen, one log for each guess of the tuning error (`GUESSES`); while a picture is received only
    /// the first is kept, at the tuning error of the picture.
    pulses: Vec<PulseLog>,
    rx: Rx,
    pub active: bool,
    pulse_hold_until: u64,
    /// When the last sync pulse of the picture being received was seen (samples), wherever it was.
    last_pulse: f64,
    pub noise_filter: bool,
    /// The picture changed since the last `take_dirty`.
    dirty: bool,
    /// Finished pictures waiting for the caller.
    pub finished: Vec<SstvImage>,
}

impl Default for SstvDecoder {
    fn default() -> Self {
        Self::new()
    }
}

mod pulses;
mod sstv_decoder;
mod sstv_decoder_measure_noise;
