// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! CW skimmer (port of core/src/cw/cw_rx.cpp): every CW signal in the window is found and decoded at once.
//!
//! The input is brought to 24 kHz complex. A 2048-point spectrum every 1024 samples (11.7 Hz bins), held with a fast
//! attack and a slow release, finds the carriers: peaks `threshold` dB over the median of the window (the noise floor),
//! at least 60 Hz apart, not within the keying skirt of a much stronger one. Each carrier gets its own path: mixed to
//! 0 Hz, a triangular (CIC order 2) decimation to 1 kHz, a 65-tap +-50 Hz low-pass, the envelope, an adaptive threshold
//! between a mark level and a noise level with hysteresis, the debounce and the timing decoder (morse.rs). A signal
//! silent for 30 s is retired (its text stays and goes on when a signal comes back at its frequency).
//!
//! Forms: the skimmer of +-`window` Hz around the dial (default), a single frequency (only the focus is decoded, no
//! threshold), and the whole span: the input tiled by 12 kHz slices, one skimmer each.

use super::morse::{Keyer, Timing, callsigns};
use crate::common::{FftPlan, clean, db, hann, keep_tail};
use rusty_air_sdr_core::{Complex32, Decode, TableOut};
use rusty_air_sdr_dsp::{Mixer, Resampler};

pub const BASE: f64 = 24_000.0;
const N: usize = 2048;
const HOP: usize = 1024;
const BIN_HZ: f64 = BASE / N as f64;
const R: usize = 24; // 24 kHz -> 1 kHz
const TRI: usize = 2 * R - 1;
const FIR: usize = 65;
pub const MAX_SIGNALS: usize = 24;
pub const TEXT_MAX: usize = 600;
const KEPT_MAX: usize = 2 * MAX_SIGNALS;
const SLICE: f64 = 12_000.0;

fn lowpass_1k() -> [f32; FIR] {
    let mut h = [0f32; FIR];
    let fc = 50.0 / 1000.0;
    let mut s = 0.0;
    for (i, v) in h.iter_mut().enumerate() {
        let m = i as f64 - (FIR as f64 - 1.0) / 2.0;
        let sinc = if m == 0.0 {
            2.0 * fc
        } else {
            (2.0 * std::f64::consts::PI * fc * m).sin() / (std::f64::consts::PI * m)
        };
        let x = 2.0 * std::f64::consts::PI * i as f64 / (FIR as f64 - 1.0);
        let w = 0.42 - 0.5 * x.cos() + 0.08 * (2.0 * x).cos();
        *v = (sinc * w) as f32;
        s += sinc * w;
    }
    for v in h.iter_mut() {
        *v = (*v as f64 / s) as f32;
    }
    h
}

/// A signal: what the receiver reports (live or gone quiet).
#[derive(Debug, Clone, Default)]
pub struct SignalInfo {
    pub id: u32,
    pub offset_hz: f64,
    pub wpm: f32,
    pub dash_ratio: f32,
    pub char_gap_dots: f32,
    pub snr_db: f32,
    pub key: bool,
    pub locked: bool,
    pub farnsworth: bool,
    pub live: bool,
    pub last_active: f64,
    pub chars: u64,
    pub bad: u64,
    pub text: String,
    pub calls: Vec<String>,
    pub channel: String,
}

struct Chan {
    id: u32,
    f: f64,
    manual: bool,
    rot: (f64, f64),
    step: (f64, f64),
    rot_count: u32,
    tri: [Complex32; 2 * TRI],
    tri_pos: usize,
    phase: usize,
    fir: [Complex32; 2 * FIR],
    fir_pos: usize,
    init: bool,
    raw: bool,
    hi: f32,
    lo: f32,
    tm: Timing,
    keyer: Keyer,
    text: String,
    calls: Vec<String>,
    channel: String,
    last_active: f64,
    last_peak: f64,
    chars: u64,
    bad: u64,
}

impl Chan {
    fn set_freq(&mut self, hz: f64) {
        self.f = hz;
        let w = -2.0 * std::f64::consts::PI * hz / BASE;
        self.step = (w.cos(), w.sin());
    }
}

/// What a skimmer produced: new text per channel, new callsigns.
#[derive(Debug, Default)]
pub struct Events {
    pub text: Vec<(String, String)>,
    pub spots: Vec<(String, SignalInfo)>,
}

/// One skimmer over 24 kHz complex input centred on `centre` Hz from the dial.
pub struct Skimmer {
    centre: f64,
    half: usize,
    thr_db: f32,
    single: bool,
    single_drop: bool,
    focus_req: Option<f64>,
    focus_id: Option<u32>,
    id_base: u32,
    fft: FftPlan,
    win: Vec<f32>,
    fft_in: Vec<Complex32>,
    fbuf: Vec<Complex32>,
    held: Vec<f32>,
    floor_lin: f32,
    frames: u32,
    lp: [f32; FIR],
    tri_w: [f32; TRI],
    chans: Vec<Chan>,
    kept: Vec<SignalInfo>,
    next_id: u32,
    n_base: u64,
}

mod cw_skimmer;
mod skimmer;

pub use skimmer::*;
