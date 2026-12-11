// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Iridium radio layer: the constants of the burst format, the DQPSK mapping, the FFT burst detector over the whole capture and
//! the per-burst demodulator. Port of `core/src/iridium/iridium_phy.cpp`. Facts from gr-iridium (iridium.h, burst_downmix_impl.cc,
//! iridium_qpsk_demod_impl.cc, fft_burst_tagger_impl.cc) and iridium-toolkit (bitsparser.py, util.py).

use crate::util::{FftF, lagrange4, rrc_taps};
use rusty_air_sdr_core::Complex32 as C;
use std::f64::consts::PI;

mod burst_demod;
mod burst_detector;

pub use burst_detector::*;

pub const SYMBOL_RATE: f64 = 25_000.0;
/// 30 sub-bands of 8 frequency accesses in 10 MHz (41.667 kHz).
pub const CHANNEL_HZ: f64 = 1e7 / 240.0;
pub const BASE_HZ: f64 = 1616e6;
pub const SIMPLEX_MIN_HZ: f64 = 1626e6;
pub const DUPLEX_CHANNELS: i32 = 240;
pub const SIMPLEX_CHANNELS: i32 = 12;
pub const UW_LEN: usize = 12;
pub const PREAMBLE_SHORT: usize = 16;
pub const PREAMBLE_LONG: usize = 64;
pub const MAX_SYMBOLS_NORMAL: usize = 191 - UW_LEN;
pub const MAX_SYMBOLS_SIMPLEX: usize = 444 - UW_LEN;
pub const RRC_ALPHA: f64 = 0.4;

/// Unique words as QPSK symbol indices (index m = phase 45 + 90 m degrees).
pub const UW_DL: [u8; UW_LEN] = [0, 2, 2, 2, 2, 0, 0, 0, 2, 0, 0, 2];
pub const UW_UL: [u8; UW_LEN] = [2, 2, 0, 0, 0, 2, 0, 0, 2, 0, 2, 2];

/// One burst found by the detector, in input samples since the start.
#[derive(Clone, Copy, Debug, Default)]
pub struct DetectedBurst {
    pub start: u64,
    pub end: u64,
    /// Centre, relative to 0 Hz of the input.
    pub freq_hz: f64,
    pub peak_db: f32,
}

#[derive(Clone, Copy)]
struct Active {
    freq_hz: f64,
    bin: usize,
    start_frame: u64,
    last_frame: u64,
    peak_db: f32,
    quiet: i32,
}

/// FFT burst detector over the whole band (gr-iridium fft_burst_tagger): power per bin over a per-bin noise floor; a burst
/// starts where a bin rises above the threshold and ends when its channel falls back to the noise for a few frames.
pub struct BurstDetector {
    rate: f64,
    fft_n: usize,
    fft: FftF,
    thr: f32,
    thr2: f32,
    thr_cont: f32,
    c_bins: i64,
    max_frames: u64,
    win: Vec<f32>,
    buf: Vec<C>,
    work: Vec<C>,
    pow: Vec<f32>,
    prev: Vec<f32>,
    sum: Vec<f32>,
    noise: Vec<f32>,
    fill: usize,
    pos: u64,
    frames: u64,
    act: Vec<Active>,
}

/// Result of demodulating one burst.
#[derive(Clone, Debug, Default)]
pub struct DemodResult {
    pub found: bool,
    pub uw_ok: bool,
    pub downlink: bool,
    pub bits: Vec<u8>,
    pub rel: Vec<f32>,
    pub n_symbols: usize,
    /// Refined centre relative to 0 Hz of the input.
    pub freq_hz: f64,
    /// Time of the first unique word symbol, seconds after the first sample of the segment.
    pub uw_time: f64,
    pub confidence: f32,
    pub snr_db: f32,
    pub level_db: f32,
}
const S2: f32 = std::f32::consts::FRAC_1_SQRT_2;
const POINT: [C; 4] = [
    C::new(S2, S2),
    C::new(-S2, S2),
    C::new(-S2, -S2),
    C::new(S2, -S2),
];

/// Per-burst demodulator: mix to 0 Hz, decimate (CIC-like boxcars + half-band) to 10..20 samples a symbol, matched filter, unique
/// word search by differential correlation, carrier and phase from the preamble and unique word, fourth-power phase tracking,
/// DQPSK to bits.
pub struct BurstDemod {
    rate: f64,
    fs2: f64,
    sps: f64,
    m1: usize,
    hb: Vec<f32>,
    rrc: Vec<f32>,
    cic: Vec<f32>,
    s1_base: Vec<C>,
    freq_base: f64,
}
