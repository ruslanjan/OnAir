// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The non-HT OFDM PHY of IEEE 802.11-2020 clause 17 ("802.11a"), as 802.11p uses it on a 10 MHz channel (every time doubled):
//! 64-point FFT, 16-sample guard, 52 used carriers (48 data, 4 pilots at -21, -7, 7, 21); short training, long training,
//! SIGNAL (BPSK 1/2), DATA (scrambled, K = 7 convolutional code 133 / 171 octal, interleaved). The receiver reads BPSK 1/2 and
//! QPSK 1/2 (3 and 6 Mbit/s at 10 MHz). Port of the C++ `wifi_ofdm.cpp` / `wifi_ofdm_rx.cpp`.
//!
//! Stage 1 (every sample): sliding lag-16 autocorrelation of the short training; a plateau of |C|^2 / P^2 above 0.5 triggers.
//! Stage 2 (a few hundred samples later): coarse carrier offset from the plateau, cross-correlation with the long training
//! symbol to find its start, fine offset from the two long symbols, channel estimate, SIGNAL decode. Stage 3 (when the whole
//! frame is in the buffer): DATA symbols, soft Viterbi, descramble, FCS (CRC-32).

use rusty_air_sdr_core::Complex32;
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::{Arc, LazyLock};

mod ofdm_rx;
mod tx_ppdu;

pub use tx_ppdu::*;

type C64 = num_complex::Complex<f64>;

pub const FFT: usize = 64;
pub const CP: usize = 16;
pub const SYM: usize = 80;
const RATE6: u32 = 0xB;
const RATE12: u32 = 0xA;
const LTF: [i8; 53] = [
    1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 0, 1, -1,
    -1, 1, 1, -1, 1, -1, 1, -1, -1, -1, -1, -1, 1, 1, -1, -1, 1, -1, 1, -1, 1, 1, 1, 1,
];
const PILOT_K: [i32; 4] = [-21, -7, 7, 21];
const PILOT_BASE: [i32; 4] = [1, 1, 1, -1];
static DATA_K: LazyLock<Vec<i32>> =
    LazyLock::new(|| (-26..=26).filter(|&k| k != 0 && !is_pilot(k)).collect());
type FftPair = (Arc<dyn Fft<f32>>, Arc<dyn Fft<f32>>);
static FFTS: LazyLock<FftPair> = LazyLock::new(|| {
    let mut p = FftPlanner::new();
    (p.plan_fft_forward(FFT), p.plan_fft_inverse(FFT))
});

/// What the receiver measured on a frame.
#[derive(Clone, Copy, Debug, Default)]
pub struct Info {
    /// Carrier offset, Hz at the receiver's sample rate.
    pub cfo_hz: f64,
    pub snr_db: f32,
    pub rssi_db: f32,
    pub length: usize,
    pub rate_code: u32,
}

/// Counters.
#[derive(Clone, Copy, Debug, Default)]
pub struct Stats {
    pub triggers: u64,
    pub no_sync: u64,
    pub signal_ok: u64,
    pub signal_bad: u64,
    pub other_rate: u64,
    pub frames_ok: u64,
    pub frames_bad: u64,
    pub narrow: u64,
}

const W: i64 = 80;
const LAG: i64 = 16;
const THRESH: f64 = 0.5;
const MIN_RUN: i32 = 24;
const SYNC_WAIT: i64 = 400;
const SEARCH: i64 = 560;
const KEEP: i64 = 1200;
const MAX_BUF: usize = 1 << 21;

/// The receiver: samples at `rate` (20 Msps for Wi-Fi, 10 Msps for 802.11p).
pub struct OfdmRx {
    rate: f64,
    pub allow_qpsk: bool,
    pub st: Stats,
    b: Vec<Complex32>,
    base: i64,
    n: i64,
    c: C64,
    p: f64,
    run: i32,
    best_m: f64,
    best_c: C64,
    trig: i64,
    skip_until: i64,
    cfo_coarse: f64,
    pending: bool,
    pd: i64,
    pend: i64,
    pcfo: f64,
    plen: usize,
    pnsym: usize,
    pqpsk: bool,
    h: [Complex32; 53],
    havg: f32,
    n_err: u32,
    frames: Vec<(Vec<u8>, Info)>,
}
