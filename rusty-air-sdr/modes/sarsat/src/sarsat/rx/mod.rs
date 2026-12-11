// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! COSPAS-SARSAT 406 MHz receiver (port of `SarsatReceiver` in `core/src/sarsat/sarsat_rx.cpp`).
//!
//! Burst finder: the input is averaged down to 128 kHz and cut into blocks of 4096 samples (32 ms); a Hann-windowed FFT of each
//! block is searched for one line that stands out from the median bin (the 160 ms unmodulated preamble) and that was not already
//! there a moment ago. A weaker line is found on the sum of the last 4 spectra, and near the carrier of a beacon heard before (its
//! next burst is expected) a lower threshold applies. A burst runs at least 0.62 s from its first line. Its carrier is the median
//! of the first lines; the burst is mixed to 0 Hz, averaged to 32 kHz and demodulated (`demod.rs`). Bursts that fail are kept and
//! summed with the next bursts of the same beacon (repeat combining, 47.5 - 52.5 s apart); a message that needed more than one
//! repaired bit is held until a later burst confirms its identification. Second-generation bursts are found by the SGB detector on
//! a 153.6 kHz stream mixed from 406.050 MHz.

use super::demod::{REPAIR_COST_PER_BIT, SoftBurst, decode_combined, demod_burst};
use super::proto::Beacon;
use super::sgb::{FS as SGB_FS, OFFSET_HZ, SgbDetector};
use crate::util::{Averager, FftBox, nth, parabolic};
use rusty_air_sdr_core::{
    Complex32, Decode, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};

mod block;
mod finish_burst;

const DET: f64 = 128_000.0;
const RING: usize = 262_144;
const BLOCK: usize = 4096;
const LOG_MAX: usize = 200;

/// One reported beacon.
#[derive(Clone, Debug)]
pub struct Entry {
    pub time_sec: f64,
    pub b: Beacon,
    pub snr_db: f32,
    pub level_db: f32,
    pub cfo_hz: f32,
    pub confirmed_by_repeat: bool,
    pub combined: i32,
}

struct Kept {
    t: f64,
    carrier: f64,
    cands: Vec<Vec<f32>>,
}

struct Held {
    t: f64,
    carrier: f64,
    hex_id: String,
}

pub struct SarsatReceiver {
    mode: ModeId,
    front: Averager,
    sgb_mix: Averager,
    sgb: SgbDetector,
    sgb_on: bool,
    ring: Vec<Complex32>,
    n32: u64,
    win: Vec<f32>,
    fft: FftBox,
    buf: Vec<Complex32>,
    bg: Vec<f32>,
    warm: u32,
    active: bool,
    miss: u32,
    dets: u32,
    false_bank: f64,
    bank_t: f64,
    false_limit: f64,
    false_skipped: u64,
    first_block_start: u64,
    last_det_end: u64,
    line_pow: Vec<f32>,
    peaks: Vec<f64>,
    peak_snr: f32,
    peak_level: f32,
    last_decode_sec: f64,
    kept: Vec<Kept>,
    held: Vec<Held>,
    held_bursts: u64,
    expect: Vec<(f64, f64)>,
    combine_on: bool,
    coherent_on: bool,
    cost_per_bit: f64,
    last4: Vec<Vec<f32>>,
    last4i: usize,
    last4n: u32,
    weak_burst: bool,
    per_min: f64,
    per_max: f64,
    // results
    log: Vec<Entry>,
    blocks_ok: u64,
    blocks_bad: u64,
    bursts: u64,
    cfo_hz: f64,
    snr_db: f32,
    level_db: f32,
    table_dirty: bool,
}
