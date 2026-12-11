// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! VDL Mode 3 receiver: one 25 kHz VHF channel, the D8PSK bursts of ICAO Annex 10 Vol III 6.4.4.
//!
//! The channel comes in at 0 Hz and 16 samples per symbol; it is low-pass filtered (+-13.5 kHz) and taken at 8 samples per symbol.
//! Two differential correlators look for the S1 and S2 training sequences; the sign of the correlation tells S1 from S1* and S2 from
//! S2* (their phase changes are 180 degrees apart), which holds for carrier offsets up to +-2.6 kHz. A found burst gets its carrier
//! offset and phase from the training, a decision-directed phase loop and differential decoding of the D8PSK decisions. S2* bursts
//! come in four lengths (poll response 16, M uplink 32, handoff check 40, 3T M uplink 128 symbols): the length is where the burst's
//! power ends, before the next training sequence. Then descrambling, Golay (24,12) and, for V/D bursts, the Reed-Solomon (72,62) word:
//! a good word is a data burst, anything else a voice burst (the Mode 3 vocoder is not decoded).

use super::proto::*;
use crate::d8psk::SYMBOL_RATE;
use rusty_air_sdr_core::{Complex32, Decode, Param, Receiver, Result, RxOutput, RxStatus, TableOut};
use std::collections::VecDeque;
use std::f64::consts::PI;

mod vdl3_rx;
mod vdl3_rx_receiver;

/// The receiver's input rate: 16 samples per symbol.
pub const RATE: f64 = 16.0 * SYMBOL_RATE;
pub const DEFAULT_CENTER: f64 = 136.9e6;
/// Samples per symbol after the filter.
const SPS: i64 = 8;
const TAPS: usize = 63;
const CUT_HZ: f64 = 10_000.0;
/// Normalised differential correlation over the 15 phase changes (random D8PSK symbols pass 0.6 several hundred times a second,
/// 0.8 a few times, and those are masked by the burst around them).
const SYNC_THR: f32 = 0.8;
/// Samples after the first crossing in which the peak is looked for.
const WIN: i32 = 12;
const MAX_PAYLOAD: usize = 200;
/// Rms phase error of the decisions in symbol steps (pi/4): above this the burst is noise.
const EVM_MAX: f64 = 0.3;
/// Above this the Golay words may be miscorrected: the burst is shown as weak.
const EVM_GOOD: f64 = 0.25;
/// Noise floor: the quietest 128-sample block of the last 0.3 s.
const FLOOR_BLOCK: usize = 128;
const FLOOR_BLOCKS: usize = 200;
const Z_MAX: usize = 65_536;
const RECENT_MAX: usize = 200;

#[derive(Clone, Copy)]
struct Pend {
    sync_end: i64,
    mu: f64,
    d: Complex32,
    fam: usize,
    m: f32,
}

/// One burst as shown in the table.
#[derive(Clone, Debug)]
pub struct Burst {
    pub time: f64,
    pub kind: Kind,
    pub sync: Sync,
    pub symbols: usize,
    pub info: String,
    pub data: String,
    pub snr_db: f32,
    pub cfo_hz: f32,
    pub evm_pct: f32,
    pub good: bool,
}

pub struct Vdl3Rx {
    h: [f32; TAPS],
    /// The filter's noise bandwidth over the symbol rate (SNR as Es/N0).
    noise_bw_ratio: f64,
    hist: [Complex32; 2 * TAPS],
    hpos: usize,
    dec2: bool,
    /// 8 samples per symbol; `z[0]` is sample `z_base`.
    z: Vec<Complex32>,
    z_base: i64,
    floor: f32,
    blk_sum: f32,
    blk_n: usize,
    blk_means: VecDeque<f32>,
    win_left: i32,
    best_m: f32,
    best_idx: i64,
    best_d: Complex32,
    best_fam: usize,
    /// The last symbol of the last good burst: training sequences starting inside it are its own data.
    busy_until: i64,
    pend: VecDeque<Pend>,
    /// Recent training ends (absolute) and their correlation, for the S2* length.
    syncs: VecDeque<(i64, f32)>,
    n_in: u64,
    next_table: u64,
    syncs_found: u64,
    good: u64,
    bad: u64,
    counts: [u64; 8],
    recent: VecDeque<Burst>,
    last_good: f64,
    last_snr: f32,
    last_cfo: f32,
}
