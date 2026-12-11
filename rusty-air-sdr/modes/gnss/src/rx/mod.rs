// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The GPS L1 C/A receiver: acquisition, channels, navigation data base,
//! measurements once a second, the fix and the outputs.

use crate::acq::{ACQ_MS, Acquirer, FS, N};
use crate::nav::{C, EphAssembler, Ephemeris, Iono, Utc, WEEK_S, decode_page18};
use crate::sky::{self, SkySat};
use crate::solve::{Fix, Obs, solve};
use crate::track::{Channel, Stage};
use rusty_air_sdr_core::{Complex32, Decode, Error, Param, Receiver, Result, RxOutput, RxStatus, TableOut};

mod gps_rx;
mod gps_rx_receiver;

pub use gps_rx::*;

/// Most satellites tracked at once.
const MAX_CHANNELS: usize = 12;
/// Milliseconds between two PRN searches (keeps the search at about a quarter of the work).
const SEARCH_EVERY_MS: u64 = 4;
/// PRNs searched in one captured block.
const SEARCHES_PER_BLOCK: u32 = 4;
/// Seconds between two searches of the whole sky once four or more satellites are tracked.
const SWEEP_PAUSE_S: u64 = 5;
/// Samples per second (an integer at 2.048 MS/s).
const SECOND: u64 = 2_048_000;

pub struct GpsRx {
    acq: Acquirer,
    buf: Vec<Complex32>,
    capture: Vec<Complex32>,
    /// Sample index where the captured block began, when it is full.
    captured_at: Option<u64>,
    searches_left: u32,
    next_search: u64,
    next_prn: u8,
    channels: Vec<Channel>,
    /// Samples processed.
    n: u64,
    noise_var: f64,
    ms_pow: f64,
    eph: Vec<Option<Ephemeris>>,
    asm: Vec<EphAssembler>,
    iono: Option<Iono>,
    utc: Option<Utc>,
    /// Receiver time of week at sample 0 (set by the first fix).
    time_offset: Option<f64>,
    fix: Option<Fix>,
    last_fix_decode: Option<u64>,
    fixes: u64,
    decodes: u64,
    // settings
    mask: f64,
    fix_every: u64,
    week_ref: u32,
}
