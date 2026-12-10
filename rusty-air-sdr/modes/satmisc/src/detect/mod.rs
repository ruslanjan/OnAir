// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Satellite carrier, channel and frame detection (port of `core/src/satmisc/satdetect_live.cpp`).
//!
//! Four methods, one per kind of system (see [`crate::systems`]):
//! * carriers: a [`LineTracker`] follows narrow lines; each is named from the system's channel list and, with orbital
//!   elements and a location loaded, matched to a satellite by its Doppler curve ([`crate::orbit::identify`]);
//! * channels: averaged spectra every 20 ms, the bins grouped into channels, a channel is active after two hits in a row;
//! * frame gap: the spectrum of the power envelope has lines at the frame rate and its harmonics (Starlink, 750 Hz);
//! * repeated sequence: the product of the signal and itself one frame earlier, folded over the frame (OneWeb, 1 ms).

use crate::common::{FwdFft, clean, db, hann, parse_f64};
use crate::line_tracker::{LineTrack, LineTracker, LineTrackerConfig};
use crate::orbit::{DopplerSample, IdOptions, Observer, Sat, identify, parse_tles};
use crate::systems::{Method, SatSystem};
use rusty_air_sdr_core::{
    Complex32, Decode, Hz, ModeId, Param, Receiver, RxOutput, RxStatus, TableOut, TextOut,
};
use std::time::{SystemTime, UNIX_EPOCH};

mod carrier;
mod publish;
mod sat_detect_rx_receiver;

const MAX_LINES: usize = 32;
const MAX_CHANS: usize = 48;
const PUB_SEC: f64 = 0.5;
/// Most bytes read from a TLE file.
const MAX_TLE_BYTES: u64 = 32 << 20;

/// A carrier as shown.
#[derive(Clone, Debug, Default)]
pub struct SdLine {
    pub id: u32,
    pub offset_hz: f64,
    pub mhz: f64,
    pub snr_db: f32,
    pub dur_sec: f64,
    pub drift_hz_s: f64,
    pub active: bool,
    pub channel: String,
    pub sat: String,
    pub norad: u64,
    pub rms_hz: f64,
    pub ambiguous: bool,
}

/// A channel as shown.
#[derive(Clone, Debug, Default)]
pub struct SdChan {
    pub offset_hz: f64,
    pub mhz: f64,
    pub width_hz: f64,
    pub snr_db: f32,
    pub duty: f32,
    pub bursts: u32,
    pub last_sec: f64,
    pub active: bool,
    pub channel: String,
}

/// The frame detector's state.
#[derive(Clone, Debug, Default)]
pub struct SdFrame {
    pub level_db: f32,
    pub measured_hz: f64,
    pub detected: bool,
}

#[derive(Clone, Copy, Default)]
struct ChanState {
    run: u32,
    duty: f32,
    on: bool,
    bursts: u32,
    snr: f32,
    width: f32,
    last: f64,
}

#[derive(Clone, Debug)]
struct Ident {
    track: u32,
    sat: String,
    norad: u64,
    rms: f64,
    ambiguous: bool,
    at_sec: f64,
}

const LAGS: usize = 3;

pub struct SatDetectRx {
    sys: &'static SatSystem,
    rate: f64,
    centre: f64,
    thr_req: f64,
    start_utc: f64,
    base_utc: Option<f64>,
    sats: Vec<Sat>,
    observer: Option<Observer>,
    lat: f64,
    lon: f64,
    alt_m: f64,
    tle_file: String,
    tle_note: String,
    n_in: u64,
    next_pub: u64,
    ok: u64,
    level: f64,
    note_sent: bool,
    // carriers
    lines: LineTracker,
    ended: Vec<SdLine>,
    reported: Vec<u32>,
    idents: Vec<Ident>,
    last_id_sec: f64,
    // channels
    chans: Vec<ChanState>,
    ch_n: usize,
    ch_m: usize,
    ch_count: usize,
    ch_fill: usize,
    ch_per_bin: usize,
    ch_buf: Vec<Complex32>,
    ch_work: Vec<Complex32>,
    ch_win: Vec<f32>,
    ch_acc: Vec<f32>,
    ch_fft: Option<FwdFft>,
    // frame gap
    env: Vec<f32>,
    env_fill: usize,
    env_decim: usize,
    env_acc: usize,
    env_sum: f32,
    env_rate: f64,
    env_avg: Vec<f32>,
    env_count: u32,
    env_fft: Option<FwdFft>,
    env_work: Vec<Complex32>,
    env_win: Vec<f32>,
    frame: SdFrame,
    // repeated sequence
    dly: Vec<Complex32>,
    dly_pos: usize,
    dly_len: usize,
    fold_bins: usize,
    fold_pos: usize,
    fold_n: u64,
    fold_acc: [Complex32; LAGS],
    fold_pow: f32,
    fold: [Vec<f32>; LAGS],
    fold_count: u32,
}
