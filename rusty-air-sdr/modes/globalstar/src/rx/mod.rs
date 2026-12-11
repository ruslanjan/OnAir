// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Globalstar activity monitor (port of C++ core/src/globalstar/globalstar_rx.cpp).
//!
//! The L-band 1610 - 1626.5 MHz band is the terminal UPLINK (mobile to satellite): 13 CDMA channels of 1.23 MHz.
//! The CDMA signal is spread and encrypted; nothing of its content is decoded. Windowed FFT frames of the whole
//! sampled band are averaged into 10 ms slots; each channel gets its power, a noise floor tracker, an on / off
//! decision with hysteresis and, while on, the centroid of its spectrum (the Doppler shift against the channel
//! centre). A finished stretch of activity is one decode.

use crate::util::clean;
use rusty_air_sdr_core::{
    Complex32, Decode, Error, ImageOut, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use rustfft::{Fft, FftPlanner};
use std::collections::VecDeque;
use std::sync::Arc;

mod channels_table;
mod on_slot;

pub use on_slot::*;

pub const ID: ModeId = ModeId("globalstar");

/// The 1.23 MHz CDMA channels of the 1610 - 1626.5 MHz terminal uplink band.
pub const CHANNELS: usize = 13;
/// Channel spacing, Hz.
pub const CHAN_HZ: f64 = 1.23e6;
/// Centre of channel 1, Hz.
pub const FIRST_HZ: f64 = 1611.25e6;
/// The band centre: the dial assumed when the tuned frequency is unknown.
pub const DEFAULT_DIAL_HZ: f64 = 1618.25e6;
/// The lowest input rate the monitor works at.
pub const MIN_RATE: f64 = 3.0e6;

const TRACK_MAX: usize = 2400;
const EVENTS_MAX: usize = 200;
const SLOT_SEC: f64 = 0.01;
const PUBLISH_SEC: f64 = 0.25;
const POWER_HALF: f64 = 0.615e6;
const CENTROID_HALF: f64 = 0.64e6;
const WARM_SLOTS: u32 = 20;
const ON_DB: f64 = 0.8;
const OFF_DB: f64 = 0.4;
const ON_SLOTS: u32 = 3;
const OFF_SLOTS: u32 = 10;
const OCC_TAU: f64 = 60.0;

#[derive(Clone, Debug, Default)]
struct Chan {
    in_view: bool,
    f_in: f64,
    p_bins: Vec<usize>,
    c_bins: Vec<usize>,
    c_off: Vec<f64>,
    warm_sum: f64,
    nf: f64,
    active: bool,
    on_cnt: u32,
    off_cnt: u32,
    occ: f64,
    power: f64,
    snr: f64,
    dop_sum: f64,
    dop_n: u32,
    snr_max: f32,
    dop: f64,
    ev_start: f64,
    ev_last_on: f64,
    ev_peak: f32,
    ev_dop0: f32,
    ev_dop0_set: bool,
    last_active: f64,
    events: u32,
}

/// One point of the Doppler track.
#[derive(Clone, Copy, Debug)]
pub struct DopplerPoint {
    pub time_sec: f64,
    pub chan: usize,
    pub hz: f32,
    pub snr_db: f32,
}

/// One stretch of activity on one channel.
#[derive(Clone, Copy, Debug)]
pub struct Event {
    pub start_sec: f64,
    pub duration_sec: f64,
    pub chan: usize,
    pub peak_snr_db: f32,
    pub doppler_start_hz: f32,
    pub doppler_end_hz: f32,
}

/// The receiver.
pub struct GlobalstarRx {
    fs: f64,
    ready: bool,
    dial_hz: f64,
    local_cap: bool,
    nf_len: usize,
    frames_per_slot: u32,
    fft: Option<Arc<dyn Fft<f32>>>,
    scratch: Vec<Complex32>,
    win: Vec<f32>,
    w_norm: f64,
    blk: Vec<Complex32>,
    blk_n: usize,
    acc: Vec<f64>,
    frames_acc: u32,
    elapsed: u32,
    ch: Vec<Chan>,
    slots: u32,
    now: f64,
    next_publish: f64,
    last_any: f64,
    track: VecDeque<DopplerPoint>,
    events: VecDeque<Event>,
    events_done: u64,
    last_dop: f64,
    last_snr: f32,
    active_now: usize,
    /// Events finished since the last `process` output.
    pending: Vec<Event>,
    publish_due: bool,
    level_db: f32,
}
