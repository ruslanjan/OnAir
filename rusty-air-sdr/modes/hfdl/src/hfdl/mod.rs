// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! HFDL, the HF data link of aircraft (ARINC 635 / ICAO Doc 9741): 1800 baud PSK bursts in 32 s TDMA frames on the
//! ground stations' HF channels. Every channel of the station table inside the input band is received at once.
//! Squitters give the ground stations and their frequencies; logons tie aircraft ids to ICAO addresses; performance
//! and frequency data and ACARS position reports give positions. Port of the C++ `core/src/hfdl` receiver on top of
//! `rust/rusty_air_sdr_hfdl` (bit layers, PDU parser, station table) and `rust/rusty_air_sdr_acars`.

pub mod acars;
pub mod chan;
pub mod layers;
pub mod signal;

#[cfg(test)]
mod tests;

use crate::util::{clean, db};
use chan::{Burst, Chan, IN_RATE};
use layers::CARRIER_HZ;
use rusty_air_sdr_core::{Complex32, Decode, ModeId, Param, Receiver, RxOutput, RxStatus, TableOut};
use rusty_air_sdr_dsp::Resampler;
use rusty_air_sdr_hfdl::parse::{self, Msg};
use rusty_air_sdr_hfdl::{phy, stations};
use std::collections::{BTreeMap, HashMap, VecDeque};

mod hfdl_rx;
mod hfdl_rx_receiver;
mod parse_pdu;

pub use parse_pdu::*;

const REPORT_SEC: f64 = 0.25;
const MAX_MESSAGES: usize = 500;
const SHOW_MESSAGES: usize = 200;
const MAX_AIRCRAFT: usize = 10_000;
const MAX_TRACK: usize = 24;
const DEFAULT_CENTER: f64 = 8.9e6;

/// One decoded SPDU or LPDU.
#[derive(Clone, Debug, Default)]
pub struct Message {
    pub time_sec: f64,
    pub freq_hz: f64,
    pub squitter: bool,
    pub uplink: bool,
    pub gs_id: i32,
    pub ac_id: i32,
    pub icao: u32,
    pub kind: String,
    pub hfnpdu: String,
    pub summary: String,
    pub detail: String,
    pub reg: String,
    pub flight: String,
    pub pos: Option<(f64, f64)>,
    pub alt_ft: Option<i32>,
    pub pos_kind: String,
    pub acars: Option<acars::Acars>,
    pub utc_sync: bool,
    pub frame_index: i32,
    pub active_khz: Vec<i32>,
    pub snr_db: f32,
    pub level_db: f32,
    pub cfo_hz: f64,
    pub bps: i32,
    pub slots: i32,
}

/// An aircraft in the table.
#[derive(Clone, Debug, Default)]
pub struct Aircraft {
    pub key: u32,
    pub icao: u32,
    pub ac_id: i32,
    pub gs_id: i32,
    pub reg: String,
    pub flight: String,
    pub logged_on: bool,
    pub pos: Option<(f64, f64)>,
    pub alt_ft: Option<i32>,
    pub pos_kind: String,
    pub track: Vec<(f64, f64, f64)>,
    pub messages: u64,
    pub freq_hz: f64,
    pub level_db: f32,
    pub last: f64,
}

/// A ground station in the table.
#[derive(Clone, Debug, Default)]
pub struct Station {
    pub id: i32,
    pub name: String,
    pub pos: Option<(f64, f64)>,
    pub squitters: u64,
    pub messages: u64,
    pub freq_hz: f64,
    pub utc_sync: bool,
    pub frame_index: i32,
    pub active_khz: Vec<i32>,
    pub level_db: f32,
    pub last: f64,
}

/// The HFDL receiver.
pub struct HfdlRx {
    rs: Option<Resampler>,
    tmp: Vec<Complex32>,
    buf: Vec<Complex32>,
    center: f64,
    want: Vec<f64>,
    chans: Vec<Chan>,
    chans_t0: f64,
    rebuild: bool,
    n_in: u64,
    bursts: Vec<Burst>,
    messages: VecDeque<Message>,
    aircraft: Vec<Aircraft>,
    stations: BTreeMap<i32, Station>,
    ac_icao: HashMap<u32, u32>,
    expiry: f64,
    good: u64,
    bad: u64,
    squitters: u64,
    positions: u64,
    acars_msgs: u64,
    by_rate: [u64; 4],
    last_good: f64,
    last_burst: f64,
    snr: f32,
    level: f32,
    next_report: f64,
    decodes: u64,
}
