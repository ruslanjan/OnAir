// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! UAT, the 978 MHz Universal Access Transceiver (RTCA DO-282B): ADS-B and TIS-B downlink messages of aircraft and
//! the FIS-B uplink of ground stations (weather text, NEXRAD blocks, NOTAM / AIRMET / SIGMET overlays).
//! Port of the C++ `core/src/uat`: the demodulator with soft-decision erasures, the message layer of `rust/rusty_air_sdr_uat`,
//! the display text of dump978's `uat_decode.c`, the aircraft tracker and the FIS-B product views.

pub mod demod;
pub mod display;
pub mod fisb;
pub mod rs;
pub mod signal;

#[cfg(test)]
mod tests;

use crate::util::{clean, db, hex};
use demod::{Demod, RawFrame};
use rusty_air_sdr_core::{Complex32, Decode, ModeId, Param, Receiver, RxOutput, RxStatus, TableOut};
use rusty_air_sdr_uat::downlink::{self, Adsb, Math};
use rusty_air_sdr_uat::uplink;
use std::collections::{BTreeMap, VecDeque};

mod uat_rx;
mod uat_rx_receiver;

pub use uat_rx::*;

const REPORT_SEC: f64 = 0.25;
const MAX_AIRCRAFT: usize = 10_000;
const MAX_LOG: usize = 64;
const MAX_FISB: usize = 64;
const MAX_NEXRAD: usize = 4000;
const NEXRAD_KEEP_SEC: f64 = 900.0;
const MAX_STATIONS: usize = 200;

const MATH: Math = Math {
    atan2: f64::atan2,
    sqrt: f64::sqrt,
};

/// What one aircraft is known to be doing.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Aircraft {
    pub icao: u32,
    pub callsign: String,
    pub squawk: Option<u32>,
    pub alt_ft: Option<i32>,
    pub geo_alt_ft: Option<i32>,
    pub pos: Option<(f64, f64)>,
    pub speed_kt: Option<u16>,
    pub heading_deg: Option<f32>,
    pub vrate_fpm: Option<i32>,
    pub ground: bool,
    pub tisb: bool,
    pub nic: u8,
    pub category: String,
    pub messages: u64,
    pub level_db: f32,
    pub last: f64,
}

/// What a frame said.
#[derive(Clone, Debug, PartialEq)]
pub enum Kind {
    Adsb,
    Tisb,
    Fisb,
    Other,
}

/// One decoded frame.
#[derive(Clone, Debug)]
pub struct Decoded {
    pub kind: Kind,
    pub summary: String,
    /// dump978's display text.
    pub text: String,
    pub hex: String,
    pub ac: Option<Aircraft>,
    /// FIS-B products of an uplink: (product id, name, text).
    pub products: Vec<(u16, String, String)>,
    pub nexrad: Vec<fisb::NexradBlock>,
    pub overlays: Vec<fisb::Overlay>,
    /// Ground station of an uplink: position, slot, TIS-B site.
    pub station: Option<(f64, f64, u8, u8)>,
}

struct LogRow {
    time: f64,
    kind: &'static str,
    address: String,
    summary: String,
    level: f32,
}

struct Station {
    lat: f64,
    lon: f64,
    slot: u8,
    site: u8,
    frames: u64,
    last: f64,
}

/// The UAT receiver.
pub struct UatRx {
    demod: Demod,
    frames: Vec<RawFrame>,
    buf: Vec<Complex32>,
    aircraft: BTreeMap<u32, Aircraft>,
    log: VecDeque<LogRow>,
    fisb: VecDeque<(f64, String, String)>,
    nexrad: BTreeMap<(u16, u32), (f64, fisb::NexradBlock)>,
    overlays: VecDeque<fisb::Overlay>,
    stations: Vec<Station>,
    expiry: f64,
    good: u64,
    last_good: f64,
    snr: Option<f32>,
    level: f32,
    next_report: f64,
    decodes: u64,
}
