// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The VDL Mode 2 test signal (the C++ `vdl2_gen.cpp`): aircraft around London and one ground station per channel. Ground stations
//! send ground station information frames (XID); aircraft establish the link (XID), then send ACARS free text, ADS-C reports, label 16
//! positions, X.25 call requests and CLNP data, FANS-1/A CPDLC envelopes and acknowledgements; the ground answers most I frames.
//! Bursts on one channel never overlap.

use super::acars::{adsc_basic_group, adsc_earth_ref_group, adsc_flight_id_group, adsc_text};
use super::frame::{self, CTRL_XID, PREAMBLE, control_i};
use super::rx::{DEFAULT_CENTER, RATE, europe};
use crate::common::{Rng, add_noise};
use crate::d8psk::{PulseTable, SYMBOL_RATE, Wave};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use rusty_air_sdr_vdl2::avlc::Addr;
use std::f64::consts::PI;

mod traffic;

const REGS: [&str; 24] = [
    "G-EUUA", "D-AIBC", "F-HBXA", "EI-DVM", "A6-EDA", "HB-JNA", "PH-BXA", "SE-ROA", "OO-SNA",
    "9H-QAA", "TC-JJA", "OE-LBA", "G-XLEA", "D-ABYA", "F-GZNA", "EC-MXV", "LN-RKA", "OY-KBA",
    "SP-LRA", "CS-TUA", "I-ADJA", "OH-LWA", "N784AV", "C-FIVA",
];
const FLIGHTS: [&str; 24] = [
    "BA0117", "LH0400", "AF1680", "EI0154", "EK0002", "LX0318", "KL1001", "SK0525", "SN2093",
    "KM0101", "TK1980", "OS0451", "BA0015", "LH0716", "AF0084", "IB3166", "DY1302", "SK1415",
    "LO0281", "TP1351", "AZ0201", "AY1331", "AV0121", "AC0855",
];
const DEST: [&str; 8] = [
    "OMDB", "KJFK", "LFPG", "EDDF", "EHAM", "LEMD", "LIRF", "EGLL",
];

/// Settings of the test signal.
#[derive(Clone, Debug)]
pub struct Options {
    pub aircraft: usize,
    pub seed: u64,
    /// Es/N0 of a burst at full level, dB (100 or more: no noise).
    pub snr_db: f64,
    /// Carrier offset of every burst, Hz.
    pub cfo_hz: f64,
    /// Sample clock error, ppm.
    pub clock_ppm: f64,
    /// More (> 1) or fewer messages.
    pub rate_factor: f64,
    pub channels: Vec<f64>,
    pub center: f64,
    /// Spread of the aircraft levels (dB below full) and carrier offsets (Hz).
    pub level_spread_db: f64,
    pub cfo_spread_hz: f64,
}

/// One burst on the air.
#[derive(Clone, Debug)]
pub struct TxBurst {
    pub t: f64,
    pub chan: usize,
    pub frames: Vec<Vec<u8>>,
    pub level_db: f64,
    pub car_off: f64,
}

struct Air {
    icao: u32,
    reg: String,
    flight: String,
    chan: usize,
    lat: f64,
    lon: f64,
    trk: f64,
    kt: f64,
    alt: i32,
    level_db: f64,
    car_off: f64,
    step: u32,
    ns: u8,
    nr: u8,
    msg: u32,
    blk: u32,
}

struct Gs {
    addr: u32,
    lat: f64,
    lon: f64,
    airports: &'static str,
    car_off: f64,
}

/// kind 0 aircraft, 1 ground station, 2 a reply already built
struct Ev {
    t: f64,
    kind: u8,
    who: usize,
    frames: Vec<Vec<u8>>,
}

/// The traffic model: bursts in time order.
pub struct Traffic {
    o: Options,
    rng: Rng,
    air: Vec<Air>,
    gs: Vec<Gs>,
    busy: Vec<f64>,
    q: Vec<Ev>,
    held: Vec<TxBurst>,
}

/// The generator.
pub struct Vdl2Gen {
    o: Options,
    fs_eff: f64,
    amp0: f64,
    sigma: f32,
    traffic: Traffic,
    noise: Rng,
    next: TxBurst,
    waves: Vec<Wave>,
    pos: i64,
    table: PulseTable,
    /// Every frame sent so far, with its time and channel (for the tests).
    pub sent: Vec<(f64, f64, Vec<u8>)>,
    pub keep_log: bool,
}
