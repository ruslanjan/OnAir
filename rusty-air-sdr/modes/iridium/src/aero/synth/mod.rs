// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Inmarsat Aero test signal (port of aero_gen.cpp): P channels carrying system tables, logons and ACARS uplinks to six aircraft
//! over the Gulf and the Indian Ocean, plus position reports from the aircraft (sent as downlinks on the same channels so the map has
//! something to show; a real P channel carries uplinks only). The C++ sends five of the six reports as ADS-C, which this port does not
//! decode, so here every aircraft sends the ARINC 702 text "POS" report. The aircraft fly 20 times faster than real.
//! Channels relative to the tuned frequency: 10500 bit/s at -50 kHz, 1200 bit/s at +150 kHz, 600 bit/s at +100 kHz, each with
//! its own small carrier offset and a slow drift.

use super::demod::Modulator;
use super::phy::{FrameEncoder, frame_format, header, su_set_crc};
use super::su::{self, Acars, Logon, Su};
use crate::util::Noise;
use rusty_air_sdr_core::{Complex32 as C, Generator, ModeId};
use std::collections::VecDeque;
use std::f64::consts::PI;

mod aero_gen;

pub use aero_gen::*;

pub struct Plane {
    pub aes: u32,
    pub reg: &'static str,
    pub flight: &'static str,
}

pub const PLANES: [Plane; 6] = [
    Plane {
        aes: 0x896411,
        reg: "A6-EUA",
        flight: "EK0501",
    },
    Plane {
        aes: 0x8963A2,
        reg: "A6-ETA",
        flight: "EY0234",
    },
    Plane {
        aes: 0x06A1C3,
        reg: "A7-BAB",
        flight: "QR0960",
    },
    Plane {
        aes: 0x800B21,
        reg: "VT-ANA",
        flight: "AI0995",
    },
    Plane {
        aes: 0x76CC45,
        reg: "9V-SMF",
        flight: "SQ0495",
    },
    Plane {
        aes: 0x70C072,
        reg: "A4O-SA",
        flight: "WY0601",
    },
];

pub const SCRIPT: [(usize, &str, &str); 12] = [
    (0, "H1", "WX OMDB 071300Z 32012KT CAVOK 35/17 Q1008 NOSIG"),
    (2, "5Z", "/DOH OPS GATE C12 STAND 214 ETA 1415Z PAX CONX 38"),
    (4, "SA", "0EV142652V"),
    (3, "_d", ""),
    (
        5,
        "H1",
        "ATIS OOMS INFO D 1350Z RWY 08 ILS EXP 04012KT 9999 FEW030 33/21 Q1006",
    ),
    (
        1,
        "H1",
        "WX VOMM 071330Z 09008KT 6000 HZ SCT020 31/26 Q1004 VABB 071330Z 27010KT 3000 HZ NSC 30/24 Q1005",
    ),
    (0, "5Z", "/EK OPS PLS ADVISE FUEL REMAINING ON ARR DXB"),
    (
        4,
        "H1",
        "FREE TEXT CREW REST AREA RESET DONE NO FURTHER ACTION MX CONTROL SIN",
    ),
    (2, "SA", "0LS1405K2"),
    (
        3,
        "H1",
        "ROUTE AMDT AFTER RASKI DCT PRA L301 THEN AS FILED TO VOMM",
    ),
    (1, "5Z", "/AUH OPS NEW STAND 63 ARR BELT 4"),
    (5, "_d", ""),
];

pub const GES: i32 = 5;

/// (lat, lon, track deg, knots, altitude ft)
const ROUTES: [(f64, f64, f64, f64, i32); 6] = [
    (25.60, 56.80, 105.0, 480.0, 37000),
    (24.10, 60.20, 95.0, 470.0, 39000),
    (23.20, 64.10, 125.0, 490.0, 35000),
    (20.50, 66.20, 300.0, 460.0, 33000),
    (14.80, 71.90, 290.0, 485.0, 38000),
    (22.30, 59.60, 140.0, 450.0, 36000),
];
const TIME_SCALE: f64 = 20.0;
const START_SEC: f64 = 12.0 * 3600.0 + 50.0 * 60.0;

const TAPS: usize = 8;
const PHASES: usize = 1024;

#[derive(Clone, Copy, Debug)]
pub struct GenConfig {
    /// 1 = 600, 2 = 1200, 4 = 10500 bit/s
    pub mask: u32,
    pub seed: u64,
    /// Eb/N0 per channel bit, dB
    pub ebn0_db: f64,
    /// no built-in carrier offsets and drift
    pub clean: bool,
    pub cfo_hz: f64,
    pub drift_hz_per_s: f64,
    pub sro_ppm: f64,
    /// > 0: the noise level the Eb/N0 refers to (per component), and no noise is added (the caller adds it)
    pub ref_sigma: f64,
    /// where the loop of uplink messages and position reports starts
    pub first_script: usize,
}

struct Chan {
    idx: usize,
    rate: u32,
    base_hz: f64,
    own_cfo: f64,
    drift_amp: f64,
    fs_g: f64,
    amp: f64,
    enc: FrameEncoder,
    modu: Modulator,
    inp: Vec<C>,
    in_base: i64,
    pos: f64,
    step: f64,
    phase: f64,
    frame_no: u64,
    frame_secs: f64,
    queue: VecDeque<Su>,
    next_msg: f64,
    next_pos: f64,
    pos_no: usize,
    script: usize,
    table_part: i32,
    next_logon: usize,
    next_logon_at: f64,
    next_cycle_at: f64,
    rng: Noise,
}

/// What the generator sent (for the tests).
#[derive(Default)]
pub struct Sent {
    pub messages: Vec<(usize, f64, Acars)>,
    pub logons: Vec<(usize, f64, Logon)>,
}

pub struct AeroGen {
    id: ModeId,
    rate: f64,
    cfg: GenConfig,
    sigma: f64,
    noise: Noise,
    ch: Vec<Chan>,
    tab: Vec<f32>,
    tmp: Vec<C>,
    out_count: u64,
    pub record: bool,
    pub sent: Sent,
}

/// (bit, rate, offset from the tuned frequency, own carrier offset, drift amplitude)
pub const CHANNELS: [(u32, u32, f64, f64, f64); 3] = [
    (4, 10500, -50e3, 1830.0, 40.0),
    (2, 1200, 150e3, -2460.0, 30.0),
    (1, 600, 100e3, 970.0, 25.0),
];
