// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Iridium test signal (port of `core/src/iridium/iridium_gen.cpp`): the satellites of a simple Iridium constellation model
//! (66 satellites, 6 planes, 780 km, 86.4 degrees) seen from Dubai, each sending ring alerts (IRA) on the simplex channels,
//! broadcast (IBC) and sync (ISY) bursts on its broadcast channel, pager messages (MSG), ACARS and SafetyCast in short burst
//! data (IDA) and voice-like traffic bursts, with the Doppler shift and rate of its pass. DQPSK at 25 ksym/s, root raised cosine 0.4.

use super::frame::{build_ibc, build_ida, build_ira, build_isy, build_msg_parts, build_voice_like};
use super::phy::{
    PREAMBLE_LONG, PREAMBLE_SHORT, RRC_ALPHA, SYMBOL_RATE, UW_LEN, burst_symbols, channel_hz,
};
use super::sbd::{build_sbd_acars, build_sbd_safetycast, split_ida};
use crate::util::{Noise, lagrange4, rrc_taps};
use rusty_air_sdr_core::{Complex32 as C, Generator, ModeId};
use std::f64::consts::PI;
use std::sync::OnceLock;

mod iridium_gen;
mod render;

pub use render::*;

const OS: usize = 32; // samples per symbol of the shaped baseband
const FSB: f64 = SYMBOL_RATE * OS as f64;
const S2: f32 = std::f32::consts::FRAC_1_SQRT_2;
const PT: [C; 4] = [
    C::new(S2, S2),
    C::new(-S2, S2),
    C::new(-S2, -S2),
    C::new(S2, -S2),
];

/// 2026-10-07 12:00:00 UTC: Iridium time of the generator's first sample.
pub const SYNTH_EPOCH: f64 = 1_791_374_400.0;

/// One burst for tests and the generator.
#[derive(Clone, Debug)]
pub struct TestBurst {
    pub bits: Vec<u8>,
    pub downlink: bool,
    pub preamble: usize,
    pub start_sec: f64,
    pub freq_hz: f64,
    pub doppler_rate: f64,
    pub amplitude: f32,
    pub phase: f64,
}

struct Shaped {
    s: Vec<C>,
    delay: usize,
    ts: f64,
    f: f64,
    dr: f64,
    phase: f64,
}

// ---------------------------------------------------------------- constellation model
const RE: f64 = 6378.137;
const MU: f64 = 398_600.441_8;
const ALT_KM: f64 = 780.0;
const WE: f64 = 7.292_115_9e-5;
const CLIGHT: f64 = 299_792.458;
const OBS_LAT: f64 = 25.2048;
const OBS_LON: f64 = 55.2708;
const RAAN0: f64 = OBS_LON - 2.0 * 31.6 - 3.0;

type V3 = [f64; 3];

/// A satellite of the model as seen from the observer.
#[derive(Clone, Copy, Debug, Default)]
pub struct SkySat {
    pub id: i32,
    pub lat: f64,
    pub lon: f64,
    pub alt_km: f64,
    pub elev_deg: f64,
    pub doppler_hz: f64,
    pub doppler_rate: f64,
}

pub const PAGER_TEXTS: [&str; 4] = [
    "MEET AT GATE 4 AT 1530 BRING PASSPORTS",
    "CALL OFFICE ASAP RE SHIPMENT 2231. CUSTOMS NEED THE INVOICE AND THE PACKING LIST BEFORE 1700 TODAY",
    "WX DXB 34C WIND 330/12 VIS 8KM NOSIG",
    "ETA PORT RASHID 0600 LT. CREW 14 ALL WELL. REQUEST FRESH WATER 40T AND PROVISIONS ON ARRIVAL. MASTER",
];
pub const PAGER_RIC: [i32; 4] = [1234567, 2201844, 3349120, 3410002];
/// (registration, label, block id, text, from the aircraft, flight)
pub const ACARS: [(&str, &str, u8, &str, bool, &str); 3] = [
    (
        "A6-EDA",
        "RA",
        b'A',
        "WX DXB 34C WIND 330/12KT VIS 10KM NOSIG QNH 1006",
        false,
        "",
    ),
    (
        "A6-BLK",
        "H1",
        b'2',
        "#M1BPOSN25123E056456,PARAR,125000,370,TOTOX,130000,ORMAR",
        true,
        "EK0501",
    ),
    (
        "A7-BCA",
        "RA",
        b'C',
        "REVISED ETA 1645Z FUEL ON BOARD CONFIRM",
        false,
        "",
    ),
];
pub const SAFETYCAST_TEXT: &str = "NAVAREA IX 231/26\r\nPERSIAN GULF. DREDGING OPERATIONS IN PROGRESS NEAR 25-34N 056-24E. VESSELS KEEP CLEAR";

/// Configuration of the test signal.
#[derive(Clone, Debug)]
pub struct GenConfig {
    /// Es/N0 of a burst from a satellite at the zenith, dB (lower satellites up to 4 dB less).
    pub esn0_db: f64,
    pub cfo_hz: f64,
    pub sro_ppm: f64,
    /// Satellites sending at once, 1 to 4.
    pub n_sats: usize,
    pub seed: u32,
    pub voice: bool,
    pub doppler: bool,
    pub sbd: bool,
    /// Centre of the band the output covers, Hz.
    pub centre_hz: f64,
}

struct Slot {
    t0: f64,
    t1: f64,
    f: f64,
}

pub struct IridiumGen {
    id: ModeId,
    rate: f64,
    cfg: GenConfig,
    t_start: f64,
    rng: Noise,
    noise: Noise,
    sigma: f64,
    amp: f32,
    dt: f64,
    duplex: Vec<i32>,
    produced: u64,
    next_frame: i64,
    msg_idx: usize,
    msg_parts: Vec<Vec<u8>>,
    ida_parts: Vec<Vec<u8>>,
    ida_ctr: i32,
    ida_ch: i32,
    ida_sat: i32,
    ida_down: bool,
    sbd_idx: usize,
    busy: Vec<Slot>,
    pend: Vec<Shaped>,
}
