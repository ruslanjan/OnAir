// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LoRa satellites (port of core/src/lorasat): LoRa frames from (and to) satellites on 137 - 440 MHz and 868 / 915 MHz. The LoRa
//! physical layer of the mesh crate with what a satellite adds: a Doppler shift of up to +-10 kHz at 436 MHz and +-20 kHz at 868
//! MHz, so the channel filter is widened by the largest shift of a pass, every spreading factor (and both common sync words) is
//! searched unless a preset says otherwise, and each good frame gives a point of the pass's Doppler curve.
//!
//! The presets are public knowledge only, written from what the operators and the community ground-station networks publish
//! (TinyGS, SatNOGS DB). NOTHING HERE WAS CHECKED AGAINST A REAL SIGNAL: every entry carries how sure we are.

use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use rusty_air_sdr_mode_mesh::phy::{
    ChanBuf, Channelizer, Demod, Params, RxFrame, TxFrame, auto_ldro, encode,
};
use rusty_air_sdr_mode_wxsat::util::Rng;
use std::collections::VecDeque;

mod lora_sat_receiver;
mod receiver_impl;

pub use lora_sat_receiver::*;

pub const ID: ModeId = ModeId("lora_satellites");
pub const RATE: f64 = 1.0e6;
pub const DEFAULT_MHZ: f64 = 436.8;

/// How sure a preset is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Confidence {
    Uncertain,
    Plausible,
    Documented,
}

/// A satellite / service setting.
#[derive(Clone, Copy, Debug)]
pub struct Preset {
    pub name: &'static str,
    pub mhz: f64,
    /// 0: unknown, the spreading factors are searched.
    pub sf: u32,
    pub bw_hz: f64,
    /// Sync word; None: 0x12 and 0x34 are tried.
    pub sync: Option<u8>,
    /// Ground devices transmit to the satellite: you hear the devices.
    pub uplink_only: bool,
    pub conf: Confidence,
}

pub const PRESETS: &[Preset] = &[
    pr(
        "FOSSA Systems pico-satellites (FOSSASAT-1B / FOSSASAT-2 family)",
        436.8,
        11,
        125e3,
        Some(0x12),
        false,
        Confidence::Uncertain,
    ),
    pr(
        "FOSSASAT-2 family (second frequency)",
        436.2,
        11,
        125e3,
        Some(0x12),
        false,
        Confidence::Uncertain,
    ),
    pr(
        "Tianqi constellation (Guodian Gaoke) downlink",
        400.45,
        0,
        500e3,
        None,
        false,
        Confidence::Uncertain,
    ),
    pr(
        "Lacuna Space - uplink channel 868.1 (EU868)",
        868.1,
        0,
        125e3,
        Some(0x34),
        true,
        Confidence::Plausible,
    ),
    pr(
        "Lacuna Space - uplink channel 868.3 (EU868)",
        868.3,
        0,
        125e3,
        Some(0x34),
        true,
        Confidence::Plausible,
    ),
    pr(
        "Lacuna Space - uplink channel 868.5 (EU868)",
        868.5,
        0,
        125e3,
        Some(0x34),
        true,
        Confidence::Plausible,
    ),
    pr(
        "Space LoRaWAN uplinks, US915 sub-band 2 (903.9 - 905.3)",
        904.6,
        0,
        125e3,
        Some(0x34),
        true,
        Confidence::Uncertain,
    ),
    pr(
        "FOSSASAT (401.703 MHz, settings from issue #229)",
        401.703,
        11,
        125e3,
        None,
        false,
        Confidence::Plausible,
    ),
    pr(
        "137.055 MHz LoRa telemetry, SF8 / 41.7 kHz (issue #229)",
        137.055,
        8,
        125e3 / 3.0,
        Some(0x12),
        false,
        Confidence::Plausible,
    ),
    pr(
        "Generic 70 cm LoRa cubesat, SF10 / 125 kHz",
        437.4,
        10,
        125e3,
        Some(0x12),
        false,
        Confidence::Uncertain,
    ),
];

const GM: f64 = 3.986004418e14;
const RE: f64 = 6371e3;
const C: f64 = 299_792_458.0;

#[derive(Clone, Debug, PartialEq)]
struct Settings {
    follow_dial: bool,
    /// None: SF7 - SF12 searched.
    sf: Option<u32>,
    /// None: 125, 250 and 500 kHz searched.
    bw: Option<f64>,
    sync: Option<u8>,
    preamble: u32,
    /// 0: from the frequency (LEO at 600 km).
    doppler_max: f64,
}

/// One Doppler-rate hypothesis of a channel: the channel samples with a frequency ramp of `-rate` Hz/s from `nref` taken out.
struct Hyp {
    rate: f64,
    nref: i64,
    buf: ChanBuf,
    decs: Vec<Demod>,
}

struct Chan {
    ch: Channelizer,
    scratch: ChanBuf,
    /// Channel samples so far.
    n: i64,
    base: i64,
    bw: f64,
    hyps: Vec<Hyp>,
}

#[derive(Clone, Debug)]
struct Point {
    t: f64,
    hz: f64,
    sf: u32,
    snr: f64,
}

pub struct LoraSatReceiver {
    rate: f64,
    cfg: Settings,
    dial_hz: f64,
    preset: Option<usize>,
    chans: Vec<Chan>,
    n_proc: i64,
    frames: Vec<RxFrame>,
    ok: u64,
    bad: u64,
    last_good: f64,
    last_cfo: f64,
    last_snr: f64,
    level: f32,
    dmax: f64,
    doppler: VecDeque<Point>,
    plan: String,
    dirty_table: bool,
    recent: VecDeque<(f64, Vec<u8>)>,
}

// ------------------------------------------------------------------ test signal

/// A pass in a straight line: Doppler = f v / c * (tca - t) / sqrt((t - tca)^2 + (d / v)^2).
#[derive(Clone, Copy, Debug)]
pub struct Pass {
    pub carrier_mhz: f64,
    pub speed: f64,
    pub closest_km: f64,
    pub tca: f64,
}

/// Test signal settings.
#[derive(Clone, Debug)]
pub struct LoraSatGenCfg {
    pub sf: u32,
    pub bw_hz: f64,
    pub sync: u8,
    /// SNR of a frame in its bandwidth.
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub sro_ppm: f64,
    pub period: f64,
    pub pass: Pass,
    /// Time of the pass at the start of the signal.
    pub pass_start: f64,
    /// The Doppler rate tilts each frame (off: the shift only).
    pub rate_on: bool,
    pub seed: u64,
}

/// LoRa beacons of a satellite pass over white noise: each frame at the pass's Doppler shift, tilted by its Doppler rate, the
/// symbol clock stretched with it. Nothing is transmitted: the samples only exist in memory or in a file.
pub struct LoraSatGen {
    c: LoraSatGenCfg,
    rate: f64,
    pos: u64,
    next_t: f64,
    n: u32,
    active: Vec<(TxFrame, f64)>,
    rng: Rng,
    sigma: f32,
    amp: f32,
    tmp: Vec<Complex32>,
}
