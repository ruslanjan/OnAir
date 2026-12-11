// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! HFDL test signal (C++ `hfdl_gen.cpp`): ground stations and aircraft on HFDL channels, PSK bursts shaped by a root
//! raised cosine (roll-off 0.35, 1800 baud) with the real burst structure, optionally through an HF channel of several
//! paths with Rayleigh fading (a sum of sinusoids with Gaussian Doppler frequencies). Traffic: every ground station
//! sends a squitter in slot 0 of every 32 s frame; aircraft log on, then send performance and frequency data with their
//! position and ACARS downlinks, and get ACARS uplinks; every data rate is used. Synthetic content only.

use super::chan::{cubic_at, rrc};
use super::layers::*;
use crate::util::Noise;
use num_complex::{Complex32 as C, Complex64};
use rusty_air_sdr_hfdl::{phy, stations};
use std::f64::consts::PI;

mod traffic;

pub use traffic::*;

const SPS: usize = 8;
const SPAN: i64 = 6;

/// One propagation path.
#[derive(Clone, Copy, Debug, Default)]
pub struct Path {
    pub delay_sec: f64,
    pub gain_db: f64,
    /// Two-sided Doppler spread.
    pub spread_hz: f64,
    pub shift_hz: f64,
}

/// One burst as a waveform at 8 samples a symbol around 0 Hz; `bb[0]` lies 6 symbols before the first symbol.
pub struct Wave {
    pub bb: Vec<C>,
}

/// One burst of the traffic.
#[derive(Clone, Debug)]
pub struct TxBurst {
    pub t: f64,
    pub chan: usize,
    pub m1: usize,
    pub pdu: Vec<u8>,
    pub level_db: f64,
    pub car_off_hz: f64,
}

#[derive(Clone)]
struct Air {
    icao: u32,
    reg: String,
    flight: String,
    chan: usize,
    step: u8,
    ac_id: u8,
    lat: f64,
    lon: f64,
    dlat: f64,
    dlon: f64,
    level: f64,
    cfo: f64,
}

/// The traffic of a few ground stations and aircraft.
pub struct Traffic {
    /// Dial frequencies and the ground station on each.
    pub chans: Vec<(f64, u8)>,
    air: Vec<Air>,
    frame: u32,
    pending: Vec<TxBurst>,
    rate_factor: f64,
}

struct Live {
    w: Wave,
    start: f64,
    car: f64,
    amp: f32,
    phase: f64,
}

/// The real-time test signal: the traffic of three ground stations around 8.9 MHz (8927 kHz San Francisco, 8942 kHz
/// Shannon, 8977 kHz Shannon / Reykjavik in the table) and six aircraft, with a little noise.
pub struct HfdlGen {
    fs: f64,
    center: f64,
    traffic: Traffic,
    next: TxBurst,
    live: Vec<Live>,
    pos: u64,
    n: u64,
    noise: Noise,
}

/// The channels of the test signal.
pub const DEMO_CHANNELS: [(f64, u8); 3] = [(8.927e6, 1), (8.942e6, 7), (8.977e6, 3)];
