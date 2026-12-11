// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GPS L1 C/A test signal: a simulated sky of satellites seen from a known
//! place, each with its own ephemeris, full LNAV message (subframes 1 to 3,
//! subframe 4 page 18 with the ionosphere and UTC, dummy pages otherwise),
//! the orbit's delay and Doppler, the troposphere and the Klobuchar
//! ionosphere, at a C/N0 that follows the elevation, in white noise.
//!
//! The orbit here is computed by the generator's own arrangement of the
//! IS-GPS-200 model (inertial node, then the earth's rotation), not by the
//! receiver's code, so a mistake in one shows in the test.

use crate::acq::FS;
use crate::codes::{CA_LEN, ca_code_f32};
use crate::nav::{
    C, CHIP_RATE, Ephemeris, F_REL, GPS_PI, Iono, L1_HZ, MU, OMEGA_E, Utc, encode_ephemeris,
    encode_page18, encode_subframe, klobuchar, lla_to_ecef, put_bits, quantise, tlm_how,
    troposphere,
};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};

mod gps_sim;

use gps_sim::*;

/// The simulated week (2026-12-06 .. 12).
pub const SIM_WEEK: u16 = 2448;
/// Reference time of every ephemeris and clock.
const TOE: f64 = 201_600.0;

/// What the simulated sky looks like.
#[derive(Clone, Debug)]
pub struct SimConfig {
    pub seed: u64,
    pub lat: f64,
    pub lon: f64,
    pub height: f64,
    /// GPS time of week of the first sample. The default puts the start of
    /// subframe 1 three seconds after it, in the frame whose subframe 4 is page 18.
    pub start_tow: f64,
    /// C/N0 of a satellite at the zenith, dB-Hz (low ones are 6 dB weaker).
    pub cn0_top: f64,
    /// Noise power per complex sample.
    pub noise_power: f64,
    /// Radio frequency error at L1, Hz.
    pub cfo_hz: f64,
    /// Sample clock error, parts per million.
    pub sro_ppm: f64,
    pub max_sats: usize,
    /// Elevation mask of the simulated satellites, degrees.
    pub min_el: f64,
}

/// A satellite of the simulation (public for the tests).
#[derive(Clone, Debug)]
pub struct SimSat {
    pub eph: Ephemeris,
    pub cn0: f64,
    pub el: f64,
    pub az: f64,
}

struct Chan {
    sat: SimSat,
    words: [[u32; 10]; 3],
    /// The code three times over, times the amplitude.
    code3: Vec<f32>,
    // running state over one segment: code phase (chips << 32 from the start of
    // the code period the segment began in) and its step, the chip where the
    // data bit changes and the bits before and after it
    phase: u64,
    step: u64,
    edge: u64,
    bits: [f32; 2],
    /// Carrier phase and its step per sample (turns << 32).
    cphase: u32,
    cstep: u32,
    sf_cache: (i64, [u8; 300]),
}

/// 65536 samples of a unit Gaussian (inverse of the normal distribution at
/// evenly spaced probabilities), picked by random 16 bit indexes.
static GAUSS: std::sync::LazyLock<Vec<f32>> = std::sync::LazyLock::new(|| {
    (0..65_536)
        .map(|k| inv_normal((f64::from(k) + 0.5) / 65_536.0) as f32)
        .collect()
});

/// exp(+j 2 pi k / 4096).
static CARRIER: std::sync::LazyLock<Vec<Complex32>> = std::sync::LazyLock::new(|| {
    (0..4096)
        .map(|k| {
            let a = 2.0 * std::f64::consts::PI * f64::from(k) / 4096.0;
            Complex32::new(a.cos() as f32, a.sin() as f32)
        })
        .collect()
});

struct Rng(u64);

/// The simulated sky (usable on its own by tests and tools).
pub struct GpsSim {
    pub cfg: SimConfig,
    rx: [f64; 3],
    pub iono: Iono,
    pub utc: Utc,
    chans: Vec<Chan>,
    n: u64,
    rng: Rng,
    noise_sigma: f32,
    rate: f64,
}

/// The mode's test signal.
pub struct GpsGen {
    sim: GpsSim,
}
