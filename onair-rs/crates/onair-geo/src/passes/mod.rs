// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Satellite passes: two-line elements, the SGP4/SDP4 propagator (the
//! pure-Rust `sgp4` crate), look angles from an observer, the pass search
//! (rise, culmination, set), Doppler, the sub-satellite point, the footprint
//! and the ground track. Port of `core/src/geo/passes.cpp` and the satellite
//! parts of `core/src/geo/maplayers.cpp` and `sat_plan.cpp`.
//!
//! Elements come from text (a file or what the user pasted): nothing here
//! uses the network.

use sgp4::chrono::NaiveDate;
use sgp4::{Constants, Elements, MinutesSinceEpoch};
use std::f64::consts::PI;

mod orbit;
mod sky;

pub use sky::{PassTracker, TrackStep, pass_track, sky_xy};

pub use orbit::{
    doppler_hz, find_passes, find_passes_peak, footprint_radius_km, geo_look, gmst, ground_track,
    look_at, match_pass, parse_tle_text, sub_point, tle_age_days, tle_checksum_ok, tle_freshness,
    tle_update_due,
};

const DEG: f64 = PI / 180.0;
/// Speed of light, km/s.
pub const C_KMS: f64 = 299_792.458;
const OMEGA_E: f64 = 7.292_115e-5;
const WGS84_A: f64 = 6378.137;
const WGS84_F: f64 = 1.0 / 298.257_223_563;
/// Most satellites read from one text.
pub const MAX_SATS: usize = 30_000;

/// One satellite with its propagator.
#[derive(Clone)]
pub struct Satellite {
    pub name: String,
    pub norad: u64,
    /// Unix seconds of the epoch of the elements.
    pub epoch_unix: f64,
    pub incl_deg: f64,
    /// Revolutions per day.
    pub mean_motion: f64,
    k: Constants,
}

/// Where the user stands.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Observer {
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub alt_km: f64,
}

/// Look angles of a satellite.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Look {
    pub az_deg: f64,
    pub el_deg: f64,
    pub range_km: f64,
    /// Positive: moving away (the received frequency is lower).
    pub range_rate_kms: f64,
}

/// One pass.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Pass {
    /// Unix seconds: rise, set and the highest point.
    pub aos: f64,
    pub los: f64,
    pub tca: f64,
    pub max_el_deg: f64,
    pub aos_az_deg: f64,
    pub los_az_deg: f64,
}

/// How old an orbit is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TleFresh {
    Fresh,
    Ageing,
    Stale,
    Expired,
}

/// Follows the Doppler shift of a pass: the frequency to tune at a time,
/// retuned only when it moved more than `tolerance_hz` (so the radio is not
/// retuned every frame).
#[derive(Debug, Clone)]
pub struct DopplerFollower {
    pub nominal_hz: f64,
    pub tolerance_hz: f64,
    last: Option<f64>,
    pub retunes: u32,
}

/// Satellites with an `{name, norad, downlink}` that the passes panel
/// offers before the user loads elements. (Frequencies only; elements age,
/// so none are built in.)
pub const DOWNLINKS: &[(&str, u64, f64)] = &[
    ("ISS (ZARYA)", 25544, 145.800e6),
    ("NOAA 15", 25338, 137.620e6),
    ("NOAA 18", 28654, 137.9125e6),
    ("NOAA 19", 33591, 137.100e6),
    ("METEOR-M2 3", 57166, 137.900e6),
    ("METEOR-M2 4", 59051, 137.900e6),
];

#[cfg(test)]
mod sky_tests;
#[cfg(test)]
mod tests;
