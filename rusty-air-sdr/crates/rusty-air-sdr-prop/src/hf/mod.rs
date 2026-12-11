// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! HF sky-wave prediction after ITU-R P.533-14 (08/2019), written from the
//! recommendation text. Port of `core/src/prop/hf_p533.cpp`.
//!
//! * Ionosphere: ITU-R P.1239-4: the CCIR (Oslo 1966) numerical maps of
//!   foF2 and M(3000)F2 at R12 = 0 and 100, evaluated with the modified dip
//!   of an epoch-1960 sixth-order field model at 300 km (DGRF 1960); foE of
//!   section 4; the decile factors of foF2 (Tables 2 and 3).
//! * Basic MUF of E and F2 modes (P.533 section 3, P.1240-2 eqs. (3)-(6)),
//!   operational MUF (P.1240-2 Table 1), E-layer screening (section 4).
//! * Mirror heights and elevation angles (5.1), up to 3 E and 6 F2 modes up
//!   to 9000 km (5.2) with the ray-path loss; the composite long-path method
//!   beyond 7000 km (5.3) and the 7000-9000 km interpolation (5.4).
//! * Available power and SNR (sections 6, 7), noise after ITU-R P.372-18,
//!   decile deviations, and the basic circuit reliability (10.1).
//!
//! Deviation from the text, on purpose (as in the C++): the absorption uses
//! the closed-form CCIR Report 252 expression at the two 90 km penetration
//! points of every hop. The CCIR coefficients come from the ccirNN.asc
//! files of the IRI distribution.

use crate::basics::{atmospheric_fa, bearing_deg, destination, great_circle_km};
use crate::tables::{CCIR, DGRF1960, FOF2_DECILE};
use std::f64::consts::PI;

mod coefs;
mod field;
mod predict;

use coefs::{
    absorption_hop_db, ccir, cp_at, dmax_km, elevation_deg, f2_mirror_km, f2_muf, geo_functions,
    ground_to_height_km, incidence_sec, lh_at, map_coefs, month_index, season_of, signal_deciles,
    slant_km, time_series,
};
pub use field::mag_field;
use field::{long_path_field, short_path_field};
pub use predict::{
    chart, fo_e, fo_f2, fo_f2_day, fo_f2_decile_factor, geomagnetic_lat_deg, gyro_mhz, m3000_f2,
    modip_deg, noise, predict, r12_from_sfi, sfi_from_r12, solar_zenith_deg, subsolar_lat_deg,
};

const DEG: f64 = PI / 180.0;
const R0: f64 = 6371.0;
const LZ: f64 = 8.72;
const LY: f64 = -0.14;

// a great-circle path
struct Gc {
    la1: f64,
    lo1: f64,
    d: f64,
    brg: f64,
}

const QF: [usize; 9] = [12, 12, 9, 5, 2, 1, 1, 1, 1];
const QM: [usize; 7] = [7, 8, 6, 3, 2, 1, 1];

#[derive(Clone, Copy)]
struct F2Cp {
    fo_f2: f64,
    m3000: f64,
    fo_e: f64,
    f_h: f64,
}

// P.533 Table 2: auroral and other losses Lh
// [range <= 2500 km, > 2500][season][geomagnetic latitude band 77.5, 72.5 .. 42.5][time block]
#[rustfmt::skip]
const LH: [[[[f32; 8]; 8]; 3]; 2] = [
 [[[2.0,6.6,6.2,1.5,0.5,1.4,1.5,1.0],[3.4,8.3,8.6,0.9,0.5,2.5,3.0,3.0],[6.2,15.6,12.8,2.3,1.5,4.6,7.0,5.0],[7.0,16.0,14.0,3.6,2.0,6.8,9.8,6.6],
   [2.0,4.5,6.6,1.4,0.8,2.7,3.0,2.0],[1.3,1.0,3.2,0.3,0.4,1.8,2.3,0.9],[0.9,0.6,2.2,0.2,0.2,1.2,1.5,0.6],[0.4,0.3,1.1,0.1,0.1,0.6,0.7,0.3]],
  [[1.4,2.5,7.4,3.8,1.0,2.4,2.4,3.3],[3.3,11.0,11.6,5.1,2.6,4.0,6.0,7.0],[6.5,12.0,21.4,8.5,4.8,6.0,10.0,13.7],[6.7,11.2,17.0,9.0,7.2,9.0,10.9,15.0],
   [2.4,4.4,7.5,5.0,2.6,4.8,5.5,6.1],[1.7,2.0,5.0,3.0,2.2,4.0,3.0,4.0],[1.1,1.3,3.3,2.0,1.4,2.6,2.0,2.6],[0.5,0.6,1.6,1.0,0.7,1.3,1.0,1.3]],
  [[2.2,2.7,1.2,2.3,2.2,3.8,4.2,3.8],[2.4,3.0,2.8,3.0,2.7,4.2,4.8,4.5],[4.9,4.2,6.2,4.5,3.8,5.4,7.7,7.2],[6.5,4.8,9.0,6.0,4.8,9.1,9.5,8.9],
   [3.2,2.7,4.0,3.0,3.0,6.5,6.7,5.0],[2.5,1.8,2.4,2.3,2.6,5.0,4.6,4.0],[1.6,1.2,1.6,1.5,1.7,3.3,3.1,2.6],[0.8,0.6,0.8,0.7,0.8,1.6,1.5,1.3]]],
 [[[1.5,2.7,2.5,0.8,0.0,0.9,0.8,1.6],[2.5,4.5,4.3,0.8,0.3,1.6,2.0,4.8],[5.5,5.0,7.0,1.9,0.5,3.0,4.5,9.6],[5.3,7.0,5.9,2.0,0.7,4.0,4.5,10.0],
   [1.6,2.4,2.7,0.6,0.4,1.7,1.8,3.5],[0.9,1.0,1.3,0.1,0.1,1.0,1.5,1.4],[0.6,0.6,0.8,0.1,0.1,0.6,1.0,0.5],[0.3,0.3,0.4,0.0,0.0,0.3,0.5,0.4]],
  [[1.0,1.2,2.7,3.0,0.6,2.0,2.3,1.6],[1.8,2.9,4.1,5.7,1.5,3.2,5.6,3.6],[3.7,5.6,7.7,8.1,3.5,5.0,9.5,7.3],[3.9,5.2,7.6,9.0,5.0,7.5,10.0,7.9],
   [1.4,2.0,3.2,3.8,1.8,4.0,5.4,3.4],[0.9,0.9,1.8,2.0,1.3,3.1,2.7,2.0],[0.6,0.6,1.2,1.3,0.8,2.0,1.8,1.3],[0.3,0.3,0.6,0.6,0.4,1.0,0.9,0.6]],
  [[1.9,3.8,2.2,1.1,2.1,1.2,2.3,2.4],[1.9,4.6,2.9,1.3,2.2,1.3,2.8,2.7],[4.4,6.3,5.9,1.9,3.3,1.7,4.4,4.5],[5.5,8.5,7.6,2.6,4.2,3.2,5.5,5.7],
   [2.8,3.8,3.7,1.4,2.7,1.6,4.5,3.2],[2.2,2.4,2.2,1.0,2.2,1.2,4.4,2.5],[1.4,1.6,1.4,0.6,1.4,0.8,2.9,1.6],[0.7,0.8,0.7,0.3,0.7,0.4,1.4,0.8]]]];

#[derive(Clone, Copy)]
struct Cp {
    lat: f64,
    lon: f64,
    c: F2Cp,
}

/// One propagation mode.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Mode {
    /// 'E' or 'F'.
    pub layer: char,
    pub hops: u32,
    pub hop_km: f64,
    pub elev_deg: f64,
    pub mirror_km: f64,
    pub basic_muf_mhz: f64,
    pub absorption_db: f64,
    pub above_muf_db: f64,
    pub ground_db: f64,
    pub auroral_db: f64,
    pub loss_db: f64,
    pub field_dbuv: f64,
    pub delay_ms: f64,
    /// An F2 mode screened by the E layer (not counted).
    pub screened: bool,
}

/// A circuit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Path {
    pub tx_lat: f64,
    pub tx_lon: f64,
    pub rx_lat: f64,
    pub rx_lon: f64,
    pub year: i32,
    pub month: u32,
    pub day: u32,
    pub utc_hour: f64,
    /// 12-month smoothed sunspot number.
    pub r12: f64,
    /// 12-month smoothed 10.7 cm flux; None: from R12.
    pub sfi12: Option<f64>,
    pub f_mhz: f64,
    /// Into the antenna.
    pub tx_power_dbw: f64,
    pub tx_gain_dbi: f64,
    pub rx_gain_dbi: f64,
    pub bandwidth_hz: f64,
    pub required_snr_db: f64,
    /// 0 quiet rural .. 3 city.
    pub noise_env: usize,
    pub atmospheric_noise: bool,
    /// Receiver noise above the external noise, added as power (dB above kTB; None: none).
    pub extra_noise_db: Option<f64>,
}

/// External noise and its decile deviations (dB).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Noise {
    pub fa_db: f64,
    pub man_db: f64,
    pub gal_db: f64,
    pub atm_db: f64,
    pub du: f64,
    pub dl: f64,
}

/// The prediction of a circuit.
#[derive(Debug, Clone, PartialEq)]
pub struct Prediction {
    pub valid: bool,
    pub dist_km: f64,
    /// 0 ray paths (< 7000 km), 1 composite long path (> 9000 km), 2 interpolated.
    pub method: u8,
    pub basic_muf_mhz: f64,
    pub op_muf_mhz: f64,
    /// MUF exceeded 90 % / 10 % of the days.
    pub owf_mhz: f64,
    pub hpf_mhz: f64,
    /// Probability that the ionosphere supports the frequency.
    pub muf_prob: f64,
    pub field_dbuv: f64,
    pub pr_dbw: f64,
    pub noise: Noise,
    pub snr_db: f64,
    pub snr_lower_db: f64,
    pub snr_upper_db: f64,
    /// Basic circuit reliability 0..1.
    pub reliability: f64,
    pub luf_long_mhz: f64,
    pub fo_f2_mid: f64,
    pub fo_e_mid: f64,
    pub m3000_mid: f64,
    pub modes: Vec<Mode>,
    pub best_mode: Option<usize>,
}

/// An hour x frequency map of reliability and SNR, with the MUF and a
/// median-SNR LUF per hour.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Chart {
    pub freq_mhz: Vec<f64>,
    /// [hour * nf + i]
    pub rel: Vec<f32>,
    pub snr: Vec<f32>,
    pub muf: [f64; 24],
    pub owf: [f64; 24],
    /// 0: none that hour.
    pub luf: [f64; 24],
}

/// 160 m to 10 m.
pub const HAM_BANDS_MHZ: [f64; 10] = [1.84, 3.6, 5.35, 7.1, 10.12, 14.1, 18.1, 21.1, 24.9, 28.2];

#[cfg(test)]
mod tests;
