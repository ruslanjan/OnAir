// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The data feed formats (C++ `core/src/net/feeds_fmt.cpp`): SBS-1
//! BaseStation, Beast binary, KISS, APRS-IS, acarsdec JSON, GNSS NMEA and the
//! BLE / LoRa JSON lines. References: the dump1090 / readsb `net_io.c`
//! writers (SBS, Beast), the KISS protocol (Chepponis / Karn 1987), the
//! aprs-is.net IGate and q construct pages, acarsdec's JSON output.

use crate::policy::json_string;

mod gnss;
mod sbs;

pub use gnss::{acars_json, ble_json, from_hex, gnss_gga, gnss_gsa, gnss_gsv, gnss_rmc, lora_json};
pub use sbs::{
    aprs_is_line, aprs_is_login, ax25_ui, beast_frame, beast_signal, kiss_frame, sbs_line,
    sbs_type, utc_parts,
};

pub const VERSION: &str = env!("CARGO_PKG_VERSION");

// ---------------------------------------------------------------- ADS-B

/// What an SBS line needs of one Mode S message (from a decode's fields).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ModeS {
    pub df: i32,
    pub tc: i32,
    pub icao: u32,
    pub non_icao: bool,
    pub callsign: Option<String>,
    pub altitude_ft: Option<i64>,
    pub speed_kt: Option<f64>,
    pub track_deg: Option<f64>,
    pub vrate_fpm: Option<i64>,
    pub squawk: Option<u32>,
    pub position: Option<(f64, f64)>,
    pub ground: bool,
    pub alert: bool,
    pub spi: bool,
}

// ---------------------------------------------------------------- ACARS

/// One ACARS message (the fields of a decode).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Acars {
    pub wall_time: f64,
    pub freq_hz: f64,
    pub level_db: f64,
    pub errors: u32,
    pub mode: Option<char>,
    pub label: String,
    pub block_id: Option<char>,
    pub ack: Option<char>,
    pub reg: String,
    pub downlink: bool,
    pub flight: String,
    pub msg_num: String,
    pub text: String,
    pub final_block: bool,
}

// ---------------------------------------------------------------- GNSS NMEA

/// A satellite in view.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SkySat {
    /// 0 GPS, 1 SBAS, 2 GLONASS, 3 Galileo, 4 BeiDou, 5 QZSS.
    pub sys: u8,
    pub prn: i32,
    pub has_az_el: bool,
    pub el_deg: f32,
    pub az_deg: f32,
    pub cn0: f32,
}

pub const GPS: u8 = 0;
pub const SBAS: u8 = 1;
pub const GLONASS: u8 = 2;
pub const GALILEO: u8 = 3;
pub const BEIDOU: u8 = 4;
pub const QZSS: u8 = 5;

/// A GNSS fix.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct GnssFix {
    pub valid: bool,
    pub lat: f64,
    pub lon: f64,
    pub height_m: f64,
    pub n_sats: i32,
    pub hdop: f32,
    pub pdop: f32,
    pub vdop: f32,
    /// (year, month, day, hour, minute, second) when known.
    pub time: Option<(i32, u32, u32, u32, u32, f64)>,
    /// Speed (m/s) and course (degrees) when known.
    pub velocity: Option<(f64, f64)>,
    /// NMEA numbers of the satellites in the solution.
    pub used_prns: Vec<i32>,
    pub sky: Vec<SkySat>,
}

#[cfg(test)]
mod tests;
