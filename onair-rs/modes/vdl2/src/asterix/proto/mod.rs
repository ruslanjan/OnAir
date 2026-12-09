// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! EUROCONTROL ASTERIX surveillance data: the data block framing and the data items of categories 021 (ADS-B target reports, edition 2.x
//! UAP), 048 (monoradar target reports) and 062 (system track data), written from the public category descriptions.
//!
//! Only what a track table and a map need is read out of each record; every other item is skipped by its length, and when an item is met
//! whose length is not known the rest of the record is left alone (`Target::partial`). Also: classic pcap captures (UDP payloads), the
//! polar / Cartesian to WGS-84 conversion, and the encoder the demo traffic and the tests use.

use std::f64::consts::PI;

mod encode_record;
mod item062;

pub use encode_record::*;
pub use item062::*;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Target {
    pub cat: u8,
    /// Data source identifier (item 010).
    pub sac: i32,
    pub sic: i32,
    /// Time of day (UTC, seconds since midnight).
    pub tod_s: Option<f64>,
    pub track_no: Option<u32>,
    pub address: Option<u32>,
    pub callsign: String,
    /// Mode 3/A code as four octal digits written as decimal.
    pub squawk: Option<u32>,
    pub squawk_invalid: bool,
    pub lat_lon: Option<(f64, f64)>,
    /// CAT 048 measured position: range (NM) and azimuth from north (degrees).
    pub polar: Option<(f64, f64)>,
    /// Cartesian position (m) from the system or radar origin.
    pub xy: Option<(f64, f64)>,
    pub flight_level: Option<f64>,
    pub alt_ft: Option<f64>,
    pub gs_kt: Option<f64>,
    pub track_deg: Option<f64>,
    pub vrate_fpm: Option<f64>,
    pub tas_kt: Option<f64>,
    pub on_ground: bool,
    /// "SSR + PSR", "Mode S roll-call", "ADS-B", "track", ...
    pub kind: String,
    pub dep: String,
    pub dst: String,
    pub partial: bool,
    /// The data items present, e.g. "010 140 020 040".
    pub items: String,
}

#[derive(Clone, Debug, Default)]
pub struct BlockStats {
    pub blocks: u64,
    pub records: u64,
    pub bad_blocks: u64,
    pub partial_records: u64,
    pub other_category: u64,
}

#[derive(Clone, Copy)]
enum K {
    None,
    Fixed(usize),
    Var,
    Var3,
    Rep(usize),
    Compound(&'static [i32]),
    Explicit,
}

/// Compound subfields: > 0 fixed length, 0 extendable, < 0 repetitive (a count octet and that many units of -len octets).
const S048_130: &[i32] = &[1, 1, 1, 1, 1, 1, 1];
const S062_380: &[i32] = &[
    3, 6, 2, 2, 2, 2, 2, 0, -15, 2, 2, 7, 2, 2, 2, 2, 2, 2, 1, 8, 1, 6, 2, 1, -8, 2, 2, 2,
];
const S062_290: &[i32] = &[1, 1, 1, 1, 2, 1, 1, 1, 1, 1];
const S062_295: &[i32] = &[1; 31];
const S062_390: &[i32] = &[2, 7, 4, 1, 4, 1, 4, 4, 3, 2, 2, -4, 6, 1, 7, 7, 2, 7];
const S062_110: &[i32] = &[1, 4, 6, 2, 2, 1, 1];
const S062_500: &[i32] = &[4, 2, 4, 1, 1, 2, 2, 1];
const S062_340: &[i32] = &[2, 4, 2, 4, 2, 1];
const S021_110: &[i32] = &[0, -15];
const S021_220: &[i32] = &[2, 2, 2, 1];
const S021_295: &[i32] = &[1; 34];

use K::*;

/// FRN -> item (index 0 is FRN 1).
const U048: &[(&str, K)] = &[
    ("010", Fixed(2)),
    ("140", Fixed(3)),
    ("020", Var),
    ("040", Fixed(4)),
    ("070", Fixed(2)),
    ("090", Fixed(2)),
    ("130", Compound(S048_130)),
    ("220", Fixed(3)),
    ("240", Fixed(6)),
    ("250", Rep(8)),
    ("161", Fixed(2)),
    ("042", Fixed(4)),
    ("200", Fixed(4)),
    ("170", Var),
    ("210", Fixed(4)),
    ("030", Var),
    ("080", Fixed(2)),
    ("100", Fixed(4)),
    ("110", Fixed(2)),
    ("120", None),
    ("230", Fixed(2)),
    ("260", Fixed(7)),
    ("055", Fixed(1)),
    ("050", Fixed(2)),
    ("065", Fixed(1)),
    ("060", Fixed(2)),
    ("SP", Explicit),
    ("RE", Explicit),
];
const U021: &[(&str, K)] = &[
    ("010", Fixed(2)),
    ("040", Var),
    ("161", Fixed(2)),
    ("015", Fixed(1)),
    ("071", Fixed(3)),
    ("130", Fixed(6)),
    ("131", Fixed(8)),
    ("072", Fixed(3)),
    ("150", Fixed(2)),
    ("151", Fixed(2)),
    ("080", Fixed(3)),
    ("073", Fixed(3)),
    ("074", Fixed(4)),
    ("075", Fixed(3)),
    ("076", Fixed(4)),
    ("140", Fixed(2)),
    ("090", Var),
    ("210", Fixed(1)),
    ("070", Fixed(2)),
    ("230", Fixed(2)),
    ("145", Fixed(2)),
    ("152", Fixed(2)),
    ("200", Fixed(1)),
    ("155", Fixed(2)),
    ("157", Fixed(2)),
    ("160", Fixed(4)),
    ("165", Fixed(2)),
    ("077", Fixed(3)),
    ("170", Fixed(6)),
    ("020", Fixed(1)),
    ("220", Compound(S021_220)),
    ("146", Fixed(2)),
    ("148", Fixed(2)),
    ("110", Compound(S021_110)),
    ("016", Fixed(1)),
    ("008", Fixed(1)),
    ("271", Var),
    ("132", Fixed(1)),
    ("250", Rep(8)),
    ("260", Fixed(7)),
    ("400", Fixed(1)),
    ("295", Compound(S021_295)),
    ("", None),
    ("", None),
    ("", None),
    ("", None),
    ("", None),
    ("RE", Explicit),
    ("SP", Explicit),
];
const U062: &[(&str, K)] = &[
    ("010", Fixed(2)),
    ("", None),
    ("015", Fixed(1)),
    ("070", Fixed(3)),
    ("105", Fixed(8)),
    ("100", Fixed(6)),
    ("185", Fixed(4)),
    ("210", Fixed(2)),
    ("060", Fixed(2)),
    ("245", Fixed(7)),
    ("380", Compound(S062_380)),
    ("040", Fixed(2)),
    ("080", Var),
    ("290", Compound(S062_290)),
    ("200", Fixed(1)),
    ("295", Compound(S062_295)),
    ("136", Fixed(2)),
    ("130", Fixed(2)),
    ("135", Fixed(2)),
    ("220", Fixed(2)),
    ("390", Compound(S062_390)),
    ("270", Var),
    ("300", Fixed(1)),
    ("110", Compound(S062_110)),
    ("120", Fixed(2)),
    ("510", Var3),
    ("500", Compound(S062_500)),
    ("340", Compound(S062_340)),
    ("", None),
    ("", None),
    ("", None),
    ("", None),
    ("", None),
    ("RE", Explicit),
    ("SP", Explicit),
];

// ------------------------------------------------------------------ geometry

const EARTH_R: f64 = 6371008.8;

#[cfg(test)]
pub mod tests;
