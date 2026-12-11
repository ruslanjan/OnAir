// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Exports: pure writers that turn records into file text (CSV, JSON, plain
//! text, KML, GPX, GeoJSON). Port of core/src/export/exporters.cpp. No
//! clock and no files: the same input gives the same text. Numbers use '.';
//! times are UTC ISO 8601.
//!
//! Coordinates: KML and GeoJSON are lon,lat[,alt]; GPX has lat= and lon=
//! attributes. A point with a latitude outside -90..90, a longitude outside
//! -180..180, or a NaN is left out (never written as 0,0).

use crate::history::Record;
use crate::listfmt::xml_escape;
use crate::memory::freq_mhz_text;
use crate::util::{self, csv_cell, num_text};
use rusty_air_sdr_core::Station;
use std::collections::BTreeMap;

mod kml;
mod table;

pub use kml::{safe_file_name, to_geojson, to_gpx, to_kml, valid_lat_lon};
use table::round6;
pub use table::{
    export_records, records_points, records_table, records_tracks, station_point, to_csv, to_json,
    to_text,
};

/// One point for a map file.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct GeoPoint {
    pub name: String,
    pub desc: String,
    pub lat: f64,
    pub lon: f64,
    /// Metres.
    pub alt_m: Option<f64>,
    /// UTC milliseconds; 0 = not known.
    pub time_ms: i64,
}

/// A line of points in time order.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct GeoTrack {
    pub name: String,
    pub desc: String,
    pub pts: Vec<GeoPoint>,
}

/// A table of text cells.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Table {
    pub cols: Vec<String>,
    pub rows: Vec<Vec<String>>,
}

/// The export formats.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Format {
    Csv,
    Json,
    Txt,
    Kml,
    Gpx,
    GeoJson,
}

/// The fixed columns of a history table; the fields that the records have
/// follow them (in the order of first use, at most 64).
pub const RECORD_COLS: [&str; 7] = [
    "time", "mode", "freq_mhz", "session", "summary", "lat", "lon",
];

#[cfg(test)]
mod tests;
