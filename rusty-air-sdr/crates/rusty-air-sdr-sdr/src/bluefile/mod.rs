// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! X-Midas BLUE files (type 1000 and 2000): read as a source and write as a
//! sink. Port of `core/src/source/bluefile.cpp`.
//!
//! Driver key `bluefile`. Source arguments:
//!
//! - `path=<file>` (necessary),
//! - `loop=on` to start again at the end (default off: the end of the file
//!   is `EndOfStream`),
//! - `freq=<Hz>` when the file has no RF frequency keyword.
//!
//! Sink arguments: `path=<file>`, `kind=B|I|L|F|D` (default `F`),
//! `big=on` (IEEE byte order), `freq=<Hz>`, `description=<text>`.
//!
//! The header is 512 bytes. `EEEI` is little-endian and `IEEE` is
//! big-endian. Detached headers are not supported.

use crate::args::Args;
use rusty_air_sdr_core::{Complex32, Error, Hz, Result, Sink, Source};
use std::fs::File;
use std::io::{BufWriter, Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};

mod header;
mod io;

#[cfg(test)]
use header::parse_keywords;
use header::{get_f32, get_f64, get_u, put_u};
pub use header::{has_magic, is_blue_extension, parse, probe};

/// The data of a BLUE header and its extended header.
#[derive(Debug, Clone, PartialEq)]
pub struct Info {
    /// IEEE (big-endian) header.
    pub head_big: bool,
    /// IEEE (big-endian) data.
    pub data_big: bool,
    /// 1000 or 2000.
    pub file_type: i32,
    /// `S` scalar or `C` complex.
    pub spa: u8,
    /// `B I L X` (signed 8/16/32/64 bit), `O` (unsigned 8 bit), `F D` (float 32/64).
    pub kind: u8,
    pub complex: bool,
    pub bytes_per_scalar: usize,
    /// Bytes from the start of the file.
    pub data_start: u64,
    /// Usable bytes (limited to the file).
    pub data_bytes: u64,
    /// Atoms: complex samples, or real samples.
    pub samples: u64,
    /// The header gives more data than the file holds.
    pub truncated: bool,
    /// data_size was 0 or not usable: the size is the rest of the file.
    pub size_from_file: bool,
    pub xstart: f64,
    pub xdelta: f64,
    pub xunits: i32,
    /// Type 2000: points in one frame.
    pub subsize: i32,
    /// Seconds since 1950-01-01.
    pub timecode: f64,
    /// Hz; 0 when it is not known.
    pub sample_rate: f64,
    /// Hz from an RF frequency keyword; 0 when not given.
    pub center_hz: f64,
    pub description: String,
    /// The extended header keywords, values as text.
    pub keywords: Vec<(String, String)>,
}

/// Reads the samples of a BLUE file as complex floats.
pub struct Reader {
    info: Info,
    f: File,
    left: u64,
    raw: Vec<u8>,
}

/// What the writer writes.
#[derive(Debug, Clone, PartialEq)]
pub struct WriteSpec {
    /// `C` (true) or `S`.
    pub complex: bool,
    /// One of `B I L F D`.
    pub kind: u8,
    /// IEEE (big-endian) header and data.
    pub big_endian: bool,
    /// Stored as xdelta = 1/rate, xunits = 1 (seconds).
    pub sample_rate: f64,
    /// The RF_FREQ keyword; 0 leaves it out.
    pub center_hz: f64,
    pub description: String,
    /// Seconds since 1950-01-01; 0 = not given.
    pub timecode: f64,
}

/// Writes a BLUE file of type 1000. [`Writer::close`] (or drop) writes the
/// data size and the extended header (RF_FREQ, SAMPLE_RATE, DESCRIPTION).
pub struct Writer {
    f: Option<BufWriter<File>>,
    s: WriteSpec,
    samples: u64,
    buf: Vec<u8>,
}

/// A BLUE file played as a source. The engine paces it.
pub struct BlueFileSource {
    r: Reader,
    path: PathBuf,
    looped: bool,
    center: Hz,
}

/// A BLUE file as a transmit sink (for tests and recordings of TX samples).
pub struct BlueFileSink {
    w: Writer,
    path: PathBuf,
    center: Hz,
    rate: f64,
}

#[cfg(test)]
mod tests;
