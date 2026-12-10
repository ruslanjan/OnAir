// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! What an AVLC frame carries above the link: the ACARS block (ARINC 618, with `rusty_air_sdr_acars`), the positions in its text (label 16 /
//! 12, POS and /PS reports), FANS-1/A ADS-C downlink reports (ARINC 745 groups in the ARINC 622 envelope) and the envelope of FANS-1/A
//! CPDLC messages. Also the builders of the ADS-C groups for the test signal, and the joining of multi-block ACARS messages.

use crate::common::one_line;

mod parse_groups;
mod read_acars;

pub use parse_groups::*;
pub use read_acars::*;

/// A decoded frame (the C++ `Vdl2Message`).
#[derive(Clone, Debug, Default)]
pub struct Msg {
    pub src: u32,
    pub dst: u32,
    pub src_type: i32,
    pub dst_type: i32,
    pub from_air: bool,
    pub on_ground: bool,
    pub frame_name: String,
    pub proto: String,
    pub summary: String,
    pub detail: String,
    pub has_pos: bool,
    pub lat: f64,
    pub lon: f64,
    pub has_alt: bool,
    pub alt_ft: i32,
    pub pos_kind: String,
    pub has_kin: bool,
    pub track_deg: f64,
    pub ground_kt: f64,
    pub vs_fpm: i32,
    // ACARS
    pub acars: bool,
    pub acars_crc_ok: bool,
    pub acars_final: bool,
    pub acars_seq: u8,
    pub acars_blocks: u32,
    pub acars_incomplete: bool,
    pub reg: String,
    pub flight: String,
    pub label: String,
    pub label_text: String,
    pub msg_num: String,
    pub block_id: u8,
    pub acars_text: String,
}

// ---------------------------------------------------------------- positions in the text

/// A position read from a text report.
#[derive(Debug, Clone, PartialEq)]
pub struct TextPos {
    pub lat: f64,
    pub lon: f64,
    pub alt_ft: Option<i32>,
    pub kind: &'static str,
}

/// A position report group (basic, emergency or event report).
#[derive(Debug, Clone, PartialEq)]
pub struct AdscPos {
    pub tag: u8,
    pub lat: f64,
    pub lon: f64,
    pub alt_ft: i32,
    pub time_sec: f64,
    pub accuracy: u8,
    pub redundancy_ok: bool,
    pub tcas_ok: bool,
}

/// Earth or air reference group.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AdscRef {
    pub valid: bool,
    pub track_deg: f64,
    pub ground_kt: f64,
    pub vs_fpm: i32,
}

/// A decoded ADS-C downlink.
#[derive(Debug, Clone, Default)]
pub struct Adsc {
    pub ground: String,
    pub reg: String,
    pub disconnect: bool,
    pub uplink: bool,
    pub crc_ok: bool,
    pub complete: bool,
    pub tags: Vec<u8>,
    pub pos: Option<AdscPos>,
    pub flight_id: String,
    pub icao: u32,
    pub earth: Option<AdscRef>,
    pub air: Option<AdscRef>,
    pub acks: Vec<u8>,
    pub meteo: Option<(f64, f64, f64)>,
}

struct Bits<'a> {
    p: &'a [u8],
    pos: usize,
}

/// The ARINC 622 envelope of a FANS-1/A CPDLC message.
#[derive(Debug, Clone)]
pub struct Cpdlc {
    pub imi: String,
    pub ground: String,
    pub reg: String,
    pub crc_ok: bool,
    pub body_hex: String,
}

// ---------------------------------------------------------------- ADS-C builders (test signal)

struct BitOut {
    b: Vec<u8>,
    pos: usize,
}

// ---------------------------------------------------------------- multi-block messages

/// Holds the blocks of multi-block ACARS messages (ETB) until the last (ETX) one arrives, or the time runs out.
#[derive(Default)]
pub struct Reassembler {
    held: Vec<(String, f64, Vec<Msg>)>,
}

/// What [`Reassembler::feed`] did with a block.
pub enum Fed {
    /// Not part of a multi-block message: show it as it is.
    Single(Box<Msg>),
    /// Held: more blocks to come.
    Held,
    /// The last block arrived: the joined message.
    Joined(Box<Msg>),
}

/// Seconds a message waits for its next block.
pub const REASM_TIMEOUT: f64 = 60.0;

#[cfg(test)]
mod tests;
