// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Iridium short burst data: IDA frames joined into packets, the SBD headers, ACARS messages inside them, and the SafetyCast
//! message layer (IMO MSC.1/Circ.1613/Rev.2). Port of `iridium_sbd.cpp`, `iridium_acars.cpp` and `iridium_safetycast.cpp`.
//!
//! Format knowledge about IDA reassembly and SBD headers as documented by iridium-toolkit (no code copied); not checked against a
//! real recording. SafetyCast: the message layer (C codes, text, NNNN) is from the published manual; that it travels in the
//! payload of SBD packets is INFERRED and unverified on air, as in the C++.

use super::frame::{Frame, FrameType};
use crate::util::{printable7, unhex};

mod parse_safetycast;
mod parse_sbd;

pub use parse_safetycast::*;
pub use parse_sbd::*;

/// One SBD packet put together from IDA fragments.
#[derive(Clone, Debug, Default)]
pub struct IdaPacket {
    pub data: Vec<u8>,
    pub downlink: bool,
    pub time_sec: f64,
    pub freq_hz: f64,
    pub fragments: i32,
    /// False: timed out before its last fragment.
    pub complete: bool,
}

struct Open {
    p: IdaPacket,
    ctr: i32,
    last_t: f64,
    last_f: f64,
}

/// Joins IDA fragments (ida.py): a packet starts with counter 0; the next fragment has counter + 1 (mod 8), the same
/// direction, a frequency within 260 Hz and comes at most 280 ms later; the fragment without "more" ends it. A packet that
/// waits longer than 1 s is given up.
#[derive(Default)]
pub struct IdaAssembler {
    open: Vec<Open>,
}

/// An ACARS block inside an SBD payload.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SbdAcars {
    pub mode: char,
    /// 7 characters, leading dots kept.
    pub reg: String,
    pub ack: char,
    pub label: String,
    pub block_id: char,
    /// From the aircraft only (uplink frames).
    pub seq: String,
    pub flight: String,
    pub text: String,
    /// Ended with ETB: another block follows.
    pub more: bool,
    /// Block check sequence after the suffix: 0 not present, 1 matches, 2 does not.
    pub crc: i32,
    /// 0 no parity bits in use, 1 odd parity everywhere, 2 some bytes wrong.
    pub parity: i32,
}

#[derive(Clone, Debug, Default)]
pub struct Sbd {
    pub sbd_type: i32,
    pub header: Vec<u8>,
    pub payload: Vec<u8>,
    pub acars: Option<SbdAcars>,
}

// ---------------------------------------------------------------- SafetyCast

#[derive(Clone, Debug, Default, PartialEq)]
pub struct SafetyCast {
    pub c1: i32,
    pub c2: i32,
    pub c3: String,
    pub c4: i32,
    pub priority: String,
    pub service: String,
    /// 0 all ships, 1 NAVAREA / METAREA, 2 coastal area, 3 rectangle, 4 circle.
    pub area_kind: i32,
    pub area: String,
    /// Centre of a circle, south-west corner of a rectangle.
    pub lat: f64,
    pub lon: f64,
    pub radius_nm: i32,
    pub ext_lat: i32,
    pub ext_lon: i32,
    /// The SBD message counter, -1 when the packet had none.
    pub msg_id: i32,
    pub test: bool,
    pub text: String,
}

#[cfg(test)]
mod tests;
