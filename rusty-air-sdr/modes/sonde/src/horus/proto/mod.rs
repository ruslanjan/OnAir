// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Project Horus, the protocol layer: CRC16-CCITT, the Golay (23,12) code, the Horus Binary layer 2 frame (unique word, Golay
//! parity block, bit interleaver, additive scrambler), the v1 (22 byte) and v2 (32 byte) packets, the v2 custom fields of the
//! RS41ng default format, the payload ID table and the UKHAS "$$" sentence of Horus RTTY.
//!
//! Written from the horusdemodlib wiki ("2 Modem Details", "4 Packet Format Details", "5 Customising a Horus Binary v2 Packet");
//! the layer 2 constants follow horusdemodlib's horus_l2.c / golay23.c (LGPL-2.1, David Rowe and Tomas Haerdin), see
//! THIRD_PARTY.md. No code was copied.

use std::sync::OnceLock;

mod parse_sentence;

pub use parse_sentence::*;

const GOLAY_POLY: u32 = 0xC75;

pub const UW: [u8; 2] = [0x24, 0x24];
pub const PREAMBLE: u8 = 0x1B;
pub const V1_BYTES: usize = 22;
pub const V2_BYTES: usize = 32;

/// Payload ID -> callsign ("id, callsign" lines, as horusdemodlib's payload_id_list.txt).
#[derive(Clone, Debug)]
pub struct Tables {
    pub ids: Vec<(i32, String)>,
}

pub const DEFAULT_IDS: &str = "256, 4FSKTEST-V2";

/// One decoded packet (binary or RTTY).
#[derive(Clone, Debug, PartialEq)]
pub struct Packet {
    /// 1 Horus Binary v1, 2 Horus Binary v2, 0 RTTY sentence.
    pub kind: u8,
    pub payload_id: i32,
    pub callsign: String,
    pub seq: u32,
    pub hour: u32,
    pub minute: u32,
    pub second: u32,
    pub lat: f64,
    pub lon: f64,
    pub alt_m: f64,
    pub speed_kmh: i32,
    pub sats: i32,
    pub temp_c: i32,
    pub batt_v: f64,
    pub custom: Vec<(String, String)>,
    pub sentence: String,
    pub corrected: u32,
    pub baud: u32,
    pub rtty_bits: u32,
    pub snr_db: f32,
}

#[cfg(test)]
mod tests;
