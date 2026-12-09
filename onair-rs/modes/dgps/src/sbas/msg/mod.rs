// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! SBAS L1 message content (RTCA DO-229, public description), ported from
//! core/src/sbas/sbas_msg.cpp. Bit numbers are offsets into the 250 message
//! bits from 0: preamble 0..7, type 8..13, data 14..225, CRC 226..249.
//! Receive only: the corrections are shown, not applied.

use crate::fec::{bits_i32 as gs, bits_u32 as gb, crc24q, put_bits};
use std::collections::BTreeMap;

mod network;
mod synth_data;

pub use network::*;
pub use synth_data::*;

pub const MSG_BITS: usize = 250;
pub const MAX_SLOTS: usize = 51;
pub const IONO_BANDS: usize = 11;
pub const IGP_PER_BAND: usize = 201;
/// The 24-bit preamble, one byte per message in turn.
pub const PREAMBLES: [u8; 3] = [0x53, 0x9A, 0xC6];

const UDRE_VAR: [f64; 14] = [
    0.052, 0.0924, 0.1444, 0.283, 0.4678, 0.8315, 1.2992, 1.8709, 2.5465, 3.326, 5.1968, 20.7870,
    230.9661, 2078.695,
];

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FastCorr {
    pub valid: bool,
    pub prc_m: f64,
    pub udrei: u8,
    pub iodf: u8,
    pub iodp: u8,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct GeoNav {
    pub iodn: u32,
    pub t0_s: f64,
    pub ura: u32,
    pub pos: [f64; 3],
    pub vel: [f64; 3],
    pub acc: [f64; 3],
    pub af0: f64,
    pub af1: f64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TimeOffset {
    pub a1: f64,
    pub a0: f64,
    pub t_utc: u32,
    pub wn_t: u32,
    pub dt_ls: i32,
    pub wn_lsf: u32,
    pub dn: u32,
    pub dt_lsf: i32,
    pub utc_id: u32,
    pub tow: u32,
    pub wn: u32,
    pub glonass: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AlmEntry {
    pub data_id: u32,
    pub prn: u32,
    pub health: u32,
    pub pos: [f64; 3],
    pub vel: [f64; 3],
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LongTerm {
    pub slot: u32,
    pub iode: u32,
    pub dpos: [f64; 3],
    pub daf0: f64,
    pub velocity: bool,
    pub dvel: [f64; 3],
    pub daf1: f64,
    pub t0_s: f64,
    pub iodp: u32,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct IonoBand {
    pub mask_valid: bool,
    pub iodi: Option<u32>,
    pub n_igp: usize,
    /// Per IGP in mask order: (delay m, GIVEI), None before a value arrives.
    pub values: Vec<Option<(f32, u8)>>,
    pub blocks_seen: u16,
}

/// Everything one SBAS satellite has sent.
#[derive(Clone, Debug, Default)]
pub struct GeoState {
    pub prn: u8,
    pub messages: u32,
    pub types_seen: u64,
    pub last_type: u8,
    pub mask_valid: bool,
    pub iodp: u32,
    /// Slot -> mask bit.
    pub slot_bit: Vec<usize>,
    pub fast: Vec<FastCorr>,
    pub iodf: [u8; 4],
    pub t_lat: Option<u32>,
    pub nav: Option<GeoNav>,
    pub utc: Option<TimeOffset>,
    pub almanac: Vec<AlmEntry>,
    pub iono: Vec<IonoBand>,
    pub long_term: Vec<LongTerm>,
    pub degradation: bool,
}

/// The decoder of all the SBAS satellites heard.
#[derive(Default)]
pub struct Network {
    pub geos: BTreeMap<u8, GeoState>,
    pub total: u64,
    pub per_type: Vec<u64>,
}

// ------------------------------------------------------------------ test signal content

/// The types of the test signal, message m of the week is `TYPES[m % 16]`.
pub const TYPES: [u8; 16] = [9, 2, 3, 4, 5, 18, 26, 25, 7, 10, 12, 17, 24, 27, 28, 1];

#[cfg(test)]
mod tests;
