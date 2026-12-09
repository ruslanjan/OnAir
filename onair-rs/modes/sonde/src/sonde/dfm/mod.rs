// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Graw DFM-06, DFM-09, DFM-17: frame builder, symbol builder and decoder.
//!
//! Facts from rs1729/RS demod/mod/dfm09mod.c (cross-checked with einergehtnochrein/ra-firmware src/dfm/dfmgps.c):
//! 2500 symbols/s Manchester (pair 10 = 0, 01 = 1; DFM-06 the opposite), 1250 bit/s. A frame is 280 bits: header 0x45CF,
//! a configuration block of 7 Hamming(8,4) codewords and two data blocks of 13, each block interleaved (bit j of codeword i at
//! L*j+i). Data block: 48 bits and a 4-bit id (0..8). Position mode from id 0: 2 (ellipsoid height + geoid difference in id 5),
//! 3 and 4 (mean sea level). Id 8: date, time and the number of satellites. Configuration: 4-bit channel and a 24 bit float;
//! channels 0..4 are the thermistor measurement (Epcos B57540G0502 polyfit), the battery in channel 5, the serial number in the
//! last channel (two 16 bit halves for DFM-09/17, 6 hex digits for DFM-06).
//! Not in the sources: humidity and pressure of the DFM-09P / 17P, burst / kill timers.

use super::bits::*;
use super::dm::{SyncSearch, fnv, steinhart_resistance, steinhart_temp, word32};
use super::geo;

mod dat_bits;
mod dfm_impl;

pub use dat_bits::*;
pub use dfm_impl::*;

const HEADER: u32 = 0x45CF;
const FRAME_BITS: usize = 280;
const FRAME_SYMS: u64 = 560;
const RAW_HEADER: &str = "10011010100110010101101001010101";
const CONF_AT: usize = 16;
const DAT1_AT: usize = 72;
const DAT2_AT: usize = 176;
const DFM_POLY: [f64; 4] = [
    1.09698417e-03,
    2.39564629e-04,
    2.48821437e-06,
    5.84354921e-08,
];

#[derive(Default, Clone)]
struct State {
    cfgchk24: [bool; 9],
    meas24: [f32; 9],
    nul_ch: u32,
    max_ch: u32,
    sn_ch: u32,
    ch_xbit: u32,
    ch_x: [u32; 2],
    sn_x: u32,
    sn6: u32,
    sn: u32,
    sonde_typ: u32,
    ptu_out: u32,
    cfgchk: bool,
    sensor_p: bool,
    rf: f64,
    status0: f64,
    serial: String,
    posmode: i32,
    frnr: i32,
    nsv: i32,
    sek: f64,
    lat: f64,
    lon: f64,
    alt: f64,
    hori_v: f64,
    dir: f64,
    vert_v: f64,
    dmsl: f64,
    have_dmsl: bool,
    date: [i64; 5],
    ts: [f64; 9],
    have: [bool; 9],
}

pub struct Dfm {
    ss: SyncSearch,
    st: State,
    corrected: i32,
    first_t: f64,
    inv: bool,
}

// ---------------------------------------------------------------- builder

struct Variant {
    id: i32,
    sn_ch: u32,
    nch: i64,
    mode: u32,
    rf: f64,
    rs: f64,
}

/// Frame period: 280 bits at 1250 bit/s, back to back.
pub const FRAME_PERIOD_S: f64 = 280.0 / 1250.0;

#[cfg(test)]
mod tests;
