// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DGPS beacons (ITU-R M.823): MSK at 50, 100 or 200 bit/s carrying RTCM
//! SC-104 version 2 messages. Ported from core/src/dgps.

pub mod msk;
pub mod rtcm;
#[cfg(test)]
mod tests;

use crate::util::clean;
use msk::{Frame, RateDemod};
use rusty_air_sdr_core::{
    Complex32, Decode, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use rtcm::{Almanac, Body, Header, Message, SatCorr, SatHealth};
use std::collections::{BTreeMap, VecDeque};
use std::f64::consts::PI;

mod dgps_rx;
mod schedule;

pub use dgps_rx::*;
pub use schedule::*;

pub const ID: ModeId = ModeId("dgps_beacon");
/// The working rate: one second is one block.
pub const FS: f64 = 4800.0;
const BLOCK: usize = 4800;
const RATES: [f64; 3] = [200.0, 100.0, 50.0];
const KEEP: usize = 40;

pub struct DgpsRx {
    demods: Vec<RateDemod>,
    /// 0 = automatic, else the one bit rate.
    rate_sel: u32,
    block: Vec<Complex32>,
    level_db: f32,
    best: usize,
    seconds: u64,
    last_good_s: Option<u64>,
    messages: VecDeque<(f64, Message)>,
    corrections: BTreeMap<u8, SatCorr>,
    almanac: Vec<Almanac>,
    station: Option<(Header, f64)>,
    decodes: u64,
    damaged: u64,
}

// ------------------------------------------------------------------ test signal

/// Generator options.
#[derive(Clone, Copy, Debug)]
pub struct GenOptions {
    pub bit_rate: f64,
    pub offset_hz: f64,
    /// Bit clock error: 1.0001 sends 100 ppm fast.
    pub rate_scale: f64,
    pub amp: f32,
    pub station: u16,
    /// Inverts the channel.
    pub inverted: bool,
}

pub struct DgpsGen {
    o: GenOptions,
    bits: VecDeque<u8>,
    prev: (u8, u8),
    msg_k: u64,
    bit_k: u64,
    left: u64,
    bit: u8,
    phase: f64,
    zcount_bits: u64,
}
