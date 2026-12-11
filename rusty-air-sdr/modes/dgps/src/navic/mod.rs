// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! NavIC (IRNSS) L5 SPS: the satellites found and tracked, 50 symbol/s data
//! with the EB90 sync word, the 73 x 8 block interleaver, the K = 7 Viterbi
//! and CRC-24Q of each 600-symbol subframe, and the time fields (TOWC, week
//! number, subframe ID, alert). Ported from core/src/navic/navic.cpp
//! (IRNSS SIS ICD for SPS, version 1.1).

#[cfg(test)]
mod tests;

use crate::dsss::{self, CHIPS, FS, SigGen};
use crate::fec;
use crate::front::Front;
use crate::util::Rng;
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use std::collections::BTreeMap;

mod navic_rx_receiver;

pub use navic_rx_receiver::*;

pub const ID: ModeId = ModeId("navic");
pub const L5_HZ: f64 = 1_176.45e6;
pub const MAX_PRN: u8 = 14;
pub const SYMBOLS: usize = 600;
pub const CODED: usize = 584;
pub const BITS: usize = 292;
const SYNC: [u8; 16] = [1, 1, 1, 0, 1, 0, 1, 1, 1, 0, 0, 1, 0, 0, 0, 0];

/// The common fields of a subframe (ICD bit numbers are 1 based).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Fields {
    /// Time of week count, 12 s units.
    pub towc: u32,
    pub alert: bool,
    pub autonav: bool,
    /// 1..=4.
    pub subframe: u8,
    /// Week number (subframe 1).
    pub wn: Option<u32>,
    /// Message ID and PRN ID (subframes 3 and 4).
    pub msg_id: Option<u32>,
    pub prn_id: Option<u32>,
}

/// Bit sync and subframes of one channel.
#[derive(Default)]
pub struct NavicLayer {
    e: u64,
    prev_sign: bool,
    hist: [u32; 20],
    hist_n: u32,
    pub edge: Option<u64>,
    sym_acc: f32,
    sym_n: u32,
    soft: Vec<f32>,
    pub frames: u32,
    pub bad: u32,
    pub last: Option<Fields>,
    pub wn: Option<u32>,
}

pub struct NavicRx {
    front: Front,
    layers: BTreeMap<u8, NavicLayer>,
    found: Vec<Fields>,
    decodes: u64,
    last_frame_sample: Option<u64>,
    next_table: u64,
}

// ------------------------------------------------------------------ test signal

#[derive(Clone, Debug)]
pub struct GenOptions {
    pub n_sats: usize,
    pub cn0_db: f64,
    pub doppler_hz: f64,
    pub clock_ppm: f64,
    /// Symbols of the subframe before the first whole one (the signal starts
    /// this many symbols before a subframe boundary).
    pub lead_symbols: usize,
    pub seed: u64,
}

/// The PRNs of the test signal, in order.
pub const GEN_PRNS: [u8; 7] = [2, 5, 9, 3, 11, 7, 13];
pub const GEN_NOISE_VAR: f32 = 0.02;
/// Week number in subframe 1 of the test signal.
pub const GEN_WEEK: u32 = 362;

struct Sat {
    sig: SigGen,
    sym: [u8; SYMBOLS],
    sym_pos: usize,
    ms: u32,
    sub: u8,
    towc: u32,
}

pub struct NavicGen {
    sats: Vec<Sat>,
    rng: Rng,
}
