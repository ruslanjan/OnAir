// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! SBAS L1 (WAAS, EGNOS, MSAS, GAGAN, SDCM, BDSBAS, KASS): the geostationary
//! satellites found and tracked by their own search (no GPS lock first), the
//! 500 symbol/s convolutionally coded 250-bit messages with their CRC, and
//! the message content. Ported from core/src/sbas and the SBAS parts of
//! core/src/gnss (gnss_msg.cpp, gnss_track.cpp sbasLayer, gnss_sim.cpp).

pub mod msg;
#[cfg(test)]
mod tests;

use crate::dgps::rtcm::ecef_to_geodetic;
use crate::dsss::{self, CHIPS, FS, SigGen};
use crate::fec;
use crate::front::Front;
use crate::util::Rng;
use msg::{MSG_BITS, Network, PREAMBLES};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use std::collections::BTreeMap;

mod sbas_rx;
mod sbas_rx_receiver;

pub use sbas_rx::*;
pub use sbas_rx_receiver::*;

pub const ID: ModeId = ModeId("sbas");
pub const L1_HZ: f64 = 1_575.42e6;
const WINDOW: usize = 1200;
const MARGIN: usize = 24;

/// The symbol and message layer of one channel: the symbol edges (pairs of
/// code periods), then a Viterbi over the last 1200 symbols every 500, both
/// pairings of the symbols into bits and both polarities, preamble and CRC.
#[derive(Default)]
pub struct SbasLayer {
    ecount: u64,
    prev_i: f32,
    have_prev: bool,
    pair_amp: [f64; 2],
    hist_n: u32,
    bit_sync: bool,
    sync_phase: u64,
    sync_epoch: u64,
    sym: Vec<f32>,
    sym_base: u64,
    sym_count: u64,
    last_window_at: u64,
    pair_offset: Option<u64>,
    last_msg_sym: Option<u64>,
    sym_acc: f32,
    sym_half: Option<u32>,
    frame_sync: bool,
    bad_in_row: u32,
    pub frames_ok: u32,
    pub frames_bad: u32,
}

pub struct SbasRx {
    front: Front,
    layers: BTreeMap<u8, SbasLayer>,
    net: Network,
    msgs: Vec<[u8; MSG_BITS]>,
    decodes: u64,
    last_msg_sample: Option<u64>,
    next_table: u64,
}

// ------------------------------------------------------------------ test signal

/// One satellite of the test signal.
#[derive(Clone, Copy, Debug)]
pub struct GenSat {
    pub prn: u8,
    pub doppler_hz: f64,
    pub cn0_db: f64,
}

#[derive(Clone, Debug)]
pub struct GenOptions {
    pub sats: Vec<GenSat>,
    /// Sample clock error of the receiver, ppm.
    pub clock_ppm: f64,
    /// The second of the week of the first message.
    pub start_s: u64,
    pub seed: u64,
}

/// Noise power of the test signal per sample.
pub const GEN_NOISE_VAR: f32 = 0.02;

struct SatState {
    prn: u8,
    sig: SigGen,
    m: u64,
    syms: Vec<u8>,
    enc: u32,
}

pub struct SbasGen {
    sats: Vec<SatState>,
    noise: Rng,
}
