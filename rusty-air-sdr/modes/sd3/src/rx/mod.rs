// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The receiver of the table links (port of the non-DVB-S2 part of core/src/sd3/sd3_rx.cpp): GOES GVAR, CDA and MDL, GK-2A CDAS,
//! the S-band CCSDS satellite table and the UHF cubesats Geoscan, Lucky-7, Spino and Erminaz. One receiver, one profile per mode;
//! the satellites / links within a profile are a setting.
//!
//! The chain: the demodulator (demod.rs), then per link: NRZ-M, four-phase differential decoding (QPSK with NRZ-M), the QPSK phase
//! ambiguity (four deframers until one has seen three sync words a frame apart), or for convolutionally coded links a search of the
//! coded sync word over the eight phase / mirror ambiguities and a soft Viterbi decoder; then the deframer, Reed-Solomon and the
//! randomiser. Bursty cubesat links use a burst deframer (every sync word starts a frame); Lucky-7 correlates the discriminator
//! with its 16-bit sync word on every sample; Spino has variable-length frames.
//!
//! Link parameters from SatDump (GPL-3.0, Copyright Aang23 and contributors).

use crate::demod::{Demod, DemodSink};
use crate::links::{Link, MDL_SYNC, Mod, Profile, link_for_frequency};
use crate::proto::*;
use rusty_air_sdr_core::{
    Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use rusty_air_sdr_mode_wxsat::ccsds::{ConvEncoder, Deframer, Viterbi, xform};
use rusty_air_sdr_mode_wxsat::util::{Picture, sat8};
use std::collections::VecDeque;

mod chain;
mod lucky7_burst;
mod receiver_impl;

use chain::*;
use lucky7_burst::*;

/// Decodes per second of signal at most (high-rate links: the rest are counted).
const DECODES_PER_SEC: f64 = 20.0;
const LOG_ROWS: usize = 32;
/// The code bits that do not depend on the encoder's earlier state.
const CODED_MASK: u64 = (1u64 << 52) - 1;

/// Burst links: every sync word starts one frame, nothing is assumed about the next one.
#[derive(Clone, Debug, Default)]
struct BurstDeframer {
    sync: u32,
    sr: u32,
    bits: usize,
    tol: u32,
    left: usize,
    have: usize,
    inv: u8,
    frame: Vec<u8>,
}

/// Lucky-7 sends short bursts with a 16-bit sync word and no time for a clock loop: the discriminator is correlated against the sync
/// word on every sample (as SatDump's demodulator) and the symbols are taken from the burst's own timing.
#[derive(Clone, Debug, Default)]
struct Lucky7Burst {
    n: usize,
    pos: usize,
    have: usize,
    skip: usize,
    buf: Vec<f32>,
    edge: Vec<usize>,
}

/// A row of the frame log.
#[derive(Clone, Debug)]
struct LogRow {
    t: f64,
    ids: Option<(u32, u32)>,
    bytes: usize,
    ok: bool,
    hex: String,
}

/// Everything after the demodulator.
struct Chain {
    id: ModeId,
    profile: Profile,
    link: Link,
    simple_qpsk: bool,
    burst_link: bool,
    nrz_prev: u8,
    qdiff_prev: u8,
    qdiff_have: bool,
    def: Vec<Deframer>,
    def_use: Option<usize>,
    burst: BurstDeframer,
    lucky: Option<Lucky7Burst>,
    spino: [SpinoDeframer; 2],
    // convolutional links
    coded_pat: u64,
    soft: Vec<i8>,
    soft_since: usize,
    search_lock: bool,
    xt: usize,
    slip: bool,
    vit: Viterbi,
    conv_half: bool,
    conv_carry: i8,
    slip_carry: i8,
    // results
    pub now: f64,
    pub asm_hits: u64,
    pub ok: u64,
    pub bad: u64,
    pub rs_fixed: u64,
    pub last_good: f64,
    pub vcid: [u64; 64],
    pub last_ids: Option<(u32, u32)>,
    log: VecDeque<LogRow>,
    decodes: Vec<Decode>,
    budget: f64,
    budget_t: f64,
    pub skipped: u64,
    pub last_text: String,
    // GVAR
    vis: Picture,
    ir: Picture,
    pub lines: u64,
    tables_dirty: bool,
}

/// The receiver of one profile.
pub struct LinkReceiver {
    id: ModeId,
    profile: Profile,
    rate: f64,
    link_idx: usize,
    dem: Demod,
    ch: Chain,
    n_in: u64,
    last_acq: f64,
    level: f32,
    next_pub: u64,
    next_img: f64,
    was_acquired: bool,
}
