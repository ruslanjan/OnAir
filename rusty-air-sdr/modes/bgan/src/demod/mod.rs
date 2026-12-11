// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! BGAN forward-bearer demodulator of one carrier (TS 102 744-2-1 frame structure). The method: comb
//! correlation of the pilots finds timing and the fine frequency, the unique word gives the frame start and
//! subtype, then every frame is demodulated with a pilot-based channel estimate and its FEC blocks are
//! turbo decoded and parsed.

use crate::phy::{BEARERS, Bearer, FrameLayout, TurboDecoder, UW, frame_layout, soft_demap, table};
use crate::sig::{BlockKind, CarrierSig, block_looks_valid, parse_block};
use rusty_air_sdr_core::Complex32;
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::Arc;

mod process_frame;
mod search;

pub use search::*;

/// What a demodulator knows.
#[derive(Clone, Debug)]
pub struct DemodStatus {
    /// 0 searching, 1 frame sync (pilots and unique word), 2 signalling decoded.
    pub state: i32,
    /// Index into `BEARERS`, -1 not known.
    pub bearer: i32,
    /// Subtype of the unique word.
    pub subtype: i32,
    pub cfo_hz: f64,
    pub esn0_db: f64,
    pub cn0_dbhz: f64,
    pub frames: u64,
    pub frames_decoded: u64,
    pub frames_lost: u64,
    pub blocks_ok: u64,
    pub blocks_bad: u64,
    pub blocks_empty: u64,
    pub block_ok_rate: f32,
    /// Recent share of non-empty FEC blocks, -1 before any decode.
    pub occupancy: f32,
    /// Frame sync holds but nothing decodes (no published tables, or below the code's limit).
    pub structure_only: bool,
    pub sig: CarrierSig,
}

/// Demodulator of one forward bearer at a given symbol rate.
pub struct BearerDemod {
    fs: f64,
    sym_rate: i32,
    sps: f64,
    sps_nom: f64,
    sps_est: f64,
    mf: Vec<f32>,
    hist: Vec<Complex32>,
    y: Vec<Complex32>,
    y_base: i64,
    st: DemodStatus,
    lines: Vec<String>,
    decode_all: bool,
    force: Option<usize>,
    cand: Vec<usize>,
    locked: bool,
    mix_hz: f64,
    mix_phase: f64,
    frame_start: f64,
    f_cyc: f64,
    bearer_idx: usize,
    decided: Option<usize>,
    misses: u32,
    ok_run: u32,
    cycles_since_ok: u32,
    ok_ema: f32,
    occ_ema: f32,
    layout: FrameLayout,
    layout_for: Option<usize>,
    next_rate: [i32; 16],
    next_mod: [bool; 16],
    next_valid: bool,
    sync_run: u32,
    big_slope: Option<f64>,
    dec: TurboDecoder,
    fft: Option<(usize, Arc<dyn Fft<f32>>)>,
    planner: FftPlanner<f32>,
}
