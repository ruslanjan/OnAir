// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! FY-3 AHRPT and MPT receiver (port of core/src/fy3/fy3_rx.cpp). The channel coding and the
//! instrument frame layouts follow SatDump's fengyun3 plug-in (GPL-3.0-or-later); see THIRD_PARTY.md.
//!
//! Chain: the symbol rate measured when it is not set (the line at the symbol rate in the spectrum of
//! the signal's power), the QPSK demodulator (crate::demod), two independent K = 7 Viterbi decoders
//! whose pair alignment and polarity are found from the path metrics, the differential decoder, the
//! sync word under the eight arrangements of the rails (all eight keep watching, so a quarter-turn
//! slip of the carrier costs a few frames), Reed-Solomon, virtual channels, instruments, pictures.

use super::proto::*;
use crate::ccsds::{PacketDemux, Viterbi, xform};
use crate::demod::{Demod, Mod};
use crate::util::{Picture, sat8};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, ImageOut, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use rustfft::num_complex::Complex;
use rustfft::{Fft, FftPlanner};
use std::collections::BTreeMap;
use std::sync::Arc;

mod rail_search;
mod rate_meter;
mod receiver_impl;
mod tables;

pub use rate_meter::*;
use tables::*;

pub const MAX_ROWS: usize = 4000;
const SEARCH_SYMS: usize = 40_000;
const ASM: u32 = 0x1ACF_FC1D;
const CODED_BITS: usize = CODED_BYTES * 8;
const RATE_N: usize = 1 << 14;
const RATE_BLOCKS: usize = 48;
const PUB_SEC: f64 = 1.0;
const SUP_SEC: f64 = 0.05;

/// A satellite preset: label, symbol rate, roll-off.
pub struct Preset {
    pub label: &'static str,
    pub rs: f64,
    pub alpha: f64,
}

pub const AHRPT_PRESETS: [Preset; 6] = [
    Preset {
        label: "FY-3C 1701.4 MHz (2.6 Msym/s)",
        rs: 2.6e6,
        alpha: 0.5,
    },
    Preset {
        label: "FY-3A / FY-3B 1704.5 MHz (2.8 Msym/s)",
        rs: 2.8e6,
        alpha: 0.5,
    },
    Preset {
        label: "FY-3G X-band (6 Msym/s)",
        rs: 6e6,
        alpha: 0.35,
    },
    Preset {
        label: "FY-3D X-band (30 Msym/s)",
        rs: 30e6,
        alpha: 0.35,
    },
    Preset {
        label: "FY-3F X-band (38.4 Msym/s)",
        rs: 38.4e6,
        alpha: 0.35,
    },
    Preset {
        label: "FY-3E / FY-3H X-band (38.4 Msym/s)",
        rs: 38.4e6,
        alpha: 0.35,
    },
];
pub const MPT_PRESETS: [Preset; 2] = [
    Preset {
        label: "FY-3A / FY-3B MPT 7750 MHz (18.7 Msym/s)",
        rs: 18.7e6,
        alpha: 0.5,
    },
    Preset {
        label: "FY-3C MPT 7780 MHz (18.7 Msym/s)",
        rs: 18.7e6,
        alpha: 0.5,
    },
];

/// The symbol rate line in the spectrum of |x|^2 (the signal's power is cyclostationary at the
/// symbol rate; a carrier offset does not move it).
struct RateMeter {
    fft: Arc<dyn Fft<f32>>,
    buf: Vec<Complex<f32>>,
    psd: Vec<f64>,
    fill: usize,
    blocks: usize,
}

struct Stream {
    sync: Option<FrameSync>,
    mersi: Option<MersiReader>,
    last_counter: Option<u32>,
    demux: PacketDemux,
}

struct Img {
    inst: Inst,
    pic: Picture,
    have_line: bool,
    last_ms: u32,
    last_idx: usize,
    have_t: bool,
    t0: f64,
    last_seg: i64,
    cur_scan: Option<(u64, i64)>,
}

#[derive(Default, Clone, Copy)]
struct InstStat {
    frames: u64,
    units: u64,
}

pub struct Fy3Receiver {
    id: ModeId,
    product: u8,
    rate: f64,
    // settings
    preset: usize,
    rs_user: f64,
    view: String,
    // rate
    rs: f64,
    alpha: f64,
    rs_measured: f64,
    auto_idx: usize,
    meter: Option<RateMeter>,
    dem: Demod,
    // code search
    sym_abs: u64,
    sb_i: Vec<i8>,
    sb_q: Vec<i8>,
    buf_start: u64,
    hold: u64,
    rail_locked: bool,
    rail_t: [usize; 2],
    rail_q: [f32; 2],
    hyp: usize,
    phase_abs: u64,
    first: Option<(i8, i8)>,
    vit: [Viterbi; 2],
    dd: [DiffDecoder; 8],
    sr_w: [u32; 8],
    bit_cnt: i64,
    last_hit: [i64; 8],
    confirm: [u32; 8],
    // frames
    sr: u32,
    in_frame: bool,
    inv: bool,
    frame_lock: bool,
    frame_bits: usize,
    misses: u32,
    since_frame: u64,
    frame: Vec<u8>,
    // instruments
    streams: BTreeMap<u32, Stream>,
    imgs: BTreeMap<Inst, Img>,
    inst_stat: BTreeMap<Inst, InstStat>,
    vc_frames: BTreeMap<u32, u64>,
    // counters
    frames_ok: u64,
    frames_bad: u64,
    rs_corrected: u64,
    asm_hits: u64,
    lines: u64,
    scid: Option<u32>,
    last_vcdu: Option<(u32, u32, u32)>,
    onboard_ms: Option<u32>,
    // time
    n_in: u64,
    next_pub: u64,
    next_sup: u64,
    last_good: Option<u64>,
    rail_at: u64,
    start: u64,
    last_acq: u64,
    pending: Vec<Decode>,
}
