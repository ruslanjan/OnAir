// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! HRPT / AHRPT receiver (port of core/src/hrpt/hrpt_rx.cpp). MetOp AHRPT: QPSK, the phase
//! ambiguity from the encoded sync word (two hits a frame apart under one of the 8 symmetries), soft
//! Viterbi, CADUs, Reed-Solomon, space packets, AVHRR lines of APID 103 / 104. NOAA HRPT: BPSK,
//! Manchester chips (both chip phases tried), 60-bit sync, minor frames. In the automatic setting the
//! two are tried in turn (NOAA, retired, one time in three).

use super::Variant;
use super::proto::*;
use crate::ccsds::{self, Deframer, PacketDemux, Viterbi, xform};
use crate::demod::Demod;
use crate::fy3::proto::{CODED_BYTES, decode_cadu};
use crate::util::{Picture, sat8};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, ImageOut, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use std::collections::{BTreeMap, VecDeque};

mod new;
mod receiver_impl;

const MAX_LINES: usize = 4000;
const FRAME_PAIRS: i64 = 8192;
const CODED_BITS: usize = CODED_BYTES * 8;
const PUB_SEC: f64 = 1.0;
const SUP_SEC: f64 = 0.05;
const AUTO_SEQ: [Variant; 3] = [Variant::Metop, Variant::Metop, Variant::Noaa];

pub struct HrptReceiver {
    id: ModeId,
    rate: f64,
    setting: Option<Variant>,
    var: Variant,
    auto_idx: usize,
    view: String,
    dem: Demod,
    // MetOp: ambiguity search
    pairs: VecDeque<(i8, i8)>,
    pair_n: i64,
    aw: [u64; 8],
    ahits: [VecDeque<i64>; 8],
    search_lock: bool,
    xt: usize,
    vit: Viterbi,
    sr: u32,
    in_frame: bool,
    inv: bool,
    frame_lock: bool,
    frame_bits: usize,
    misses: u32,
    since_frame: u64,
    frame: Vec<u8>,
    drop_search: bool,
    bad_run: u32,
    demux: BTreeMap<u32, PacketDemux>,
    // NOAA: Manchester chips
    prev_chip: f32,
    chip_n: u64,
    def: [Deframer; 2],
    def_use: Option<usize>,
    // picture
    pic: Picture,
    have_line: bool,
    last_ms: u32,
    last_idx: usize,
    // counters
    frames_ok: u64,
    frames_bad: u64,
    rs_corrected: u64,
    asm_hits: u64,
    packets: u64,
    packets_lost: u64,
    apid: [u64; 4],
    vc_frames: BTreeMap<u32, u64>,
    lines: u64,
    scid: Option<u32>,
    sat: Option<&'static str>,
    onboard_ms: Option<u32>,
    // time
    n_in: u64,
    next_pub: u64,
    next_sup: u64,
    last_good: Option<u64>,
    last_asm: u64,
    var_start: u64,
    pending: Vec<Decode>,
}
