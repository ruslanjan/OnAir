// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The receiver of the links (port of core/src/xband/xband_rx.cpp): one receiver, one profile per mode.
//! The demodulator, then the phase and pairing ambiguities settled by the sync word (the buffered symbols
//! are searched under every hypothesis; a hypothesis is kept only when a frame decodes from it), the K = 7
//! Viterbi or none, NRZ-M, the CADU layer and the instrument decoders. DMSP, Oceansat-2 and Kanopus-V have
//! their own framing. `push_cadu` takes decoded CADUs (a .cadu file) without the demodulator.
//!
//! Output: a decode when a spacecraft / virtual channel is first seen and when the sync is found, tables
//! of the link, the virtual channels and the APIDs, the channel pictures and products, the constellation.

use crate::cadu::{ASM, Cadu, parse_header};
use crate::ccsds::{ConvEncoder, Deframer, Viterbi};
use crate::demod::Demod;
use crate::instr::{DMSP_SYNC, Instruments, OCM_FRAME, OCM_SYNC, PMSS_FRAME};
use crate::link::{Fec, Link, Mod, Profile};
use crate::products::make_products;
use crate::signal::kanopus_tables;
use crate::util::sat8;
use rusty_air_sdr_core::{Complex32, Decode, ImageOut, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use std::collections::BTreeSet;

mod kanopus;
mod publish;
mod search;

use kanopus::*;
use publish::*;

const KAN_BITS: usize = 3072 * 8;
const IMAGE_WIDTH: usize = 1600;

struct Stats {
    state: u8,
    blocks_ok: u64,
    blocks_bad: u64,
    asm_hits: u64,
    rs_corrected: u64,
    vcid_frames: [u64; 64],
    scid: Option<u32>,
    vcid: Option<u32>,
    phase: String,
    level_db: f32,
    frame_lock: bool,
}

struct Kanopus {
    bits: Vec<u8>,
    w: usize,
    skip: usize,
    bad: u32,
    locked: bool,
    prev: Option<(u8, u8)>,
    frm: Vec<u8>,
    left: usize,
    sr: [u8; 16],
    sync: bool,
    skip_bytes: usize,
}

pub struct XbandRx {
    p: Profile,
    l: Link,
    id: ModeId,
    rate: f64,
    dem: Demod,
    cadu: Cadu,
    cadu_plain: Option<Cadu>,
    pub inst: Instruments,
    st: Stats,
    // the ambiguity search
    sym_i: Vec<f32>,
    sym_q: Vec<f32>,
    locked: bool,
    hyp_t: usize,
    hyp_al: usize,
    frame_syms: usize,
    since_search: usize,
    // the locked path
    pending: Option<f32>,
    align_done: bool,
    prev_i: u8,
    prev_q: u8,
    nrz_prev: u8,
    vit: Viterbi,
    def: Deframer,
    os_def: [Deframer; 2],
    os_prev: [u8; 2],
    kan: Kanopus,
    tmp: Vec<u8>,
    // time in input samples
    n_in: u64,
    last_frame_n: u64,
    next_pub: u64,
    next_img: u64,
    seen: BTreeSet<(u32, u32)>,
    decodes: Vec<Decode>,
    syms: Vec<(f32, f32)>,
}
