// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! xRIT receiver (port of core/src/goes/goes_rx.cpp as the GK-2A and Elektro-L modes use it; copied
//! from the wxsat crate's GOES HRIT port and widened to other symbol rates, QPSK and the GK-2A dialect).
//!
//! BPSK or QPSK demodulator (FFT carrier search on the squared / fourth-power signal, root raised
//! cosine 0.5, Gardner, Costas); the frame start is found from the coded sync word in the soft symbols
//! over three frames, which also gives the pairing of the code symbols, whether G2 is inverted, whether
//! the frame bits are NRZ-M coded and (QPSK: G1 on I, G2 on Q) whether I and Q are swapped by the
//! carrier loop's lock point; then Viterbi, sync word, randomiser, Reed-Solomon (dual or conventional
//! basis, found out), and the transport layer and the files (proto.rs).

use super::proto::{Assembler, Dialect, Kind, Product, ZONE_BYTES, compression_name};
use crate::ccsds::{self, Viterbi};
use crate::demod::{Demod, Mod};
use rusty_air_sdr_core::{Complex32, Decode, ImageOut, ModeId, RxOutput, RxStatus, TextOut};
use std::collections::HashSet;

mod status;
mod sync_search;

pub use status::*;

const CODED: usize = 1020;
const FRAME_SYMS: usize = 2 * 8 * (CODED + 4);
const SYNC_FRAMES: usize = 3;
const PUB_SEC: f64 = 0.5;
/// Published pictures are scaled down to at most this many pixels on a side.
const MAX_SIDE: usize = 2048;

pub struct XritReceiver {
    pub id: ModeId,
    /// Shown in front of the products' titles and in the text pane ("GK-2A LRIT").
    pub tag: &'static str,
    rate: f64,
    sym_rate: f64,
    qpsk: bool,
    dem: Demod,
    pat: [[f32; 64]; 4],
    syms: Vec<(f32, f32)>,
    sync_buf: Vec<f32>,
    sync_buf2: Vec<f32>,
    sync_base: i64,
    sym_idx: i64,
    next_search: i64,
    sym_sync: bool,
    swap: bool,
    g2inv: bool,
    nrzm: bool,
    nrz_prev: u8,
    align: i64,
    first: f32,
    vit: Viterbi,
    fstate: u8,
    reg: u32,
    reg_bits: u32,
    collected: usize,
    misses: u32,
    inv: bool,
    frame: Vec<u8>,
    rs_dual: bool,
    pub asmb: Assembler,
    pub frames: u64,
    pub ok: u64,
    pub bad: u64,
    corrected: u64,
    n_in: u64,
    next_pub: u64,
    last_good: u64,
    acq_at: u64,
    reported: HashSet<u64>,
    jpeg: Vec<ImageOut>,
    pending: Vec<Decode>,
    texts: Vec<TextOut>,
}
