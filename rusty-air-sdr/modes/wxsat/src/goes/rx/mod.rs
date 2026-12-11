// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GOES-R HRIT receiver (port of core/src/goes/goes_rx.cpp; GOES-16 / 18 / 19 on 1694.1 MHz, BPSK
//! 927 ksym/s). BPSK demodulator (FFT carrier search on the squared signal, root raised cosine 0.5,
//! Gardner, Costas); the frame start is found from the coded sync word in the soft symbols over three
//! frames, which also gives the pairing of the code symbols, whether G2 is inverted and whether the
//! frame bits are NRZ-M coded (GOES-19); then Viterbi, sync word, randomiser, Reed-Solomon (dual or
//! conventional basis, found out), and the transport layer and the files (proto.rs).

use super::proto::{Assembler, Product};
use crate::apt::parse_bool;
use crate::ccsds::{self, Viterbi};
use crate::demod::{Demod, Mod};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, ImageOut, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TextOut,
};
use std::collections::HashSet;

mod goes_receiver;
mod receiver_impl;

use receiver_impl::*;

pub const ID: ModeId = ModeId("goes_hrit");
pub const RATE: f64 = 2_400_000.0;
pub const SYM_RATE: f64 = 927_000.0;
const CODED: usize = 1020;
const FRAME_SYMS: usize = 2 * 8 * (CODED + 4);
const SYNC_FRAMES: usize = 3;
const PUB_SEC: f64 = 0.5;
/// Published pictures are scaled down to at most this many pixels on a side.
const MAX_SIDE: usize = 2048;

pub struct GoesReceiver {
    rate: f64,
    dem: Demod,
    pat: [[f32; 64]; 4],
    syms: Vec<(f32, f32)>,
    sync_buf: Vec<f32>,
    sync_base: i64,
    sym_idx: i64,
    next_search: i64,
    sym_sync: bool,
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
    asmb: Assembler,
    pub frames: u64,
    pub ok: u64,
    pub bad: u64,
    corrected: u64,
    n_in: u64,
    next_pub: u64,
    last_good: u64,
    acq_at: u64,
    reported: HashSet<u64>,
    jpeg: Vec<(u64, ImageOut)>,
    pending: Vec<Decode>,
    texts: Vec<TextOut>,
}
