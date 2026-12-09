// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Sync word hunters on a bit stream: the AX100 / CCSDS ASM framer (`AsmFramer`, the C++ `AsmFramer` of `cubesat_rx.cpp`) and the hunter
//! of the U482C, NGHam, Mobitex, USP and CCSDS concatenated framings (`MoreHunter`, `cubesat_more.cpp`): either polarity, a few bit errors
//! in the sync word, an early look at the header to drop false syncs, and the frame's own checks (Golay, Viterbi, Reed-Solomon, CRC).

use crate::fec::{ConvStream, golay_decode};
use crate::framing::*;
use std::collections::VecDeque;

mod asm_framer;
mod more_hunter;

use asm_framer::*;

const ASM_MAX_ERR: u32 = 2;

/// What the ASM framer completed.
pub struct AsmEvent {
    pub ccsds: bool,
    pub body: Vec<u8>,
    pub flags: u32,
    /// The sync word came, the length field did not decode.
    pub golay_failed: bool,
}

#[derive(PartialEq, Eq, Clone, Copy)]
enum AsmSt {
    Hunt,
    Golay,
    Body,
}

/// The AX100 (0x930B51DE) and CCSDS (0x1ACFFC1D) sync words, either polarity, two bit errors; then the Golay field and the bytes it gives,
/// or the fixed CCSDS block.
pub struct AsmFramer {
    st: AsmSt,
    sh: u32,
    nb: u32,
    inv: bool,
    ccsds: bool,
    acc: u32,
    acc_bits: u32,
    flags: u32,
    need: usize,
    body: Vec<u8>,
    pub ccsds_len: usize,
}

// ---------------------------------------------------------------- the stream hunter

/// A frame of the more framings.
#[derive(Clone, Debug, Default)]
pub struct MoreFrame {
    pub framing: Option<Framing>,
    /// "U482C", "NGHam", "Mobitex-NX", "BEESAT-1" ...
    pub name: String,
    /// The packet (U482C), the frame (CCSDS), the AX.25 frame (USP), the payload (NGHam), the reframed frame (Mobitex).
    pub data: Vec<u8>,
    pub rs_errors: Option<usize>,
    /// What validated it.
    pub how: String,
    pub inverted: bool,
    pub bit_pos: u64,
    pub callsign: String,
    /// Mobitex: data blocks with a good CRC, data blocks in the frame.
    pub blocks_ok: usize,
    pub blocks_all: usize,
}

/// The settings that a satellite table would choose.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MoreConfig {
    pub u482c: bool,
    pub ngham: bool,
    pub mobitex: bool,
    pub usp: bool,
    pub concat: bool,
    pub concat_params: ConcatParams,
    pub mobitex_variant: MobitexVariant,
}

const SYNC_ERR_U482C: u32 = 4;
const SYNC_ERR_NGHAM: u32 = 4;
const SYNC_ERR_MOBITEX: u32 = 1;
const SYNC_ERR_USP: u32 = 13;
const SYNC_ERR_CONCAT: u32 = 4;
const MAX_PEND: usize = 4096;

#[derive(Clone, Copy)]
struct Pend {
    start: u64,
    inv: bool,
    need: usize,
    checked: bool,
}

/// One sync word in a stream of soft bits (either polarity); hands out the `need` soft bits after it (sign corrected).
struct SyncScan {
    sync: u64,
    mask: u64,
    len: u32,
    max_err: u32,
    need: usize,
    ring: Vec<f32>,
    pos: u64,
    sh: u64,
    pend: VecDeque<Pend>,
    /// Bits to look at before the frame's real length is known (0: no early look).
    early_bits: usize,
    skip_until: u64,
}

/// Every hunter of the more framings on one bit stream.
pub struct MoreHunter {
    cfg: MoreConfig,
    u482c: SyncScan,
    ngham: SyncScan,
    mob: SyncScan,
    mob_nx: SyncScan,
    usp: SyncScan,
    concat_asm: [SyncScan; 2],
    vit: [ConvStream; 2],
    prev_soft: f32,
    nbits: u64,
    diff_prev: [u8; 2],
    last_data: Vec<u8>,
    last_pos: u64,
    /// Frames that failed their checks after a sync word.
    pub failed: u64,
}
