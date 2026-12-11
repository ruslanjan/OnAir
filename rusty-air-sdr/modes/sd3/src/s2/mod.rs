// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The DVB-S2 links (port of the GRB / UHRIT part of core/src/sd3/sd3_rx.cpp, sd3_proto.cpp and sd3_gen.cpp): GOES-R GRB on
//! 1686.6 MHz and GK-2A UHRIT on 8070 MHz. The DVB-S2 receiver of the dvbs crate hands over the data fields of the generic stream;
//! a byte-aligned sync search cuts the 2048-byte CADUs out of them; AOS M_PDUs carry space packets (CRC-32 checked).
//!
//! * GRB: virtual channels 5 and 6 (the two polarisations), the GRB payloads of each APID (sequence flags), ABI picture blocks in
//!   JPEG 2000 (decoded with hayro-jpeg2000) placed on a reduced full-disk / CONUS / mesoscale canvas per APID, SUVI and GLM
//!   products and metadata named.
//! * UHRIT: every CADU's CRC-16, packets per virtual channel and APID, reassembled into xRIT files (named from their annotation).
//!
//! Formats from SatDump's goes_support and gk2a_support plugins (GPL-3.0, Copyright Aang23 and contributors).

use crate::j2kenc;
use crate::links::{ASM, Profile};
use crate::proto::*;
use rusty_air_sdr_core::{
    Complex32, Decode, Generator, ImageOut, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use rusty_air_sdr_mode_dvbs::demod::{BbFrame, Demod, DemodSink, Standard};
use rusty_air_sdr_mode_dvbs::s2::tx::{FieldSource, S2Tx, S2TxConfig, Step};
use rusty_air_sdr_mode_dvbs::signal::{Signal, SignalConfig};
use std::collections::{BTreeMap, VecDeque};

mod grb_decoder;
mod receiver_impl;

pub use grb_decoder::*;
pub use receiver_impl::*;

pub const CADU: usize = 2048;
pub const MPDU: usize = 2034;

// ------------------------------------------------------------------ CADUs in the data fields

/// Byte-aligned sync search: a CADU is taken when the sync word is at its start and at the start of the next one.
#[derive(Default)]
pub struct CaduStream {
    buf: Vec<u8>,
}

// ------------------------------------------------------------------ GRB

const ABI_BASES: [(u16, usize); 10] = [
    (0x90, 0),
    (0xB0, 1),
    (0xD0, 2),
    (0xF0, 3),
    (0x110, 0),
    (0x130, 1),
    (0x150, 2),
    (0x170, 3),
    (0x190, 0),
    (0x1A0, 1),
];
const ABI_RES: [f64; 16] = [
    1.0, 0.5, 1.0, 2.0, 1.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0,
];

struct Canvas {
    f: usize,
    w: usize,
    h: usize,
    px: Vec<u8>,
    dirty: bool,
    touched: u64,
}

#[derive(Default)]
struct Wip {
    active: bool,
    valid: bool,
    sec: Vec<u8>,
    data: Vec<u8>,
}

const MAX_PAYLOAD: usize = 8 << 20;

/// GRB packets -> products.
#[derive(Default)]
pub struct GrbDecoder {
    dem: Option<[AosDemux; 2]>,
    wip: [BTreeMap<u16, Wip>; 2],
    canvas: BTreeMap<u16, Canvas>,
    names: BTreeMap<u16, String>,
    clock: u64,
    pub crc_bad: u64,
    pub packets: u64,
    pub payloads: u64,
    pub blocks: u64,
    pub j2k_bad: u64,
    pub apids: BTreeMap<u16, u64>,
    events: Vec<Decode>,
}

// ------------------------------------------------------------------ UHRIT

/// UHRIT CADUs -> xRIT files.
#[derive(Default)]
pub struct UhritDecoder {
    dem: BTreeMap<u8, AosDemux>,
    wip: BTreeMap<(u8, u16), Vec<u8>>,
    pub crc_bad: u64,
    pub frame_crc_bad: u64,
    pub packets: u64,
    pub files: u64,
    pub apids: BTreeMap<u16, u64>,
    done: Vec<(Vec<u8>, u8, u16)>,
}

// ------------------------------------------------------------------ receiver

#[derive(Default)]
struct Sink {
    cadu: CaduStream,
    out: Vec<Vec<u8>>,
    frames: u64,
}

pub struct S2Receiver {
    id: ModeId,
    profile: Profile,
    rate: f64,
    sym: f64,
    dem: Demod,
    sink: Sink,
    grb: GrbDecoder,
    uhrit: UhritDecoder,
    cadus: u64,
    vcid: [u64; 64],
    last: Option<(u32, u32)>,
    n_in: u64,
    last_good: f64,
    next_img: f64,
    next_tab: f64,
    budget: f64,
    budget_t: f64,
    skipped: u64,
    log: VecDeque<String>,
}

/// CADU bytes of the test signal (GRB or UHRIT).
struct CaduSource {
    profile: Profile,
    stream: VecDeque<u8>,
    counter: u32,
    seq: u16,
    line: u32,
}

/// The test signal of GRB (QPSK 9/10) or UHRIT (8PSK 2/3, pilots).
pub struct S2Gen {
    id: ModeId,
    sig: Signal,
}
