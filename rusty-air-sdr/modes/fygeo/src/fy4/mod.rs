// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! FengYun-4 LRIT (FY-4A: DVB-S2 QPSK 2/5 at 90 ksym/s; FY-4B: QPSK 8/9 at 120 ksym/s) and FY-4A
//! HRIT-II/III (QPSK 5/6 at 1 Msym/s): port of the FY-4 parts of core/src/fygeo (fygeo_proto.cpp,
//! fygeo_rx.cpp, fygeo_gen.cpp; the layouts follow SatDump, GPL-3.0, see THIRD_PARTY.md).
//!
//! The DVB-S2 baseband frames carry MPEG transport stream packets; on one PID a payload of about 1064
//! bytes holds a 40 byte IP/UDP style header and a 1024 byte CADU (1ACFFC1D, then a CCSDS AOS VCDU of
//! 1020 bytes: 6 byte header, 2 byte M_PDU header, 1012 bytes of packet zone; no Reed-Solomon). CP_PDUs
//! and files are the LRIT transport layer (xrit/proto.rs, raw mode, no packet CRC). The file headers are
//! FY-4's dialect: primary header, image information (type 1: satellite and instrument name, channel
//! and segment numbers), navigation (2, floats), annotation (4: the product's file name), time stamp
//! (5), key (7: non-zero = encrypted; such files are kept as they came, as in the C++). Pictures are
//! JPEG 2000 codestreams, one file for each segment, put together per channel and region.
//!
//! The DVB-S2 demodulator, LDPC and BCH are the `rusty-air-sdr-mode-dvbs` library.

use crate::xrit::proto::{Assembler, FileOut, Mux};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ImageOut, ModeId, Param, Receiver, Result, RxOutput,
    RxStatus, TableOut, TextOut,
};
use rusty_air_sdr_mode_dvbs::demod::{Demod, DemodSink, Standard};
use rusty_air_sdr_mode_dvbs::s2::tx::{S2Tx, S2TxConfig, Step};
use rusty_air_sdr_mode_dvbs::signal::{Signal, SignalConfig};
use std::collections::{HashMap, VecDeque};

mod fy4_receiver;
mod receiver_impl;
mod ts_cadus;

pub use receiver_impl::*;
pub use ts_cadus::*;

pub const LRIT_ID: ModeId = ModeId("fy_4_lrit");
pub const HRIT_ID: ModeId = ModeId("fy_4a_hrit_ii_iii");
pub const LRIT_RATE: f64 = 500_000.0;
pub const HRIT_RATE: f64 = 2_400_000.0;
pub const ZONE: usize = 1012;
pub const CADU: usize = 1024;
pub const ASM: u32 = 0x1ACF_FC1D;
pub const PID: u16 = 3004;
const SCID: u32 = 0x64;
const MAX_PRODUCTS: usize = 60;
const PIXEL_BUDGET: usize = 120_000_000;
const MAX_SIDE: usize = 2048;

/// The FY-4 links of the C++ (fygeo_tel.h).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Link {
    Fy4aLrit,
    Fy4bLrit,
    Fy4aHrit,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Fy4Headers {
    pub file_type: i32,
    pub header_length: u32,
    pub data_bits: u64,
    pub has_image: bool,
    pub sat_name: String,
    pub inst_name: String,
    pub bpp: i32,
    pub columns: i32,
    pub lines: i32,
    pub compression: i32,
    pub channel: i32,
    pub total_seg: i32,
    pub seg_no: i32,
    pub seg_pos: i32,
    pub seg_line: i32,
    pub algo: i32,
    pub lossless: i32,
    pub level: i32,
    pub has_nav: bool,
    pub projection: String,
    pub cfac: f32,
    pub lfac: f32,
    pub coff: f32,
    pub loff: f32,
    pub annotation: String,
    pub has_time: bool,
    pub days: i32,
    pub ms_of_day: u32,
    pub has_key: bool,
    pub key: u32,
}

/// The pieces of a FY-4 file name
/// `FY4A-_AGRI--_N_DISK_1047E_L1-_FDI-_MULT_NOM_20230101000000_20230101001459_4000M_V0001.HDF`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Fy4Name {
    pub sat: String,
    pub instrument: String,
    pub region: String,
    pub channel: String,
    pub start_sec: f64,
    /// sat/region/start: the segments of one picture have the same.
    pub group: String,
}

/// TS packets in, CADUs out (any PID whose reassembled payload holds the sync word in its first 128
/// bytes).
#[derive(Default)]
pub struct TsCadus {
    pids: HashMap<u16, (Vec<u8>, bool, u64)>,
    pub packets: u64,
    pub cadus: u64,
    pub ts_errors: u64,
}

// ------------------------------------------------------------------------------- products

#[derive(Clone, Debug)]
pub struct Product {
    pub id: u64,
    pub name: String,
    pub kind: &'static str,
    pub vcid: usize,
    pub apid: u16,
    pub w: usize,
    pub h: usize,
    pub pix: Vec<u8>,
    pub row_done: Vec<bool>,
    pub rows_done: usize,
    pub segs_done: i32,
    pub segs_total: i32,
    pub data: Vec<u8>,
    pub text: String,
    pub note: String,
    pub bytes: u64,
    pub complete: bool,
    pub errors: bool,
    dirty: bool,
    group: String,
}

/// Signal-level DVB-S2 sink: TS -> CADUs -> VCDUs -> whole files.
struct Chain {
    ts: TsCadus,
    asmb: Assembler,
    cadus: Vec<Vec<u8>>,
}

pub struct Fy4Receiver {
    link: Link,
    rate: f64,
    sym_override: Option<f64>,
    dem: Demod,
    chain: Chain,
    products: VecDeque<Product>,
    next_id: u64,
    pub image_segments: u64,
    pub images_done: u64,
    pub encrypted: u64,
    pub header_errors: u64,
    n_in: u64,
    next_pub: u64,
    pending: Vec<Decode>,
    texts: Vec<TextOut>,
}

// ------------------------------------------------------------------------------- test signal

pub const TEST_W: usize = 96;
pub const TEST_H: usize = 48;
pub const TEST_SEGS: usize = 2;
pub const TEST_TEXT: &str = "RustyAirSDR FY-4 test signal\r\nThis is a synthetic FengYun-4 LRIT message made by RustyAirSDR; nothing is transmitted.\r\n";

pub struct Fy4TestFile {
    pub vcid: usize,
    pub apid: u16,
    pub h: Fy4Headers,
    pub chunks: Vec<Vec<u8>>,
    pub file: Vec<u8>,
}

/// The transport stream of the test signal.
struct TsSource {
    mux: Mux,
    sat: &'static str,
    counter: u16,
    round: usize,
    fill: usize,
    fill_left: usize,
    cc: u8,
    q: Vec<u8>,
    qpos: usize,
}

/// The FY-4 test signal: DVB-S2 QPSK (normal frames, no pilots, roll-off 0.25) of the link.
pub struct Fy4Gen {
    id: ModeId,
    sig: Signal,
}

#[cfg(test)]
mod tests;
