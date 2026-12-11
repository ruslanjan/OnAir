// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Instrument decoders of the links (port of core/src/xband/xband_instr.cpp), next to the packet builders
//! of the test signal. Packet layouts from SatDump's plugins jpss_support, eos_support, noaa_metop_support,
//! gcom_support, metopsg_support, landsat_support, proba_support, oceansat_support, kanopus_support and
//! dmsp_support (GPL-3.0, Copyright Aang23 and contributors), as the C++ has them.

use crate::cadu::{Demux, Header, Packet, pack10, pack12, parse_header, unpack10, unpack12};
use crate::ccsds::{RiceParams, rice_decode, rice_encode};
use crate::link::{Link, Profile};
use crate::oceansat_pn::OS_PN;
use crate::products::AvhrrCal;
use crate::store::Store;
use std::collections::BTreeMap;

mod dmsp_dec;
mod instruments;
mod viirs_dec;

pub use dmsp_dec::*;
pub use instruments::*;
pub use viirs_dec::*;

// ------------------------------------------------------------------ VIIRS
pub struct ViirsCh {
    pub apid: u16,
    pub name: &'static str,
    pub um: f64,
    pub zw: [usize; 6],
    pub zh: usize,
    pub width: usize,
    pub os: [usize; 6],
    pub scale: u32,
    pub reference: i32,
    pub decim: usize,
}

const ZM: [usize; 6] = [640, 368, 592, 592, 368, 640];
const ZI: [usize; 6] = [1280, 736, 1184, 1184, 736, 1280];
const ZD: [usize; 6] = [784, 488, 760, 760, 488, 784];
const O3: [usize; 6] = [1, 2, 3, 3, 2, 1];
const O1: [usize; 6] = [1; 6];

pub const VIIRS: [ViirsCh; 22] = [
    vc(804, "M1", 0.412, ZM, 16, 3200, O3, 8, 803, 1),
    vc(803, "M2", 0.445, ZM, 16, 3200, O3, 8, 802, 1),
    vc(802, "M3", 0.488, ZM, 16, 3200, O3, 8, 800, 1),
    vc(800, "M4", 0.555, ZM, 16, 3200, O3, 8, -1, 1),
    vc(801, "M5", 0.672, ZM, 16, 3200, O3, 8, 800, 1),
    vc(805, "M6", 0.746, ZM, 16, 3200, O1, 16, -1, 1),
    vc(806, "M7", 0.865, ZM, 16, 3200, O3, 8, -1, 1),
    vc(809, "M8", 1.24, ZM, 16, 3200, O1, 16, 808, 1),
    vc(807, "M9", 1.378, ZM, 16, 3200, O1, 16, -1, 1),
    vc(808, "M10", 1.61, ZM, 16, 3200, O1, 16, -1, 1),
    vc(810, "M11", 2.25, ZM, 16, 3200, O1, 16, 808, 1),
    vc(812, "M12", 3.7, ZM, 16, 3200, O1, 16, -1, 1),
    vc(811, "M13", 4.05, ZM, 16, 3200, O3, 8, -1, 1),
    vc(816, "M14", 8.55, ZM, 16, 3200, O1, 16, 815, 1),
    vc(815, "M15", 10.763, ZM, 16, 3200, O1, 16, -1, 1),
    vc(814, "M16", 12.013, ZM, 16, 3200, O1, 16, -1, 1),
    vc(818, "I1", 0.64, ZI, 32, 6400, O1, 16, -1, 1),
    vc(819, "I2", 0.865, ZI, 32, 6400, O1, 16, 818, 1),
    vc(820, "I3", 1.61, ZI, 32, 6400, O1, 16, 819, 1),
    vc(813, "I4", 3.74, ZI, 32, 6400, O1, 16, 812, 2),
    vc(817, "I5", 11.45, ZI, 32, 6400, O1, 16, 815, 2),
    vc(821, "DNB", 0.7, ZD, 16, 4064, O1, 2, -1, 1),
];

const VIIRS_RICE: RiceParams = RiceParams {
    bits_per_sample: 15,
    block_size: 8,
    rsi_blocks: 128,
    preprocess: true,
    byte_align_rsi: false,
};

#[derive(Clone, Default)]
struct Seg {
    det: Vec<Vec<u16>>, // [line * 6 + zone], zw * os values
    done: bool,
}

struct Group {
    idx: usize,
    ch: Vec<Seg>,
}

struct ViirsDec {
    plane: [usize; 22],
    groups: BTreeMap<u64, Group>,
    cur_key: [u64; 22],
    have: [bool; 22],
    end_seq: [u32; 22],
    next_idx: usize,
    lines: u64,
}

// ------------------------------------------------------------------ MODIS
const MODIS_1KM_UM: [f64; 31] = [
    0.412, 0.443, 0.488, 0.531, 0.551, 0.667, 0.667, 0.678, 0.678, 0.748, 0.869, 0.905, 0.936,
    0.94, 3.75, 3.959, 3.959, 4.05, 4.465, 4.515, 1.375, 6.715, 7.325, 8.55, 9.73, 11.03, 12.02,
    13.335, 13.635, 13.935, 14.235,
];
const MODIS_1KM_NAME: [&str; 31] = [
    "8", "9", "10", "11", "12", "13L", "13H", "14L", "14H", "15", "16", "17", "18", "19", "20",
    "21", "22", "23", "24", "25", "26", "27", "28", "29", "30", "31", "32", "33", "34", "35", "36",
];
const MODIS_500_UM: [f64; 5] = [0.469, 0.555, 1.24, 1.64, 2.13];
const MODIS_250_UM: [f64; 2] = [0.645, 0.858];

struct ModisDec {
    p250: [usize; 2],
    p500: [usize; 5],
    p1k: [usize; 31],
    lines: usize,
    last_scan: i32,
    started: bool,
    bad: u64,
}

// ------------------------------------------------------------------ AVHRR (MetOp packets)
pub const APID_3A: u16 = 103;
pub const APID_3B: u16 = 104;
pub const AVHRR_USER: usize = 12960;
const AVHRR_DATA: usize = 14;
const AVHRR_FIRST: usize = 55;
pub const AVHRR_W: usize = 2048;
const AVHRR_WORDS: usize = (AVHRR_USER - AVHRR_DATA) * 8 / 10;

struct AvhrrDec {
    plane: [usize; 5],
    lines: usize,
    last_ms: Option<u32>,
    cal: AvhrrCal,
}

// ------------------------------------------------------------------ AMSR2
struct Amsr2Dec {
    plane: [usize; 20],
    lines: usize,
    cur: usize,
}

// ------------------------------------------------------------------ Landsat TIRS
struct TirsDec {
    plane: [usize; 3],
    lines: [usize; 3],
}

const TIRS_PKT: usize = 5848;
const TIRS_WORDS: usize = (TIRS_PKT - 31) * 2 / 3;

// ------------------------------------------------------------------ METimage
pub struct MetCfg {
    pub marker: u8,
    pub idx: usize,
    pub depth: u32,
    pub rev: bool,
}
pub const METIMAGE: [MetCfg; 20] = [
    mc(30, 0, 18, true),
    mc(28, 1, 18, true),
    mc(26, 2, 18, true),
    mc(25, 3, 17, true),
    mc(23, 4, 17, true),
    mc(24, 5, 17, true),
    mc(22, 6, 17, true),
    mc(4, 7, 17, false),
    mc(12, 8, 17, false),
    mc(8, 9, 17, false),
    mc(17, 10, 17, false),
    mc(15, 11, 18, false),
    mc(16, 12, 18, false),
    mc(20, 13, 18, false),
    mc(40, 14, 18, false),
    mc(39, 15, 18, false),
    mc(37, 16, 17, false),
    mc(34, 17, 17, false),
    mc(35, 18, 17, false),
    mc(33, 19, 17, false),
];
const MET_SUB: usize = 56;
const MET_SEG: usize = 58;
pub const MET_WIDTH: usize = MET_SUB * MET_SEG;
const MET_TRIM: usize = 56;

struct MetimageDec {
    plane: [usize; 20],
    wip: Vec<u16>,
    segs: usize,
    any: bool,
    line_count: u64,
}

// ------------------------------------------------------------------ DMSP OLS (RTD frames)
pub const DMSP_SYNC: u64 = 0b1010110011111;
const OLS_W: usize = 490 * 15;

struct DmspDec {
    vis: usize,
    ir: usize,
    lines: usize,
    pos: usize,
    dir: u8,
    sync: usize,
    alarm_lines: u64,
    vrow: Vec<u16>,
    irow: Vec<u16>,
}

// ------------------------------------------------------------------ Proba-V VEGETATION (S-band, 12-bit lines)
struct VegSpec {
    apid: u16,
    frm: usize,
    width: usize,
}
const VEG: [VegSpec; 18] = [
    vs(290, 7818, 5200),
    vs(274, 7818, 5200),
    vs(322, 7818, 5200),
    vs(282, 1554, 1024),
    vs(298, 1554, 1024),
    vs(330, 1554, 1024),
    vs(289, 7818, 5200),
    vs(273, 7818, 5200),
    vs(321, 7818, 5200),
    vs(281, 1554, 1024),
    vs(297, 1554, 1024),
    vs(329, 1554, 1024),
    vs(292, 7818, 5200),
    vs(276, 7818, 5200),
    vs(324, 7818, 5200),
    vs(284, 1554, 1024),
    vs(300, 1554, 1024),
    vs(332, 1554, 1024),
];

struct VegDec {
    plane: [usize; 18],
    lines: [usize; 18],
}

// ------------------------------------------------------------------ Oceansat-2 OCM (92220-byte frames)
pub const OCM_FRAME: usize = 92220;
pub const OCM_SYNC: u64 = 0b0000000111111011111000010011001101;
const OCM_W: usize = 4072;

const OCM_START: usize = 1889 + 964 * 15 + 2;

pub struct OcmDec {
    plane: [usize; 8],
    lines: usize,
    pub mask: Vec<u8>,
}

// ------------------------------------------------------------------ Kanopus-V PMSS (1960-byte frames)
pub const PMSS_FRAME: usize = 1960;
const PMSS_LINES: usize = 495;
const PMSS_PX: usize = 1928;

struct KanopusDec {
    plane: [usize; 10],
    lines: usize,
    global: usize,
    cnt: bool,
    bad_cnt: u32,
    wip: Vec<u8>,
    wip_id: [u32; 16],
    images: u64,
    n_lines: [usize; 10],
}

// ------------------------------------------------------------------ the instruments of a link
enum Dec {
    None,
    Viirs(Box<ViirsDec>),
    Modis(Box<ModisDec>),
    Avhrr(Box<AvhrrDec>),
    Amsr2(Box<Amsr2Dec>),
    Tirs(Box<TirsDec>),
    Metimage(Box<MetimageDec>),
    Dmsp(Box<DmspDec>),
    Veg(Box<VegDec>),
    Ocm(Box<OcmDec>),
    Kanopus(Box<KanopusDec>),
}

pub struct Instruments {
    profile: Profile,
    link: Link,
    pub store: Store,
    dec: Dec,
    demux: Vec<Demux>,
    pkts: Vec<Packet>,
    /// Packets per APID.
    pub apids: BTreeMap<u16, u64>,
    pub sat: String,
    pub scid: Option<u32>,
}
