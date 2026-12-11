// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! FY-3 (Fengyun-3 polar orbit) AHRPT and MPT, the layers above the demodulator, both directions
//! (port of core/src/fy3/fy3_proto.cpp). The instrument formats follow SatDump's fengyun3 plug-in
//! (GPL-3.0-or-later, Aang23 and contributors, https://github.com/SatDump/SatDump,
//! plugins/fengyun3_support): the frame layouts, sync words and field positions are its findings;
//! the code is written for RustyAirSDR.
//!
//! Channel coding: each QPSK rail carries its own CCSDS convolutional code (K = 7, r = 1/2, G2
//! inverted); the decoded rail bits (x, y) go through a differential decoder that makes the chain
//! immune to the QPSK phase ambiguity; the bits that come out are CADUs of 1024 bytes (sync word
//! 0x1ACFFC1D, CCSDS randomiser, Reed-Solomon (255,223) interleave 4, dual basis).
//!
//! Instruments ride on the virtual channels of the VCDUs (892 bytes: 10 bytes of headers, 882 of data):
//! VIRR (FY-3A / B / C, virtual channel 5): frames of 26050 bytes on a 60-bit sync word, 10 channels
//! x 2048 pixels of 10 bits, a time stamp. MERSI (virtual channel 3 and others): a bit stream of head
//! frames (48-bit sync) and scan lines (28-bit sync), 12 bits a pixel. MWRI: frames on a sync word,
//! 16-bit pixels. The other instruments are named and counted.

use crate::ccsds;

mod inst;
mod mersi_reader;

pub use inst::*;
pub use mersi_reader::*;

// ------------------------------------------------------------------ satellites
pub struct Sat {
    pub name: &'static str,
    pub scid: u32,
    pub norad: u32,
}

pub const SATS: [Sat; 8] = [
    Sat {
        name: "FY-3A",
        scid: 49,
        norad: 32958,
    },
    Sat {
        name: "FY-3B",
        scid: 50,
        norad: 37214,
    },
    Sat {
        name: "FY-3C",
        scid: 51,
        norad: 39260,
    },
    Sat {
        name: "FY-3D",
        scid: 52,
        norad: 43010,
    },
    Sat {
        name: "FY-3E",
        scid: 56,
        norad: 49008,
    },
    Sat {
        name: "FY-3F",
        scid: 60,
        norad: 57490,
    },
    Sat {
        name: "FY-3G",
        scid: 64,
        norad: 56232,
    },
    Sat {
        name: "FY-3H",
        scid: 68,
        norad: 65815,
    },
];

// ------------------------------------------------------------------ instruments
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Inst {
    Virr,
    Mersi1,
    Mersi2,
    MersiLL,
    Mersi3,
    MersiRM,
    Mwri,
    Mwri2,
    MwriRM,
    Mwhs,
    Mwts,
    Erm,
    Gas,
    Waai,
    Xeuvi,
    WindRad,
    Pmr,
}

// ------------------------------------------------------------------ differential coding
/// The receiver's side: the rail bits (x, y) of this step give the data pair (hi, lo), hi first.
#[derive(Clone, Copy, Debug, Default)]
pub struct DiffDecoder {
    xp: u8,
    yp: u8,
}

/// The test signal's side: the data pair (hi, lo) gives the rail bits (x, y) that `DiffDecoder`
/// turns back into it.
#[derive(Clone, Copy, Debug, Default)]
pub struct DiffEncoder {
    xp: u8,
    yp: u8,
}

// ------------------------------------------------------------------ frames
pub const CADU_BYTES: usize = 1024;
pub const CODED_BYTES: usize = 1020;
pub const VCDU_BYTES: usize = 892;
pub const ZONE: usize = 882;
pub const FILL_VCID: u32 = 63;

#[derive(Clone, Debug)]
pub struct Cadu {
    pub scid: u32,
    pub vcid: u32,
    pub fhp: usize,
    pub counter: u32,
    pub data: Vec<u8>,
    pub rs_errors: usize,
}

/// Bits appended MSB first (the instrument streams are not byte aligned).
#[derive(Clone, Debug, Default)]
pub struct BitWriter {
    pub bytes: Vec<u8>,
    pub nbit: usize,
    acc: u8,
}

// ------------------------------------------------------------------ VIRR
pub const VIRR_FRAME_BYTES: usize = 26050;
pub const VIRR_CHANNELS: usize = 10;
pub const VIRR_WIDTH: usize = 2048;
pub const VIRR_WORD_BIT: usize = 436 * 8 + 2;
pub const VIRR_LINE_MS: f64 = 1000.0 / 6.0;
pub const VIRR_SYNC: u64 =
    0b1010_0001_0001_0110_1111_1101_0111_0001_1001_1101_1000_0011_1100_1001_0101;
const VIRR_TIME: usize = 26041 * 8 + 2;

#[derive(Clone, Debug)]
pub struct VirrLine {
    pub days: u32,
    pub ms: u32,
    /// VIRR_CHANNELS x VIRR_WIDTH, channel major, 10 bit.
    pub px: Vec<u16>,
}

// ------------------------------------------------------------------ MWRI
/// MWRI (FY-3D virtual channel 10) and MWRI-2 (FY-3F / FY-3H virtual channel 42): frames on a sync
/// word, channels of 16-bit pixels scanned right to left, a time stamp.
pub struct MwriCfg {
    pub channels: usize,
    pub width: usize,
    pub sync: u64,
    pub sync_bits: usize,
    pub frame_bytes: usize,
    pub data_byte: usize,
    pub ch_stride: usize,
    pub little_endian: bool,
    pub period_sec: f64,
}

static MWRI: MwriCfg = MwriCfg {
    channels: 10,
    width: 266,
    sync: 0xEB90_1ACF_FC1D,
    sync_bits: 48,
    frame_bytes: 7546,
    data_byte: 200,
    ch_stride: 727,
    little_endian: true,
    period_sec: 1.7,
};
static MWRI2: MwriCfg = MwriCfg {
    channels: 26,
    width: 492,
    sync: 0xA7F8_AAAA_EB90_352E,
    sync_bits: 64,
    frame_bytes: 43000,
    data_byte: 1008,
    ch_stride: 1604,
    little_endian: false,
    period_sec: 1.8,
};

#[derive(Clone, Debug, Default)]
pub struct MwriLine {
    /// Seconds since 1970 (0: not plausible).
    pub time: f64,
    /// channels x width, channel major, left to right.
    pub px: Vec<u16>,
}

const EPOCH_2000_DAYS: f64 = 10957.0;

// ------------------------------------------------------------------ frame sync
/// A bit stream cut into frames: a sync word (exact), then a fixed length. Frames include the sync.
#[derive(Clone, Debug)]
pub struct FrameSync {
    sync: u64,
    sync_bits: usize,
    frame_bits: usize,
    mask: u64,
    shift: u64,
    inside: bool,
    cur: Vec<u8>,
    nbits: usize,
    acc: u8,
}

// ------------------------------------------------------------------ MERSI
pub struct MersiCfg {
    pub ch250: usize,
    pub ch1000: usize,
    pub width250: usize,
    pub head_bits: usize,
    pub scan250_bits: usize,
    pub scan1000_bits: usize,
    /// Pixel data starts at this byte / bit of a scan frame (after its sync word).
    pub img_byte: usize,
    pub img_bit: usize,
    pub ms_scale: f64,
    pub time3g: bool,
}

static MERSI1: MersiCfg = mc(5, 15, 8192, 206_048, 99_120, 25_392, 92, 1e3, false);
static MERSI2: MersiCfg = mc(6, 19, 8192, 1_329_256, 98_856, 25_128, 59, 1e3, false);
static MERSI3: MersiCfg = mc(6, 19, 8192, 1_329_256, 98_904, 25_176, 65, 1e4, false);
static MERSILL: MersiCfg = mc(2, 16, 6144, 419_176, 74_976, 19_680, 146, 1e4, false);
static MERSIRM: MersiCfg = mc(0, 8, 1560 * 4, 42_864, 18_816, 18_816, 2, 1e4, true);

pub const MERSI_HEAD_SYNC: u64 = 0x55AA_55AA_55AA;
pub const MERSI_SCAN_SYNC: u32 = 0b0111_1111_1111_1000_0000_0000_0100;
/// Seconds between two scans (10 rows of the 1 km grid).
pub const MERSI_SCAN_SEC: f64 = 1.5;

/// One row of one channel of the picture (1 km grid, 8 bit), as it grows: a 250 m channel's row is
/// the average of the lines of its four that arrived so far.
#[derive(Clone, Debug)]
pub struct MersiRow {
    /// Scan counted from the first heard by this reader.
    pub scan: u64,
    /// Seconds since 1970 of the scan's head frame (on-board clock; 0 when unknown).
    pub time: f64,
    /// Row 0 .. 9 in the scan.
    pub row: usize,
    pub ch: usize,
    pub px: Vec<u8>,
}

/// Reads the MERSI bit stream of a virtual channel (882 bytes a VCDU) into picture rows.
pub struct MersiReader {
    cfg: &'static MersiCfg,
    sh_head: u64,
    sh_scan: u32,
    cur: Vec<u8>,
    cur_bits: usize,
    cur_size: usize,
    byte_acc: u8,
    inside: bool,
    was_head: bool,
    last_time: f64,
    scan: Option<u64>,
    scan_time: f64,
    acc: Vec<u32>,
    cnt: Vec<u8>,
    pub scans: u64,
    pub lines: u64,
}

#[cfg(test)]
mod tests;
