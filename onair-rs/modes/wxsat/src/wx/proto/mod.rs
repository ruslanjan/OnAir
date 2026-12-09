// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Layers above the demodulator of the wxsat links, both directions (port of core/src/wxsat/wxsat_proto.cpp
//! and the NOAA frame of core/src/hrpt/hrpt_proto.cpp).
//!
//! Frame formats, sync words, offsets, the GAC scrambler and the instrument layouts (AVHRR GAC, HIRS,
//! MSU-MR on HRPT, MSU-GS, MWR, SEVIRI) are taken from SatDump's plugins noaa_metop_support,
//! meteor_support, elektro_arktika_support, aws_support and meteosat_support.
//! Copyright (c) Aang23 and contributors, GPL-3.0. Written for OnAir; see THIRD_PARTY.md.

use crate::apt::test_pixel;
use crate::ccsds::{self, Packet};
use std::sync::LazyLock;

mod hirs_decoder;
mod seviri_build_step;

pub use hirs_decoder::*;
pub use seviri_build_step::*;

pub const HRPT_WIDTH: usize = 2048;
pub const HRPT_CHANNELS: usize = 5;
pub const NOAA_WORDS: usize = 11090;
pub const NOAA_IMAGE_WORD: usize = 750;
pub const NOAA_SYNC: [u16; 6] = [0x284, 0x16F, 0x35C, 0x19D, 0x20F, 0x095];
pub const LINE_MS: f64 = 1000.0 / 6.0;

pub const GAC_BITS: usize = 33270;
pub const GAC_BYTES: usize = 4159;
pub const GAC_WORDS: usize = 3327;
pub const GAC_IMAGE_WORD: usize = 1182;
pub const GAC_WIDTH: usize = 409;
pub const GAC_SYNC: u64 = 0xA116_FD71;
pub const DSB_BYTES: usize = 104;
pub const DSB_SYNC: u64 = 0xEDE2;
pub const CADU: usize = 1024;
pub const MSU_SYNC: u64 = 0x0218_a7a3_92dd_9abf;
pub const MSU_MR_FRAME: usize = 11850;
pub const MSU_MR_WIDTH: usize = 1572;
pub const MSU_MR_CHANNELS: usize = 6;
pub const MSU_GS_IR_FRAME: usize = 1820;
pub const MSU_GS_VIS_FRAME: usize = 15210;
pub const MSU_GS_IR_WIDTH: usize = 183 * 18;
pub const MSU_GS_IR_CHANNELS: usize = 7;
pub const MSU_GS_IR_LINES: usize = 3400;
pub const MSU_GS_VIS_FULL_WIDTH: usize = 6004;
pub const MSU_GS_VIS_LINES: usize = 17200;
pub const MSU_GS_VIS_DECIM: usize = 4;
pub const MSU_GS_VIS_WIDTH: usize = MSU_GS_VIS_FULL_WIDTH / MSU_GS_VIS_DECIM;
pub const AWS_CADU: usize = 1279;
pub const AWS_CODED: usize = 1275;
pub const AWS_VCDU: usize = 1115;
pub const AWS_INTERLEAVE: usize = 5;
pub const MWR_WIDTH: usize = 145;
pub const MWR_CHANNELS: usize = 19;
pub const MWR_LINE_BYTES: usize = 7599;
pub const AWS_SCID: u16 = 0x0C2;
pub const HIRS_WIDTH: usize = 56;
pub const HIRS_CHANNELS: usize = 20;
pub const METEOR_PAYLOAD: usize = 948;
pub const RDAS_PAYLOAD: usize = 1000;

pub struct NoaaLine {
    pub day: u32,
    pub ms: u32,
    pub px: Vec<u16>,
}

// ------------------------------------------------------------------ GAC
static GAC_PN: LazyLock<Vec<u8>> = LazyLock::new(|| {
    let mut s = vec![0u8; 1023];
    s[..11].copy_from_slice(&[0, 0, 0, 0, 0, 1, 1, 1, 0, 1, 0]);
    for n in 11..1022 {
        s[n] = s[n - 1] ^ s[n - 5] ^ s[n - 6] ^ s[n - 8] ^ s[n - 11];
    }
    s
});

// ------------------------------------------------------------------ TIP / HIRS
const HIRS_POS: [usize; 36] = [
    16, 17, 22, 23, 26, 27, 30, 31, 34, 35, 38, 39, 42, 43, 54, 55, 58, 59, 62, 63, 66, 67, 70, 71,
    74, 75, 78, 79, 82, 83, 84, 85, 88, 89, 92, 93,
];
const HIRS_CH: [usize; 20] = [
    0, 16, 1, 2, 12, 3, 17, 10, 18, 6, 7, 19, 9, 13, 5, 4, 14, 11, 15, 8,
];

/// TIP minor frames -> HIRS lines.
#[derive(Clone, Debug)]
pub struct HirsDecoder {
    pub line: usize,
    aux: u32,
    have_any: bool,
    cur: Vec<u16>,
}

// ------------------------------------------------------------------ Meteor HRPT
const MET_OFF: [usize; 4] = [22, 278, 534, 790];
const MET_LEN: [usize; 4] = [238, 238, 238, 234];

const IR_OFF: [usize; 7] = [113, 305, 497, 689, 881, 1073, 1265];

pub struct MsuGsIr {
    pub counter: usize,
    pub segment: usize,
    pub seg: Vec<u16>,
}

/// MWR: packets of APID 100 into scans (19 x 145, channel major, 16 bit).
#[derive(Clone, Debug, Default)]
pub struct MwrDecoder {
    wip: Vec<u8>,
    pub lines: usize,
}

// ------------------------------------------------------------------ SEVIRI (MSG raw)
pub const SEVIRI_APID: u16 = 2046;
pub const SEVIRI_PKT: usize = 14378 + 8;
pub const SEVIRI_NRM_WIDTH: usize = 3834;
pub const SEVIRI_HRV_WIDTH: usize = 5751;
pub const SEVIRI_NRM_CHANNELS: usize = 11;
pub const SEVIRI_NRM_LINES: usize = 4482;
pub const SEVIRI_HRV_LINES: usize = 13500;
pub const SEVIRI_NRM_OUT_W: usize = SEVIRI_NRM_WIDTH / 2;
pub const SEVIRI_HRV_OUT_W: usize = SEVIRI_HRV_WIDTH / 3;
pub const SEVIRI_NRM_OUT_H: usize = SEVIRI_NRM_LINES / 2;
pub const SEVIRI_HRV_OUT_H: usize = SEVIRI_HRV_LINES / 3;

pub struct SeviriPacket {
    pub chunk: usize,
    pub line: usize,
    pub px: Vec<u16>,
}

#[cfg(test)]
mod tests;
