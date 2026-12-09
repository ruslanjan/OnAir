// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GSM 06.10 full-rate speech codec (RPE-LTP, 13 kbit/s), the codec EchoLink carries in its RTP packets (payload type 3).
//!
//! Ported from the OnAir C++ `core/src/echolink/gsm610.cpp`, which is written from the algorithm description of ETSI EN 300 961
//! (GSM 06.10): the 16-bit fixed-point arithmetic of its section 5, preprocessing, LPC analysis, short-term analysis and synthesis
//! filters, long-term predictor, RPE grid selection and APCM quantisation. See THIRD_PARTY.md.
//!
//! Frame: 160 samples of 16-bit PCM at 8 kHz (20 ms) <-> 33 bytes: a 4-bit 0xD signature and the 260 coded bits, most significant bit
//! first (the libgsm "gsm_frame" layout, RTP payload type 3, RFC 3551 section 4.5.8).

// The loops keep the index form of the standard, so that they are easy to compare with it.
#![allow(clippy::needless_range_loop)]

mod analysis;
mod coding;

use analysis::{
    add, asl, asr, autocorrelation, coeff0_12, coeff13_26, coeff27_39, decode_lar, gabs, l_add,
    larp_to_rp, ltp_parameters, mult, mult_r, quantize_lar, reflection_coefficients, st_analysis,
    st_synthesis, sub, transform_to_lar, weighting_filter,
};
pub use coding::{pack, unpack};

pub const FRAME_SAMPLES: usize = 160;
pub const FRAME_BYTES: usize = 33;

type Word = i16;

const MIN_WORD: i32 = -32768;
const MAX_WORD: i32 = 32767;

const DLB: [Word; 4] = [6554, 16384, 26214, 32767];
const QLB: [Word; 4] = [3277, 11469, 21299, 32767];
const H: [Word; 11] = [-134, -374, 0, 2054, 5741, 8192, 5741, 2054, 0, -374, -134];
const NRFAC: [Word; 8] = [29128, 26215, 23832, 21846, 20165, 18725, 17476, 16384];
const FAC: [Word; 8] = [18431, 20479, 22527, 24575, 26623, 28671, 30719, 32767];
const A: [Word; 8] = [20480, 20480, 20480, 20480, 13964, 15360, 8534, 9036];
const B: [Word; 8] = [0, 0, 2048, -2560, 94, -1792, -341, -1144];
const MIC: [Word; 8] = [-32, -32, -16, -16, -8, -8, -4, -4];
const MAC: [Word; 8] = [31, 31, 15, 15, 7, 7, 3, 3];
const INVA: [Word; 8] = [13107, 13107, 13107, 13107, 19223, 17476, 31454, 29708];
const LAR_BITS: [u32; 8] = [6, 6, 5, 5, 4, 4, 3, 3];

/// The 76 coded parameters of one frame.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct GsmParams {
    pub larc: [i16; 8],
    pub nc: [i16; 4],
    pub bc: [i16; 4],
    pub mc: [i16; 4],
    pub xmaxc: [i16; 4],
    pub xmc: [[i16; 13]; 4],
}

struct BitW<'a> {
    p: &'a mut [u8; FRAME_BYTES],
    bit: usize,
}

struct BitR<'a> {
    p: &'a [u8; FRAME_BYTES],
    bit: usize,
}

/// The encoder.
#[derive(Clone)]
pub struct GsmEncoder {
    dp0: [Word; 280],
    z1: Word,
    l_z2: i32,
    mp: Word,
    u: [Word; 8],
    larpp: [[Word; 8]; 2],
    j: usize,
}

/// The decoder.
#[derive(Clone)]
pub struct GsmDecoder {
    dp0: [Word; 280],
    nrp: Word,
    v: [Word; 9],
    larpp: [[Word; 8]; 2],
    j: usize,
    msr: Word,
}

#[cfg(test)]
mod tests;
