// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The codes of the CubeSat framings: Reed-Solomon over GF(2^8) 0x187 (first root 112, root step 11, any number of parity bytes,
//! conventional or CCSDS dual basis), Golay (24,12), the CCSDS randomiser, the K = 7 r = 1/2 convolutional code (four output conventions)
//! with a block and a streaming soft Viterbi decoder, the Mobitex (12,8) Hamming code and block interleaver, CRC-16 XMODEM / X.25.
//!
//! Port of `core/src/cubesat/cubesat_proto.cpp`, `cubesat_more.cpp` and `core/src/mobitex/mobitex_fec.cpp` (after gr-satellites, Daniel
//! Estevez EA4GPZ and contributors, GPL-3.0-or-later, and libfec's `encode_rs_ccsds`).

use std::sync::OnceLock;

mod conv_stream;
mod rs_decode_n;

pub use conv_stream::*;
pub use rs_decode_n::*;

// ---------------------------------------------------------------- GF(2^8), 0x187

struct Gf {
    exp: [u8; 512],
    log: [u8; 256],
    /// conventional -> dual basis, and back
    tal: [u8; 256],
    tal1: [u8; 256],
}

static GF: Gf = build_gf();

// ---------------------------------------------------------------- Golay (24,12)

const GOLAY_P: [u16; 12] = [
    0x8ed, 0x1db, 0x3b5, 0x769, 0xed1, 0xda3, 0xb47, 0x68f, 0xd1d, 0xa3b, 0x477, 0xffe,
];

// ---------------------------------------------------------------- convolutional code K = 7, r = 1/2

/// The output conventions of the code (polynomials 79 and 109 in GNU Radio's notation).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConvKind {
    /// CCSDS: 79, -109 (second output inverted).
    Ccsds,
    /// NASA-DSN: -109, 79.
    NasaDsn,
    /// CCSDS without the inversion.
    CcsdsUninv,
    /// NASA-DSN without the inversion (U482C: 0x6D, 0x4F).
    NasaDsnUninv,
}

/// A continuous Viterbi decoder (trace-back 96 bits): push symbol pairs, take the decided bits from `out` as they become final.
pub struct ConvStream {
    out_tab: [[u8; 2]; 64],
    pm: [f32; 64],
    dec: Vec<u64>,
    /// Decided bits not yet taken.
    pub out: Vec<u8>,
}

const TB: usize = 96;
const CHUNK: usize = 64;

// ---------------------------------------------------------------- Mobitex (12,8) code, interleaver

const FEC8: [u8; 4] = [0xEC, 0xD3, 0xBA, 0x75];
const FEC12: [u16; 4] = [0xEC8, 0xD34, 0xBA2, 0x751];

#[cfg(test)]
mod tests;
