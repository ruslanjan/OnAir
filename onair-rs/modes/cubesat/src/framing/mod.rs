// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The CubeSat framings without any radio, both directions (the test signals are built with the code they are checked by):
//!
//! * GOMspace NanoCom AX100 Mode 5: ASM 0x930B51DE, a Golay (24,12) length field (low 8 bits the length, 0x100 convolutional code,
//!   0x200 CCSDS scrambler, 0x400 Reed-Solomon (255,223)), the CSP packet.
//! * AX100 Mode 6: a Reed-Solomon (255,223) coded CSP packet inside a G3RUH scrambled HDLC frame (no FCS).
//! * CCSDS: ASM 0x1ACFFC1D, a randomised dual basis RS (255,223) block of a fixed length.
//! * GOMspace U482C: sync 0xC3AA6655, Golay length field, optional K = 7 convolutional code (terminated), scrambler and RS.
//! * CCSDS concatenated: the convolutional code running over the ASM and the RS block (interleave, basis, NRZ-M as configured).
//! * USP (SPUTNIX): a 64 bit sync word, a 64 symbol PLS code (48 or 223 data bytes), the CCSDS convolutional code over the scrambled,
//!   dual basis RS block holding a little endian length and the AX.25 frame.
//! * NGHam: sync 0x5DE62A7E, a 24 bit size tag, a scrambled RS code word (16 or 32 parity bytes) of a header byte, the payload and CRC-16.
//! * Mobitex / Mobitex-NX (BEESAT, TECHNOSAT): sync 0x5765 / 0x0EF0, control bytes with a (12,8) FEC byte, a callsign with CRC-16, then
//!   blocks of 18 data bytes + CRC in the (12,8) code, interleaved and scrambled.
//! * CSP v1 header (CubeSat Space Protocol).
//!
//! Port of `core/src/cubesat/cubesat_proto.cpp` and `cubesat_more.cpp`, re-implemented there after gr-satellites (Daniel Estevez EA4GPZ
//! and contributors, GPL-3.0-or-later: u482c_decode, ccsds_concatenated_deframer, usp_deframer, ngham_deframer, mobitex_deframer,
//! tubix20_reframer) and ngham.c of the NGHam reference code (Jon Petter Skagmo LA3JPA, LGPL-3.0).

use crate::fec::*;

mod mobitex_decode;
mod u482c_decode;

pub use mobitex_decode::*;
pub use u482c_decode::*;

/// The framings (the C++ `cubesat::Framing`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Framing {
    Ax25Afsk1200 = 0,
    Ax25G3ruh,
    Ax100Mode5,
    Ax100Mode6,
    CcsdsRs,
    U482c,
    CcsdsConcat,
    Usp,
    Ngham,
    Mobitex,
}

pub const NUM_FRAMINGS: usize = 10;
pub const ALL_FRAMINGS: [Framing; NUM_FRAMINGS] = [
    Framing::Ax25Afsk1200,
    Framing::Ax25G3ruh,
    Framing::Ax100Mode5,
    Framing::Ax100Mode6,
    Framing::CcsdsRs,
    Framing::U482c,
    Framing::CcsdsConcat,
    Framing::Usp,
    Framing::Ngham,
    Framing::Mobitex,
];

pub const ASM_AX100: u32 = 0x930B_51DE;
pub const ASM_CCSDS: u32 = 0x1ACF_FC1D;
pub const RS_PARITY: usize = 32;
pub const RS_MAX_DATA: usize = 223;
pub const AX100_VITERBI: u32 = 0x100;
pub const AX100_SCRAMBLER: u32 = 0x200;
pub const AX100_RS: u32 = 0x400;

// ---------------------------------------------------------------- CSP

/// CSP v1 header: priority 2, source 5, destination 5, destination port 6, source port 6, flags 8 bits, big endian.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CspHeader {
    pub prio: u8,
    pub src: u8,
    pub dst: u8,
    pub dport: u8,
    pub sport: u8,
    pub flags: u8,
}

// ---------------------------------------------------------------- U482C

pub const SYNC_U482C: u32 = 0xC3AA_6655;
pub const U482C_CONV: u32 = 0x100;
pub const U482C_SCRAMBLER: u32 = 0x200;
pub const U482C_RS: u32 = 0x400;

// ---------------------------------------------------------------- CCSDS concatenated

/// The CCSDS concatenated code's parameters (what gr-satellites' satellite table chooses per satellite).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ConcatParams {
    /// Data bytes of the frame (parity not included).
    pub frame_size: usize,
    pub interleave: usize,
    pub dual_basis: bool,
    /// NRZ-M precoding before the convolutional code.
    pub differential: bool,
    pub scrambler: bool,
    pub conv: ConvKind,
}

// ---------------------------------------------------------------- USP

pub const USP_SYNC: [u8; 8] = [80, 114, 246, 75, 45, 144, 177, 245];
pub const USP_PLS_BITS: usize = 64;
pub const USP_MAX_SYMBOLS: usize = 4080;
/// The PLS codes of the 48 and 223 data byte blocks (scrambled).
const USP_PLS: [u64; 2] = [0x719D_83C9_5342_2DFA, 0x24C8_D69C_0617_78AF];

// ---------------------------------------------------------------- NGHam

pub const SYNC_NGHAM: u32 = 0x5DE6_2A7E;
pub const NGH_TAG: [u32; 7] = [
    0x3B49CD, 0x4DDA57, 0x76939A, 0x9BB4AE, 0xA0FD63, 0xD66EF9, 0xED2734,
];
const NGH_PL: [usize; 7] = [28, 60, 92, 124, 156, 188, 220];
const NGH_FULL: [usize; 7] = [31, 63, 95, 127, 159, 191, 223];
pub const NGH_CW: [usize; 7] = [47, 79, 111, 159, 191, 223, 255];

// ---------------------------------------------------------------- Mobitex

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MobitexVariant {
    Default,
    Beesat1,
    Beesat9,
}

pub const SYNC_MOBITEX: u16 = 0x5765;
pub const SYNC_MOBITEX_NX: u16 = 0x0EF0;
pub const MOB_BLOCK: usize = 30;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct MobitexFrame {
    pub control: [u8; 2],
    /// "" for BEESAT-1.
    pub callsign: String,
    /// 18 data bytes each.
    pub blocks: Vec<Vec<u8>>,
    pub block_ok: Vec<bool>,
    /// Bits the FEC codes put right.
    pub bit_errors: usize,
    /// The frame as gr-satellites' tubix20_reframer outputs it: control, callsign, its CRC, the blocks, 0xAA, a 32 bit little endian
    /// error map, 0xBB.
    pub reframed: Vec<u8>,
}

/// The additive scrambler (GNU Radio lfsr: mask 0x22, seed 0x1FF, length 9).
struct MobLfsr(u32);

#[cfg(test)]
mod tests;
