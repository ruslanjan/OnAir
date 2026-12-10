// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The test signal of every link (port of core/src/xband/xband_gen.cpp): instrument packets of the test
//! picture (`instr::test_pixel`) in CADUs, or the link's own frames (DMSP, Oceansat-2, Kanopus-V), coded,
//! shaped with a root raised cosine and put on a carrier with an offset, a clock error, a phase ambiguity
//! and white noise. Formats from SatDump (GPL-3.0, Copyright Aang23 and contributors).

use crate::cadu::{Cadu, Mux};
use crate::ccsds::ConvEncoder;
use crate::instr::{self, APID_3A, OCM_FRAME, PMSS_FRAME, VIIRS, avhrr_packet, test_pixel};
use crate::link::{Fec, Link, Mod, Profile};
use crate::util::{PulseTable, Rng};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::collections::VecDeque;
use std::f64::consts::PI;

mod framer;
mod xband_gen;

pub(crate) use framer::*;
pub use xband_gen::*;

#[derive(Clone, Copy, Debug)]
pub struct GenConfig {
    pub profile: Profile,
    pub rate: f64,
    /// Es/N0 in dB; 99 or more: no noise.
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub clock_ppm: f64,
    pub phase_deg: f64,
    /// 0..3: 90 degree steps of the carrier, + 4: the Q rail inverted (the spectrum mirrored).
    pub ambiguity: u32,
    pub seed: u64,
}

/// The packets of the instrument of a link, the test picture.
struct Source {
    p: Profile,
    next_line: usize,
    seg: usize,
    viirs_seq: [u16; 22],
    modis_scan: usize,
}

const KAN_DER: [u8; 48] = [
    0x55, 0xE2, 0xA4, 0x6A, 0x30, 0xA7, 0xDA, 0x16, 0x24, 0x86, 0x39, 0x07, 0x0D, 0x1D, 0xEC, 0x64,
    0xF0, 0x3D, 0xD7, 0x66, 0x98, 0x08, 0x15, 0x94, 0xA0, 0xBA, 0x5B, 0x22, 0x3E, 0x67, 0x40, 0x1B,
    0x54, 0x3A, 0xB7, 0x2B, 0x9E, 0xB0, 0x4B, 0xD3, 0xB6, 0xF3, 0x8D, 0xF1, 0xE5, 0xC4, 0x27, 0x36,
];
const KAN_SYNC: [u8; 4] = [0b0000_0100, 0b1011_0011, 0b1110_0011, 0b0111_0101];
const KAN_ORDER: [usize; 8] = [1, 0, 3, 2, 5, 4, 7, 6];

/// Frames of a link as bits (before the symbol mapping).
pub struct Framer {
    p: Profile,
    l: Link,
    cadu: Cadu,
    mux: Mux,
    src: Source,
    pub frame: Vec<u8>,
    pub cadus: u64,
    enc: ConvEncoder,
    nrz: u8,
    rail_prev: [u8; 2],
    // Oceansat-2
    os_state: u8,
    os_fill: u8,
    ocm_mask: Vec<u8>,
    // Kanopus-V
    qd: (u8, u8),
    qd_first: bool,
    ccd_line: usize,
    ccd_id: usize,
    ccd_pass: usize,
    pmss: Vec<u8>,
}

const SPAN: i64 = 8;
const TAPS: usize = 2 * SPAN as usize;
const PHASES: usize = 256;

pub struct XbandGen {
    pub cfg: GenConfig,
    id: ModeId,
    l: Link,
    pub framer: Framer,
    bits: VecDeque<u8>,
    /// The pulse at PHASES fractions of a symbol, TAPS taps each (oldest symbol first).
    poly: Vec<f32>,
    /// Gaussian samples (unit variance), picked at random: cheaper than a Box-Muller pair per sample.
    gauss: Vec<f32>,
    syms: usize,
    i_ring: [f32; 64],
    q_ring: [f32; 64],
    sym_n: i64,
    s_time: f64,
    tstep: f64,
    rot: (f64, f64),
    rot_n: u32,
    scale: f64,
    sigma: f32,
    rng: Rng,
}
