// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Synthetic "unknown" signals with a known truth, and the evaluation that
//! runs the pipeline on many of them and counts how often each stage gets the
//! truth back. None of the generated signals is a real protocol.

use super::Bits;
use super::checksum::{CHECK_ALGOS, checksum};
use super::classify::Mod;
use super::linecode::{LineCode, SCRAMBLERS, encode_line, invert, scramble};
use super::pipeline::{Options, analyse};
use super::recover::rrc;
use crate::util::{Cf, Rng};
use std::f64::consts::PI;

mod generate;
mod random;

pub use generate::generate;
pub use random::{check_case, evaluate, random_spec, random_sync};

#[derive(Debug, Clone)]
pub struct GenSpec {
    pub modulation: Mod,
    pub order: usize,
    pub fs: f64,
    pub baud: f64,
    pub offset_hz: f64,
    pub snr_db: f64,
    /// FSK modulation index (tone spacing / baud); MSK / GMSK 0.5.
    pub h: f64,
    /// Symbol clock error of the transmitter.
    pub clock_ppm: f64,
    pub line: LineCode,
    pub scrambler: Option<usize>,
    pub preamble_bits: usize,
    pub sync: Bits,
    pub payload_bytes: usize,
    pub crc_algo: Option<usize>,
    pub frames: usize,
    /// Silence between frames (0: a continuous stream).
    pub gap_sec: f64,
    /// PSK / QAM root-raised-cosine roll-off.
    pub rolloff: f64,
    pub seed: u64,
}

#[derive(Debug, Clone, Default)]
pub struct GenTruth {
    pub payloads: Vec<Bits>,
    pub sync: Bits,
    pub frame_bits: usize,
}

pub struct EvalStage {
    pub name: &'static str,
    pub tested: usize,
    pub ok: usize,
}

pub struct EvalReport {
    pub stages: Vec<EvalStage>,
    pub cases: usize,
    pub text: String,
}
