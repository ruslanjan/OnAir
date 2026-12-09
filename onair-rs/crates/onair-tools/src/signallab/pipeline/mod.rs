// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The whole Signal Lab pipeline. Stage 1 isolates the channel; stage 2
//! ranks the modulation families; for the best few, stage 3 estimates the
//! rate and recovers the symbols, and stages 4-5 try the line codes,
//! descramblers and (PSK) phase rotations, and keep the combination whose
//! frames carry a checksum, or else the most consistent sync word. Stage 6
//! describes the fields.

use super::channel::{Burst, ChannelInfo, ChannelOptions, measure_channel};
use super::checksum::{CheckKind, ChecksumHit, find_checksums};
use super::classify::{Mod, ModResult, classify, power_law_offset};
use super::fields::{ColumnStat, Field, column_stats, suggest_fields};
use super::frame::{FrameInfo, SyncCandidate, bit_autocorr, find_frames, frames_for};
use super::linecode::{
    LineCode, LineCodeGuess, SCRAMBLERS, apply_line_guess, descramble, invert, rank_line_codes,
};
use super::rate::{
    RateEstimate, RateResult, combine_rates, rate_autocorr, rate_cyclo, rate_spectral_line,
    rate_zero_crossing, symbol_signal,
};
use super::recover::{Symbols, recover_symbols, symbols_to_bits};
use super::{Bits, bits_to_hex};
use crate::util::{Cf, c64, channelise, mix, moving_average, sanitise};
use num_complex::Complex64;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

mod attempt;
mod options;
mod run;

use attempt::attempt;
use options::{additive, downstream, drop_artifacts, normalise_polarity, rotate, trim_to_checksum};
pub use run::{analyse, analyse_bits, apply_line_code, reframe};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Options {
    pub min_gap_sec: f64,
    /// Unknown: automatic.
    pub force_mod: Mod,
    /// 0: automatic.
    pub force_order: usize,
    /// 0: automatic.
    pub force_baud: f64,
    pub gray: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Analysis {
    /// Rate of the analysed (channelised) samples.
    pub fs: f64,
    pub channel: ChannelInfo,
    pub modulation: ModResult,
    pub rate: RateResult,
    pub used_mod: Mod,
    pub used_order: usize,
    /// Per burst.
    pub symbols: Vec<Symbols>,
    /// Per burst, straight from the slicer.
    pub raw_bits: Vec<Bits>,
    pub line_codes: Vec<LineCodeGuess>,
    pub line: LineCodeGuess,
    /// Per burst, after the line code, descrambler and polarity.
    pub bits: Vec<Bits>,
    pub frame: FrameInfo,
    pub checks: Vec<ChecksumHit>,
    pub fields: Vec<Field>,
    pub columns: Vec<ColumnStat>,
    pub name: String,
    pub notes: String,
    /// What each stage decided, in words.
    pub log: Vec<String>,
}

#[derive(Default)]
struct Down {
    line: LineCodeGuess,
    ranked: Vec<LineCodeGuess>,
    bits: Vec<Bits>,
    frame: FrameInfo,
    checks: Vec<ChecksumHit>,
    score: f64,
}

#[derive(Default)]
struct Attempt {
    modulation: Mod,
    order: usize,
    rate: RateResult,
    mod_index: f64,
    spacing_hz: f64,
    dev_hz: f64,
    sym: Vec<Symbols>,
    raw: Vec<Bits>,
    down: Down,
    score: f64,
    log: Vec<String>,
}
