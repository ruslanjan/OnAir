// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The first-generation burst demodulator (port of `demodBurst2`, `decodeCombined` and helpers of `core/src/sarsat/sarsat_rx.cpp`).
//!
//! The burst at 32 kHz is rotated to 0 Hz; each bit is two half-bit vector sums. Bit timing, bit rate (+-1 %) and polarity are found
//! by sliding the 24 sync bits over the burst with the differential slicer (the angle between the halves), then the message bits are
//! detected coherently against the burst's own residual carrier (the +-1.1 rad Manchester modulation leaves cos(1.1) of it in every
//! bit), scaled to log-likelihood ratios and decoded by soft decision (Chase: 128 test patterns on the 7 least reliable bits) with a
//! margin check, a repair-cost check and the BCH codes.

use super::proto::{Beacon, LONG_BITS, SHORT_BITS, SYNC_BITS, bch1_correct, decode, sync_bits};
use crate::util::bits_hex;
use rusty_air_sdr_core::Complex32;

mod demod_burst;

pub use demod_burst::*;

type Cd = num_complex::Complex<f64>;

/// The rate the burst processing works at.
pub const FS: f64 = 32_000.0;
pub const BIT_RATE: f64 = super::proto::BIT_RATE;
/// A repair counts only when the soft confidence of the repaired bits stays under this x the mean confidence per repaired bit.
pub const REPAIR_COST_PER_BIT: f64 = 1.0;
/// A repaired message is kept only when the winning codeword is this much closer than the next one (mean |soft| units).
pub const REPAIR_MARGIN: f64 = 1.5;

/// Soft bits of a burst whose checks failed (for repeat combining): > 0 is a 1, sync polarity applied.
#[derive(Clone, Debug, Default)]
pub struct SoftBurst {
    pub soft: Vec<f32>,
    pub test: bool,
    pub conf: f32,
    /// Further timings of the same burst, best first.
    pub alt: Vec<Vec<f32>>,
}

#[derive(Clone, Copy, Debug, Default)]
struct Cand {
    matches: i32,
    conf: f64,
    t0: f64,
    r: f64,
    inv: bool,
    test: bool,
}

struct Slicer {
    p: Vec<Cd>,
    n: usize,
    coherent: bool,
    cost_per_bit: f64,
}
