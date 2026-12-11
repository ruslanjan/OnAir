// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Small pieces shared by the receivers and generators of this crate: a
//! deterministic noise source, the root raised cosine, streaming filters and
//! the pictures (channel planes kept line by line, turned into `ImageOut`).

use rusty_air_sdr_core::{Complex32, Error, ImageOut, Result};
use std::f64::consts::PI;

mod picture;

pub use picture::*;

/// Deterministic PRNG (xorshift64*), with Gaussian samples (Box-Muller).
#[derive(Clone, Debug)]
pub struct Rng {
    s: u64,
    spare: Option<f32>,
}

/// Decimating FIR (Hamming windowed sinc), complex data on a doubled ring.
#[derive(Clone, Debug)]
pub struct FirDec {
    taps: Vec<f32>,
    re: Vec<f32>,
    im: Vec<f32>,
    pos: usize,
    n: usize,
    dec: usize,
    cnt: usize,
}

/// Root raised cosine matched filter (unit energy), streaming.
#[derive(Clone, Debug)]
pub struct RrcFilter {
    h: Vec<f32>,
    re: Vec<f32>,
    im: Vec<f32>,
    np: usize,
    pos: usize,
}

/// A table of a windowed root raised cosine, for the generators.
#[derive(Clone, Debug)]
pub struct PulseTable {
    tab: Vec<f32>,
    pub span: i64,
    res: usize,
    /// Energy of the pulse (sum of squares per symbol).
    pub energy: f64,
}

/// A picture of `channels` planes, `width` wide, kept line by line (8 bit,
/// channel major per line: px[c * width + x]). Lines never received stay
/// absent (black). At most `max_lines` lines.
#[derive(Clone, Debug)]
pub struct Picture {
    pub key: String,
    pub name: String,
    pub width: usize,
    pub channels: usize,
    pub max_lines: usize,
    pub lines: Vec<Option<Vec<u8>>>,
    pub dirty: bool,
    pub got: u64,
}

/// Signal-time publishing cadence: true every `period` samples.
#[derive(Clone, Debug)]
pub struct Every {
    period: u64,
    next: u64,
}

#[cfg(test)]
mod tests;
