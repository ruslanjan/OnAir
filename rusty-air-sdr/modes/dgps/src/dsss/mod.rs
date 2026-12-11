// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The spread-spectrum front end SBAS and NavIC share: 1023-chip Gold codes at
//! 1.023 Mchip/s sampled at 2.048 MS/s, FFT acquisition over a Doppler grid,
//! and a tracking channel (FLL pull-in, Costas PLL, early-late DLL, C/N0)
//! that hands out one prompt correlation per code period.
//!
//! The acquisition follows the GNSS mode's design (rusty-air-sdr-mode-gnss `acq.rs`):
//! one bin is 1 kHz at this rate, so a Doppler of k kHz is a shift of the input
//! spectrum by k bins, and a second spectrum mixed down by 500 Hz gives the
//! half-kHz bins. That crate's acquirer is fixed to the GPS PRNs, so this one
//! takes any code.

use rusty_air_sdr_core::Complex32;
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::{Arc, LazyLock};

mod channel;

pub use channel::*;

/// Sample rate of the SBAS and NavIC receivers.
pub const FS: f64 = 2.048e6;
/// Samples per code period (1 ms).
pub const N: usize = 2048;
pub const CHIPS: usize = 1023;
pub const CHIP_RATE: f64 = 1.023e6;
const STEP_HZ: f64 = 500.0;

/// G2 delays (chips) of the SBAS PRNs 120..=158 (RTCA DO-229, the gps.gov
/// L1 C/A PRN code assignments).
const SBAS_DELAY: [u16; 39] = [
    145, 175, 52, 21, 237, 235, 886, 657, 634, 762, 355, 1012, 176, 603, 130, 359, 595, 68, 386,
    797, 456, 499, 883, 307, 127, 211, 121, 118, 163, 628, 853, 484, 289, 811, 202, 1021, 463, 568,
    904,
];

/// NavIC (IRNSS SPS ICD Table 7): the G2 start states of the L5 PRNs 1..=14,
/// bit 1 first as written in the ICD.
const NAVIC_G2_L5: [&str; 14] = [
    "1110100111",
    "0000100110",
    "1000110100",
    "0101110010",
    "1110110000",
    "0001101011",
    "0000010100",
    "0100110000",
    "0010011000",
    "1101100100",
    "0001001100",
    "1101111100",
    "1011010010",
    "0111101010",
];

// ------------------------------------------------------------------ acquisition

/// One signal found.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AcqHit {
    pub prn: u8,
    pub doppler_hz: f64,
    /// Where a code period starts, samples after the start of the block.
    pub code_start: f64,
    /// Peak over the mean of the grid.
    pub ratio: f32,
}

pub struct Acquirer {
    ifft: Arc<dyn Fft<f32>>,
    fft: Arc<dyn Fft<f32>>,
    /// Milliseconds summed without phase.
    pub ms: usize,
    spectra: Vec<Vec<Complex32>>,
    half_turn: Vec<Complex32>,
    work: Vec<Complex32>,
    scratch: Vec<Complex32>,
    power: Vec<f32>,
    grid: Vec<f32>,
    /// Half-width of the Doppler search, Hz.
    pub range_hz: f64,
    pub threshold: f32,
}

// ------------------------------------------------------------------ test signals

/// One satellite's spread signal at FS for a generator.
pub struct SigGen {
    code: Vec<f32>,
    /// Chips, 0..1023.
    code_phase: f64,
    code_step: f64,
    carr_phase: u32,
    carr_step: u32,
    amp: f32,
    /// Code periods sent.
    pub epoch: u64,
}

// ------------------------------------------------------------------ tracking

const PERIOD: u64 = (CHIPS as u64) << 32;
const HALF: i64 = 1 << 31;
const FLL_MS: u64 = 200;
const CN0_MS: u32 = 100;

/// exp(-j 2 pi k / 1024).
static CARRIER: LazyLock<Vec<Complex32>> = LazyLock::new(|| {
    (0..1024)
        .map(|k| {
            let a = -2.0 * PI * k as f64 / 1024.0;
            Complex32::new(a.cos() as f32, a.sin() as f32)
        })
        .collect()
});

pub struct Channel {
    pub prn: u8,
    /// code[1022], code[0..1023], code[0].
    code: Vec<f32>,
    carrier_hz: f64,
    code_phase: u64,
    code_rate: f64,
    carr_phase: u32,
    carr_freq: f64,
    carr_int: f64,
    acc: [Complex32; 3],
    acc_n: u32,
    pub ms: u64,
    prev_p: Complex32,
    pub noise_var: f64,
    pow_sum: f64,
    pow_len: f64,
    pow_n: u32,
    /// dB-Hz, NaN before the first estimate.
    pub cn0: f64,
    low: u32,
    pub dead: bool,
    /// Prompt correlations (in phase) of the code periods since the caller
    /// last took them, from the end of the pull-in on.
    pub prompts: Vec<f32>,
}

#[cfg(test)]
mod tests;
