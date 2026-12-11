// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The radio side of the CubeSat receiver, at 96 kHz: an FM front end (channel filters, discriminators in Hz, FM clicks clipped, carrier
//! and SNR from 20 ms power blocks, an AFC that follows the Doppler shift of a pass), the direct 2-FSK / GMSK slicer (G3RUH descrambler
//! optional), the audio FSK path of the GOMspace U482C radios and the Bell 202 AFSK 1200 demodulator.
//!
//! Port of `core/include/dect2/packet/packet_demod.h`, `core/src/packet/packet_demod.cpp` and the `AudioFsk` / `DiffDet` parts of
//! `core/src/cubesat/cubesat_rx.cpp`. The input is already at 96 kHz (the engine resamples), so the decimation stages of the C++ are gone.

use rusty_air_sdr_ax25::hdlc::{Event, Hdlc};
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_dsp::fir::lowpass_taps;
use rusty_air_sdr_dsp::{ComplexFir, RealFir};
use std::collections::VecDeque;
use std::f64::consts::PI;

mod fm_front;

pub use fm_front::*;

pub const RATE: f64 = 96_000.0;
const BLOCK: usize = 1920; // 20 ms
const NOISE_BLOCKS: usize = 250;

/// One sample of every output of the front end.
#[derive(Clone, Copy, Default)]
pub struct FrontOut {
    /// The wide channel's discriminator, Hz (clipped).
    pub wide: f32,
    /// The narrow (Bell 202) channel's discriminator, Hz.
    pub narrow: f32,
}

/// The FM front end.
pub struct FmFront {
    chan: ComplexFir,
    chan2: ComplexFir,
    prev: Complex32,
    prev2: Complex32,
    clip: f32,
    afc_max: f64,
    pub afc_on: bool,
    // level, carrier, AFC
    blk_sum: f64,
    blk_disc: f64,
    blk_n: usize,
    blocks: VecDeque<f64>,
    sorted: Vec<f64>,
    nf: f64,
    nf_known: bool,
    pub carrier: bool,
    pub last_carrier: Option<u64>,
    pub carrier_since: u64,
    pub snr_ema: Option<f64>,
    cfo_ema: f64,
    afc_hz: f64,
    afc_est: f64,
    afc_phase: f64,
    last_blk_cfo: f64,
    pub level_db: f32,
    /// Samples processed.
    pub n: u64,
}

// ---------------------------------------------------------------- FSK slicer

/// Direct 2-FSK on the discriminator: threshold from tracked peaks, a clock loop, optionally the G3RUH descrambler (x^17 + x^12 + 1).
pub struct FskSlicer {
    step: f32,
    pub descramble: bool,
    inertia: f32,
    inertia_locked: f32,
    pub hi: f32,
    pub lo: f32,
    ph: f32,
    lev: bool,
    prev_lev: bool,
    sr: u32,
}

/// A G3RUH (or plain NRZI) slicer with its HDLC receiver.
pub struct HdlcSlicer {
    pub slicer: FskSlicer,
    pub hdlc: Hdlc,
}

// ---------------------------------------------------------------- audio FSK (U482C)

/// Audio FSK on the FM discriminator: the audio mixed down by the audio carrier, filtered, FM-discriminated again -> Hz.
pub struct AudioFsk {
    fc: f64,
    ph: f64,
    dc: f32,
    dc_block: bool,
    prev: Complex32,
    lp: ComplexFir,
}

/// An FSK path at one baud rate: low-pass, optional audio FSK in front, a plain slicer for the sync word framings and optionally a
/// G3RUH HDLC slicer.
pub struct FskPath {
    pub baud: u32,
    pub audio: Option<AudioFsk>,
    pub lp: RealFir,
    pub plain: FskSlicer,
    /// G3RUH (descrambled) and / or plain NRZI HDLC slicers.
    pub hdlc: Vec<HdlcSlicer>,
}

// ---------------------------------------------------------------- AFSK 1200

const AUDIO_RATE: f64 = 48_000.0;

/// Bell 202 1200 baud: correlate the 48 kHz audio with the mark and space tones over one bit; the stronger (weighted) tone is the level;
/// a clock loop picks the level once per bit; the levels go to the HDLC receiver (NRZI).
pub struct Afsk1200 {
    len: usize,
    gain: f32,
    inertia: f32,
    inertia_locked: f32,
    taps: [Vec<f32>; 4],
    hist: Vec<f32>,
    hpos: usize,
    ph: f32,
    prev_lev: bool,
    snap_bits: u32,
    pub hdlc: Hdlc,
}
