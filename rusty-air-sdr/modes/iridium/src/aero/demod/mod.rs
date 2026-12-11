// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Inmarsat Aero P channel demodulation, one carrier near 0 Hz (port of aero_demod.cpp and aero_front.h).
//!   600 / 1200 bit/s: MSK seen as offset QPSK with half-sine pulses; the bits are the changes between successive arm decisions.
//!   10500 bit/s: offset QPSK, root raised cosine with roll-off 1; the Q arm leads, bits alternate Q, I.
//! The squared signal has two lines at 2 df +- Rb/2: they give the carrier offset (and confirm the rate) before the loops start.

use super::phy::{FrameDecoder, FrameFormat, UW, frame_format};
use crate::util::{FftF, lowpass, rrc};
use rusty_air_sdr_core::Complex32 as C;
use std::f64::consts::PI;

mod demod_impl;
mod framer;
mod modulator;

use framer::*;

#[derive(Clone, Debug, Default)]
pub struct FrameEvent {
    pub bit_rate: u32,
    pub header: u16,
    pub bytes: Vec<u8>,
    pub sus_ok: usize,
    pub sus_bad: usize,
    /// bit errors in the unique word, -1 when the frame was taken on timing alone
    pub uw_errors: i32,
    pub channel_ber: f32,
    pub ebn0_db: f32,
    /// carrier relative to the demodulator's input centre
    pub freq_hz: f64,
    pub bit_index: u64,
}

/// FIR on complex samples with a doubled delay line.
#[derive(Clone, Default)]
struct Fir {
    h: Vec<f32>,
    line: Vec<C>,
    pos: usize,
}

// ======================= framer =======================
const HIST: usize = 16384;

#[derive(Clone, Copy, PartialEq, Debug)]
enum FState {
    Search,
    Collect,
    Expect,
}

/// Soft channel bits -> frames: unique-word search, a flywheel from frame to frame, header, decoding.
pub struct Framer {
    fmt: FrameFormat,
    dec: FrameDecoder,
    hist: Vec<f32>,
    idx: u64,
    hard: u64,
    st: FState,
    frame_start: u64,
    next_uw_end: u64,
    from_search: bool,
    inv: [bool; 2],
    last_uw_err: i32,
    misses: u32,
    bad_frames: u32,
    dcd: i32,
    pub frames: u64,
    pub uw_misses: u64,
    pub uw_bit_errors: u64,
    pub false_syncs: u64,
    coded: Vec<f32>,
}

// ======================= demodulator =======================
const ACQ_MIN_BLOCKS: u32 = 4;
const ACQ_MAX_BLOCKS: u32 = 32;
const MF_RING: usize = 32;

pub struct Demod {
    rate: u32,
    msk: bool,
    fs_in: f64,
    fs_d: f64,
    search_hz: f64,
    decim: usize,
    dfir: Fir,
    dec_phase: usize,
    mf: Fir,
    mix_hz: f64,
    mix_phase: f64,
    mix_moved: bool,
    acq_n: usize,
    acq_fill: usize,
    acq_done: u32,
    acq_buf: Vec<C>,
    acq_pow: Vec<f32>,
    fft: FftF,
    acq: bool,
    pub every_block: bool,
    acq_metric: f32,
    bits_since_acq: u64,
    mf_ring: [C; MF_RING],
    mf_idx: i64,
    t_next: f64,
    step: f64,
    t_rate: f64,
    theta: f64,
    omega: f64,
    pend_omega: f64,
    pend_bits: i32,
    pipe_bits: i32,
    r1: C,
    r2: C,
    prev_v: f32,
    k: u64,
    amp: f64,
    mu: f64,
    m2: f64,
    total_bits: u64,
    pub framer: Framer,
}

// ======================= front end =======================
/// Mixer + 4-stage CIC decimator in wrapping integers, input scaled by 2^20.
#[derive(Clone)]
pub struct Front {
    fs_in: f64,
    freq: f64,
    d: u32,
    cnt: u32,
    osc: (f32, f32),
    rot: (f32, f32),
    gain: f64,
    ii: [i64; 4],
    iq: [i64; 4],
    ci: [i64; 4],
    cq: [i64; 4],
}

// ======================= modulator =======================
/// Channel bits -> complex baseband at fs (unit power, carrier at 0 Hz); the bit clock may run off nominal by `ppm`.
pub struct Modulator {
    msk: bool,
    du: f64,
    u: f64,
    sym: std::collections::VecDeque<i8>,
    base: u64,
    last_a: i8,
    rrc_tab: Vec<f32>,
}

#[cfg(test)]
mod tests;
