// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! MIL-STD-188-110B/C Appendix C (STANAG 4539) receiver (port of the receiver of core/src/hfutil/hfu_hdr.cpp, its
//! equaliser path). The 103-symbol block is found by a differential correlation at every sample; the frequency is
//! searched on the channel of its two mini-probes; the rate and interleaver are read from D0 D1 D2. A 16-tap channel
//! estimate from every mini-probe and reinserted preamble (the probes are a periodic Frank sequence, so the estimate
//! is exact over 16 symbols) is interpolated between the probes, and MMSE decision-feedback filters are computed from
//! it every 16 symbols. Then the deinterleaver, the tail-biting Viterbi decoder, the end-of-message pattern and the
//! STANAG 5066 D_PDUs.

use super::coding::*;
use crate::ale3g::common::{Cf, FS, Front, SPS};
use num_complex::Complex64 as Cd;
use rusty_air_sdr_mode_hfutil::serial::{D5066, Parser5066};
use std::collections::VecDeque;
use std::f64::consts::PI;

const BAUD: f64 = 2400.0;
const CIR_N: usize = 16;
const FF_LO: i64 = -8;
const FF_HI: i64 = 12;
const NFF: usize = (FF_HI - FF_LO + 1) as usize;
const MAX_FB: usize = 48;
const EQ_SEG: usize = 16;
/// Superframes kept per lock (a lock longer than this, about 24 hours, starts again).
const SUPERS_MAX: usize = 10_000;

#[derive(Clone, Copy, Default)]
struct ProbeEst {
    /// The centre, in symbols from the lock block.
    c: f64,
    p0: i64,
    h: [Cf; CIR_N],
    ok: bool,
    e: f64,
}

#[derive(Clone, Copy)]
struct SuperInfo {
    bps: u32,
    frames: u32,
    blk: [u8; BLOCK],
}

#[derive(Clone, Debug, Default)]
pub struct HdrStatus {
    /// 0 searching, 2 decoding.
    pub state: u8,
    pub cfo_hz: f64,
    pub snr_db: f64,
    pub bps: u32,
    pub frames: u32,
    pub mode: String,
    pub messages: u64,
    pub superframes: u64,
    pub frames_rx: u64,
    pub blocks: u64,
    pub bytes_out: u64,
    pub eoms: u64,
}

struct Filters {
    w: [Cd; NFF],
    b: [Cd; MAX_FB],
    nfb: usize,
    g: f64,
    l1: i64,
}

pub struct HighRateRx {
    front: Front,
    ybuf: Vec<Cf>,
    y: Vec<Cf>,
    y0: i64,
    ny: i64,
    tk: Vec<usize>,
    te: Vec<Cf>,
    scan: i64,
    lock_scan: i64,
    cand_m: f64,
    cand_t: i64,
    cand_c: Cf,
    state: u8,
    t0: f64,
    sps: f64,
    cfo: f64,
    bps: u32,
    frames: u32,
    bad_probes: u32,
    good_probes: u64,
    h_prev_pos: f64,
    ph_ref: f64,
    ph_pos: f64,
    ph_hist: VecDeque<(f64, f64, f64)>,
    cir_l0: i64,
    prof_c: [f64; 16],
    l0_votes: u32,
    prs: Vec<ProbeEst>,
    frame_k: i64,
    probed_frames: i64,
    sync_before: bool,
    supers: Vec<SuperInfo>,
    in_scale: f32,
    eq_noise: f64,
    soft: Vec<f32>,
    eom_win: u32,
    pending_bits: VecDeque<u8>,
    cur_byte: u8,
    cur_bits: u32,
    parser: Parser5066,
    good_est: i64,
    noise_updates: u32,
    block_bad: u32,
    cv_noise: f64,
    dd_noise: f64,
    pub st: HdrStatus,
    /// Outputs since the last take: events, bytes, D_PDUs, and an end-of-message flag per event.
    pub events: Vec<String>,
    pub bytes: Vec<u8>,
    pub pdus: Vec<D5066>,
    /// A message ended (end-of-message pattern, or the signal was lost after good data).
    pub ended: Vec<&'static str>,
}

impl Default for HighRateRx {
    fn default() -> Self {
        Self::new()
    }
}

fn psk8c(n: i32) -> Cf {
    if n < 0 { Cf::default() } else { psk8(n) }
}

mod high_rate_rx;
mod high_rate_rx_interp_h;
mod high_rate_rx_track_eq;
