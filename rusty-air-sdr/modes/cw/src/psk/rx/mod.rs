// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! PSK31 multi-signal receiver (port of core/src/psk/psk_rx.cpp): every PSK signal of the window at once.
//!
//! The 12 kHz input goes to a 2048-point spectrum every 1024 samples (5.9 Hz bins), held with a fast attack and slow
//! release and smoothed over the signal's width; peaks `threshold` dB over the median get a decoder of their own,
//! one and a half signal widths apart. Each signal: mixed to 0 Hz, a triangular decimation to 1 kHz, the raised-cosine
//! matched filter (two symbols long), the symbol clock from the envelope (the per-phase average, then a Gardner
//! loop), the neighbour-symbol interference taken out, differential detection against an averaged phase reference
//! (BPSK) or the soft K = 5 Viterbi (QPSK), AFC from the residual phase step, a DCD from how clean the phase decisions
//! are (quick, strong signals) or from a slow average (weak signals: the doubled phase step, or for QPSK how well the
//! decoder's best path fits), and the varicode. A new signal first gets the last 1.5 s of the band replayed so its first words are not lost.

use super::varicode::{Sym, VaricodeRx, Viterbi, qpsk_symbol};
use super::{Modulation, baud};
use crate::common::{FftPlan, clean, db, hann, keep_tail};
use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;

pub const BASE: f64 = 12_000.0;
const N: usize = 2048;
const HOP: usize = 1024;
const BIN_HZ: f64 = BASE / N as f64;
const R: usize = 12;
const TRI: usize = 2 * R - 1;
const RATE1: f64 = BASE / R as f64;
const REPLAY_SEC: f64 = 1.5;
const REF_A: f32 = 0.25;
const SQL_A: f32 = 0.4;
const SQL_T: f32 = 0.2;
/// The slow carrier detect: averaged over about 64 symbols, not used on the first symbols of a signal.
const SLOW_A: f32 = 1.0 / 64.0;
const WARM_UP: usize = 64;
/// (opens above, closes below, closes below when `q` is low too). Noise alone reaches 0.18 (BPSK) and 0.27 (QPSK)
/// about once in half an hour; a signal 6 dB over the noise in the baud rate gives about 0.45 and 0.2.
const SLOW_BPSK: (f32, f32, f32) = (0.25, 0.10, 0.20);
const SLOW_QPSK: (f32, f32, f32) = (0.30, 0.12, 0.12);
/// The share of a symbol step that the QPSK decoder's best path fits in white noise.
const FIT_NOISE: f32 = 0.774;
pub const MAX_SIGNALS: usize = 24;
pub const TEXT_MAX: usize = 2000;
const KEPT_MAX: usize = 2 * MAX_SIGNALS;

/// A signal, as reported.
#[derive(Debug, Clone, Default)]
pub struct SignalInfo {
    pub id: u32,
    pub offset_hz: f64,
    pub afc_hz: f64,
    pub snr_db: f32,
    pub quality: f32,
    pub dcd: bool,
    pub live: bool,
    pub chars: u64,
    pub text: String,
    pub calls: Vec<String>,
    pub channel: String,
}

struct Chan {
    id: u32,
    f: f64,
    f0: f64,
    manual: bool,
    rot: (f64, f64),
    step: (f64, f64),
    rot_count: u32,
    tri: [Complex32; 2 * TRI],
    tri_pos: usize,
    phase: usize,
    mf: Vec<Complex32>,
    mf_pos: usize,
    bins: Vec<f32>,
    ph: usize,
    idx: usize,
    since: usize,
    syms: usize,
    yh: Vec<Complex32>,
    yh_pos: usize,
    last_sym: Complex32,
    sym1: Complex32,
    sym2: Complex32,
    last_sym2: Complex32,
    pw: f32,
    gacc: f32,
    prev_y: Option<Complex32>,
    reference: Complex32,
    prev_sign: i32,
    q: f32,
    err_var: f32,
    err_shown: f32,
    err_hist: [f32; 32],
    err_pos: usize,
    dcd: bool,
    fast_pw: f32,
    dcd_pw: f32,
    vit: Viterbi,
    /// The slow carrier detect (see `symbol`), and for QPSK the mean size of a symbol step that it is measured against.
    slow: f32,
    step_pw: f32,
    /// The slow detector holds the DCD open.
    held: bool,
    vrx: VaricodeRx,
    text: String,
    line: String,
    calls: Vec<String>,
    channel: String,
    last_active: f64,
    last_peak: f64,
    chars: u64,
    bad: u64,
}

impl Chan {
    fn set_freq(&mut self, hz: f64) {
        self.f = hz;
        let w = -2.0 * PI * hz / BASE;
        self.step = (w.cos(), w.sin());
    }
    fn snr_db(&self) -> f32 {
        (10.0 * (1.0 / self.err_shown.max(1e-4)).log10()).clamp(-5.0, 40.0)
    }
}

/// What the receiver produced.
#[derive(Debug, Default)]
pub struct Events {
    pub text: Vec<(String, String)>,
    /// Finished lines: (channel, offset Hz, snr, line).
    pub lines: Vec<(String, f64, f32, String)>,
}

pub struct PskSkimmer {
    mode: Modulation,
    sps: usize,
    h: Vec<f32>,
    lo_bin: isize,
    thr_db: f32,
    focus_req: Option<f64>,
    focus_id: Option<u32>,
    fft: FftPlan,
    win: Vec<f32>,
    fft_in: Vec<Complex32>,
    fbuf: Vec<Complex32>,
    held: Vec<f32>,
    sm: Vec<f32>,
    floor_lin: f32,
    frames: u32,
    tri_w: [f32; TRI],
    chans: Vec<Chan>,
    kept: Vec<SignalInfo>,
    next_id: u32,
    n_base: u64,
    hist: Vec<Complex32>,
    hist_pos: usize,
}

mod psk_skimmer;
mod psk_skimmer_symbol;
