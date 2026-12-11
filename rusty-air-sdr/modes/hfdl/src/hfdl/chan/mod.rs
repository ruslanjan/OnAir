// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! One HFDL channel (C++ `hfdl_rx.cpp`): mixed to 0 Hz, a third-order CIC to 28.8 kHz, a 3.4 kHz low-pass to
//! 7200 Hz (4 samples a symbol), the root raised cosine matched filter (roll-off 0.35). Then the preamble search over
//! A1 + A2 with nine trial frequency offsets in 8-symbol chunks, the fine frequency (+-250 Hz) and timing, the rate from
//! M1, and the burst decoded three ways until the PDU's check sequences come out right: a decision feedback equaliser
//! (12 + 12 feed-forward taps half a symbol apart, 6 feedback taps, normalised LMS), a gain and phase tracker alone, and
//! known symbols only (gain from the probes, interpolated, with a timing drift fit) for weak signals.

use super::layers::*;
use num_complex::{Complex32 as C, Complex64};
use rusty_air_sdr_dsp::fir::lowpass_taps;
use rusty_air_sdr_hfdl::phy;
use std::f64::consts::PI;
use std::sync::LazyLock;

mod chan_impl;
mod equalise;

pub use chan_impl::*;
use equalise::*;

/// Input rate of a channel: 32 samples a symbol.
pub const IN_RATE: f64 = 230_400.0;
const FS: f64 = 7200.0;
const SPS: usize = 4;
const CIC_D: usize = 8;
const FIR_DEC: usize = 4;
const SEARCH_SYMS: usize = 2 * A_LEN;
const CHUNK: usize = 8;
const MAX_CFO: f64 = 250.0;
const COARSE_HYP: i32 = 4;
const COARSE_STEP: f64 = 100.0;
const COARSE_THR: f64 = 0.50;
const COARSE_THR_NEAR_DC: f64 = 0.52;
const NEAR_DC_HZ: f64 = 2500.0;
const KL: usize = 12;
const NB: usize = 6;
const KEEP: i64 = 40_000;

/// What a channel found in one burst.
pub struct Burst {
    pub m1: usize,
    /// The decoded octets (the rate's payload), and whether the PDU's checks came out right.
    pub pdu: Vec<u8>,
    pub ok: bool,
    /// Signal seconds of the first prekey symbol.
    pub t_start: f64,
    pub snr_db: f32,
    pub level_db: f32,
    pub cfo_hz: f64,
}

/// Counters a channel keeps.
#[derive(Clone, Debug, Default)]
pub struct ChanInfo {
    pub bursts: u64,
    pub good: u64,
    pub bad: u64,
    pub level_db: f32,
    pub snr_db: f32,
    pub cfo_hz: f32,
    pub noise_db: f32,
    pub last_heard: f64,
    pub last_bps: i32,
}

static MF: LazyLock<Vec<f32>> = LazyLock::new(|| {
    let n = 6 * SPS as i32;
    let mut v: Vec<f32> = (-n..=n)
        .map(|i| rrc(i as f64 / SPS as f64, RRC_ALPHA) as f32)
        .collect();
    let s: f32 = v.iter().sum();
    v.iter_mut().for_each(|x| *x /= s);
    v
});
static LP: LazyLock<Vec<f32>> = LazyLock::new(|| {
    let r = IN_RATE / CIC_D as f64;
    lowpass_taps((4400.0 / r) as f32, (2000.0 / r) as f32)
});
static COARSE: LazyLock<Vec<[C; SEARCH_SYMS]>> = LazyLock::new(|| {
    let pre = preamble(0);
    (-COARSE_HYP..=COARSE_HYP)
        .map(|h| {
            let mut v = [C::default(); SEARCH_SYMS];
            for q in 0..SEARCH_SYMS {
                let a = -2.0 * PI * h as f64 * COARSE_STEP * q as f64 / BAUD;
                v[q] = C::from_polar(pre[q] as f32, a as f32);
            }
            v
        })
        .collect()
});

pub struct Chan {
    pub dial: f64,
    pub off_hz: f64,
    pub gs_id: i32,
    ph: Complex64,
    rot: Complex64,
    ph_n: u32,
    i: [Complex64; 3],
    c: [Complex64; 3],
    dcnt: usize,
    fh: Vec<C>,
    fpos: usize,
    mcnt: usize,
    mh: Vec<C>,
    mpos: usize,
    x: Vec<C>,
    xa: Vec<f32>,
    x_base: i64,
    search_at: i64,
    wait_until: i64,
    noise_pow: f64,
    blk_pow: f64,
    blk_n: usize,
    pub info: ChanInfo,
}
