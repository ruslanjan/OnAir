// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! NOAA APT (port of core/src/wxsat/wxsat_apt.cpp and the APT parts of wxsat_rx.cpp / wxsat_gen.cpp):
//! FM discriminator, the 2400 Hz AM subcarrier down to 4160 words a second, sync A found by correlation,
//! 2080 words a line, the noise-adaptive line filter (on by default), the picture line by line.

use crate::util::{FirDec, Picture, Rng, finite};
use rusty_air_sdr_core::{
    Complex32, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
};
use std::f64::consts::PI;

mod apt_decoder;
mod receiver_impl;

pub use receiver_impl::*;

pub const ID: ModeId = ModeId("noaa_apt");
pub const RATE: f64 = 128_000.0;
const LINE: usize = 2080;
const SYNC: usize = 39;
const SEARCH: usize = LINE + SYNC;
const DEV: f64 = 17_000.0;
const MAX_LINES: usize = 1500;

const SYNC_PAT: [u8; SYNC] = [
    0, 0, 0, 0, 0, 0, 1, 1, 0, 0, 1, 1, 0, 0, 1, 1, 0, 0, 1, 1, 0, 0, 1, 1, 0, 0, 1, 1, 0, 0, 1, 1,
    0, 0, 0, 0, 0, 0, 0,
];

/// APT below the FM discriminator: real audio in, 2080-word lines out.
pub struct AptDecoder {
    dphase: f64,
    phase: f64,
    take: f64,
    ratio: f64,
    ring: Vec<Complex32>,
    rpos: usize,
    box_sum: Complex32,
    env: Vec<f32>,
    sync_t: [f32; SYNC],
    last_env: f32,
    pub lock: bool,
    misses: u32,
    line_idx: usize,
    consumed: i64,
    expect: i64,
    pub lines: u64,
    low: f32,
    high: f32,
    pub level: f32,
    pub noise_filter: bool,
    noise_var: f64,
    noise_rob: f64,
}

pub struct AptReceiver {
    rate: f64,
    fir: FirDec,
    audio_rate: f64,
    prev: Complex32,
    rot: Complex32,
    step: Complex32,
    mean: f32,
    cfo: f64,
    buf: Vec<f32>,
    dec: AptDecoder,
    pic: Picture,
    lines_tmp: Vec<(usize, Vec<u8>)>,
    n_in: u64,
    next_pub: u64,
    offset: f64,
}

pub struct AptGen {
    rate: f64,
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub drift_hz_s: f64,
    pub clock_ppm: f64,
    pub lines: usize,
    amp: f64,
    sigma: f32,
    audio_phase: f64,
    audio_t: f64,
    fm_phase: f64,
    freq: f64,
    rng: Rng,
}

#[cfg(test)]
mod tests;
