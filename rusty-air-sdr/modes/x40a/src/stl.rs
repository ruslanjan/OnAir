// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! STL link: analogue studio-to-transmitter links (port of `core/src/x40/x40_stl.cpp` and `stl_cfg.h`). The link is FM
//! carrying either the whole stereo composite (mono sum, 19 kHz pilot, 38 kHz stereo difference, RDS 57 kHz, SCA 67 / 92 kHz)
//! or plain mono programme audio. The C++ mode used the broadcast FmReceiver; this crate cannot reach the Rust one (it lives in
//! rusty-air-sdr-modes), so it has its own: channel filter, discriminator, pilot PLL, stereo matrix, de-emphasis and 48 kHz stereo
//! audio, with Welch readings of the multiplex (pilot, RDS and SCA presence, audio SNR). On top of it the mode says what it
//! hears: composite stereo, mono, or a wide signal that is not FM (a digital link: named and measured, not decoded). The
//! channel filter follows the signal (Carson on the measured peak deviation and content, or the occupied width, plus a
//! margin) and is centred on the occupied region. Receive only.

use crate::common::*;
use rusty_air_sdr_core::{AudioBlock, Generator, ModeId, Param, ParamKind, Receiver, Result};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("stl");
pub const RATE: f64 = 1_000_000.0;

const FFT: usize = 1024;
const REPORT_SEC: f64 = 0.5;
const DIGITAL_RATIO_DB: f32 = 6.0;
const START_WIDTH: f64 = 400_000.0;
const MIN_WIDTH: f64 = 300_000.0;
const MPX_TARGET: f64 = 500_000.0;
const AUDIO_RATE: f64 = 48_000.0;
const MAX_AUDIO: usize = 2 * 48_000;
const MPX_HOLD: usize = 300_000;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Heard {
    None,
    Stereo,
    Mono,
    Digital,
    Other,
}

/// The pilot PLL: locks θ to the phase of a pilot P·sin(θ).
#[derive(Default)]
struct Pll {
    th: f64,
    w0: f64,
    w: f64,
    i1: f64,
    i2: f64,
    q1: f64,
    q2: f64,
    a: f64,
}

impl Pll {
    fn configure(&mut self, rate: f64) {
        self.w0 = 2.0 * PI * 19000.0 / rate;
        self.a = 1.0 - (-2.0 * PI * 150.0 / rate).exp();
        self.reset();
    }
    fn reset(&mut self) {
        self.th = 0.0;
        self.w = self.w0;
        self.i1 = 0.0;
        self.i2 = 0.0;
        self.q1 = 0.0;
        self.q2 = 0.0;
    }
    fn step(&mut self, x: f64) -> f64 {
        let (s, c) = self.th.sin_cos();
        self.i1 += self.a * (x * c - self.i1);
        self.i2 += self.a * (self.i1 - self.i2);
        self.q1 += self.a * (x * s - self.q1);
        self.q2 += self.a * (self.q1 - self.q2);
        let e = self.i2.atan2(self.q2.abs().max(1e-9));
        self.w = (self.w + 4e-9 * e).clamp(self.w0 * 0.995, self.w0 * 1.005);
        self.th += self.w + 1e-4 * e;
        if self.th > PI {
            self.th -= 2.0 * PI;
        }
        (2.0 * self.th).sin()
    }
}

pub struct StlLink {
    fs: f64,
    // settings
    dev_ref: f64,
    auto_width: bool,
    manual_width: f64,
    deemph_us: f64,
    mode: u8,
    // channel
    chan: Decimator,
    width_now: f64,
    mpx_rate: f64,
    shift: f64,
    osc: (f64, f64),
    rot: (f64, f64),
    prev: C32,
    // composite
    pll: Pll,
    stereo_on: bool,
    aud: Decimator,
    de_m: f64,
    de_s: f64,
    de_a: f64,
    res_pos: f64,
    res_prev: (f32, f32),
    audio: Vec<f32>,
    mpx: Vec<f32>,
    wl: RealWelch,
    wl_n: usize,
    run_mean: f32,
    top3: [f32; 3],
    block_n: usize,
    peak_hz: f32,
    lvl_acc: f64,
    lvl_n: u64,
    // sound meters
    sum_sq: f64,
    sum_n: u64,
    peak_l: f32,
    peak_r: f32,
    rms_db: f32,
    peak_db: f32,
    // spectrum of the capture
    win: Vec<f32>,
    psd: Vec<f64>,
    blk: Vec<C32>,
    n_seg: usize,
    skip: u64,
    samples: u64,
    // readings
    carrier: bool,
    dev_khz: f32,
    cfo_hz: f64,
    snr_db: f32,
    pilot_khz: f32,
    pilot_on: bool,
    rds_khz: f32,
    rds_on: bool,
    sca67_db: f32,
    sca92_db: f32,
    sca67: bool,
    sca92: bool,
    level_db: f32,
    ratio_db: f32,
    flat_db: f32,
    width_khz: f32,
    occ_khz: f32,
    centroid: f64,
    spectral_ok: bool,
    has_region: bool,
    auto_w: f64,
    dev_hold: f64,
    shrink_n: u32,
    settled: bool,
    kind: Heard,
    pending: Heard,
    pend_n: u32,
    have_meas: bool,
    first: bool,
}

impl Default for StlLink {
    fn default() -> Self {
        StlLink {
            fs: 0.0,
            dev_ref: 60_000.0,
            auto_width: true,
            manual_width: 300_000.0,
            deemph_us: 75.0,
            mode: 0,
            chan: Decimator::default(),
            width_now: 0.0,
            mpx_rate: 0.0,
            shift: 0.0,
            osc: (1.0, 0.0),
            rot: (1.0, 0.0),
            prev: C32::new(1.0, 0.0),
            pll: Pll::default(),
            stereo_on: false,
            aud: Decimator::default(),
            de_m: 0.0,
            de_s: 0.0,
            de_a: 1.0,
            res_pos: 0.0,
            res_prev: (0.0, 0.0),
            audio: Vec::new(),
            mpx: Vec::new(),
            wl: RealWelch::default(),
            wl_n: 4096,
            run_mean: 0.0,
            top3: [0.0; 3],
            block_n: 0,
            peak_hz: 0.0,
            lvl_acc: 0.0,
            lvl_n: 0,
            sum_sq: 0.0,
            sum_n: 0,
            peak_l: 0.0,
            peak_r: 0.0,
            rms_db: -120.0,
            peak_db: -120.0,
            win: Vec::new(),
            psd: vec![0.0; FFT],
            blk: Vec::with_capacity(FFT),
            n_seg: 0,
            skip: 0,
            samples: 0,
            carrier: false,
            dev_khz: 0.0,
            cfo_hz: 0.0,
            snr_db: 0.0,
            pilot_khz: 0.0,
            pilot_on: false,
            rds_khz: 0.0,
            rds_on: false,
            sca67_db: -99.0,
            sca92_db: -99.0,
            sca67: false,
            sca92: false,
            level_db: -120.0,
            ratio_db: 0.0,
            flat_db: 0.0,
            width_khz: 0.0,
            occ_khz: 0.0,
            centroid: 0.0,
            spectral_ok: false,
            has_region: false,
            auto_w: START_WIDTH,
            dev_hold: 0.0,
            shrink_n: 0,
            settled: false,
            kind: Heard::None,
            pending: Heard::None,
            pend_n: 0,
            have_meas: false,
            first: true,
        }
    }
}

mod decoder;
mod generator;
mod link;
pub use decoder::*;
pub use generator::*;

#[cfg(test)]
mod tests;
