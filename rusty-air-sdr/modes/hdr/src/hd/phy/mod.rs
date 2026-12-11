// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The acquisition, synchronisation and deinterleaving are adapted from nrsc5 (GPL-3.0, Theori, Clayton Smith and contributors,
// https://github.com/theori-io/nrsc5): src/acquire.c (cyclic prefix correlation, filter taps, AM carrier tracking), src/sync.c (Costas
// loops on the reference subcarriers, integer offset search, block sync, channel estimate, MER, AM training symbols) and src/decode.c
// (interleavers). The soft demapping and the modulators are OnAir's own. Port of `core/src/hdr/hdr_phy.cpp`.

//! HD Radio Layer 1: the OFDM receivers of the FM hybrid (MP1 primary main sidebands: P1 and PIDS; MP2 / MP3 extended partitions: P3),
//! the AM hybrid (MA1: P1, P3 and PIDS) and all-digital AM (MA3) waveforms, and the matching modulators of the test signal. Both work on
//! the band at 744187.5 Hz with the station in the middle (the AM receiver decimates by 16). FM: the RF spectrum is the mirror image of the
//! baseband one (NRSC-5 1011s 14.2.2), so the FM receiver works on the conjugate and the FM modulator outputs the conjugate.

use super::fec::*;
use num_complex::Complex64;
use rusty_air_sdr_core::Complex32;
use rustfft::{Fft, FftPlanner};
use std::f32::consts::PI;
use std::sync::Arc;

type C = Complex32;

/// What the L1 receivers hand up (descrambled bits, one per byte).
pub trait L1Sink {
    fn pids(&mut self, bits80: &[u8]);
    /// channel 0 = P1, 1 = P3 (and 2 = P4); false when the frame header is bad.
    fn transfer(&mut self, bits: &[u8], channel: usize) -> bool;
    /// Block sync found (again): the transfer frames restart.
    fn block_sync(&mut self);
}

#[derive(Debug, Clone, Default)]
pub struct L1Stats {
    /// 0 nothing, 1 coarse timing and frequency, 2 block sync.
    pub state: i32,
    pub cfo_hz: f64,
    pub mer_lower: f32,
    pub mer_upper: f32,
    pub ber: f64,
    /// FM: PSMI, AM: service mode indicator (-1 none).
    pub mode: i32,
    pub bc: i32,
    pub syncs: u64,
    pub p1_frames: u64,
    pub p1_bad: u64,
    pub constel: Vec<C>,
}

const LB_START: usize = FFT_FM / 2 - 546;
const UB_END: usize = FFT_FM / 2 + 546;
const PW: usize = 19;
const MIDDLE_REF: usize = 30;
const FILTER_DELAY: usize = 15;
const PM_PART: usize = 10;

const TAPS_AM: [f32; 32] = [
    -0.000_384_647_3,
    -0.000_216_187_52,
    0.002_677_942,
    -0.000_298_026_5,
    -0.001_262_644_9,
    -0.001_318_252_3,
    -0.012_252_615,
    0.015_980_124,
    0.037_112_728,
    -0.054_513_62,
    -0.058_041_934,
    0.113_206_09,
    0.055_298_302,
    -0.168_780_43,
    -0.022_917_453,
    0.191_782_25,
    -0.022_917_453,
    -0.168_780_43,
    0.055_298_302,
    0.113_206_09,
    -0.058_041_934,
    -0.054_513_62,
    0.037_112_728,
    0.015_980_124,
    -0.012_252_615,
    -0.001_318_252_3,
    -0.001_262_644_9,
    -0.000_298_026_5,
    0.002_677_942,
    -0.000_216_187_52,
    -0.000_384_647_3,
    0.0,
];

/// The compatible base mode of every PSMI (1011s table 6-4).
const COMPAT: [i32; 64] = [
    0, 1, 2, 3, 1, 5, 6, 5, 6, 1, 2, 11, 1, 5, 6, 5, 6, 1, 2, 3, 1, 5, 6, 5, 6, 1, 2, 11, 1, 5, 6,
    5, 6, 1, 2, 3, 1, 5, 6, 5, 6, 1, 2, 11, 1, 5, 6, 5, 6, 1, 2, 3, 1, 5, 6, 5, 6, 1, 2, 11, 1, 5,
    6, 5,
];

pub fn compat(psmi: i32) -> i32 {
    COMPAT[(psmi & 63) as usize]
}

fn window_shape(fft: usize, cp: usize) -> Vec<f32> {
    (0..fft + cp)
        .map(|i| {
            if i < cp {
                (PI / 2.0 * i as f32 / cp as f32).sin()
            } else if i < fft {
                1.0
            } else {
                (PI / 2.0 * (i - fft) as f32 / cp as f32).cos()
            }
        })
        .collect()
}

#[inline]
fn polar(a: f32) -> C {
    C::new(a.cos(), a.sin())
}
#[inline]
fn polar64(a: f64) -> Complex64 {
    Complex64::new(a.cos(), a.sin())
}
#[inline]
fn c32(v: Complex64) -> C {
    C::new(v.re as f32, v.im as f32)
}
#[inline]
fn clamp1(x: f32) -> f32 {
    x.clamp(-1.0, 1.0)
}
#[inline]
fn finite(v: C) -> C {
    if v.re.is_finite() && v.im.is_finite() {
        v
    } else {
        C::new(0.0, 0.0)
    }
}

fn phase_diff(a: f32, b: f32) -> f32 {
    let mut d = a - b;
    if !d.is_finite() {
        return 0.0;
    }
    while d > PI / 2.0 {
        d -= PI;
    }
    while d < -PI / 2.0 {
        d += PI;
    }
    d
}

fn fuzzy_match(needle: &[i8], data: &[u8]) -> Option<usize> {
    let size = data.len();
    (0..size).find(|&n| {
        needle
            .iter()
            .enumerate()
            .all(|(i, &v)| v < 0 || v as u8 == data[(n + i) % size])
    })
}

#[inline]
fn soft64(v: f32, o: &mut [f32]) {
    let a = v.abs();
    o[0] = v;
    o[1] = 2.0 - a;
    o[2] = 1.0 - (a - 2.0).abs();
}
#[inline]
fn soft16(v: f32, o: &mut [f32]) {
    o[0] = v;
    o[1] = 1.0 - v.abs();
}

/// The cyclic prefix correlation shared by the FM and AM acquisition (nrsc5 acquire_process()).
#[derive(Default)]
struct CpSearch {
    y: Vec<C>,
    sums: Vec<C>,
}

impl CpSearch {
    /// The sample offset of the symbol start, the correlation there and a quality figure.
    fn run(
        &mut self,
        inp: &[C],
        fft: usize,
        cp: usize,
        nsym: usize,
        taps: &[C],
        shape: &[f32],
    ) -> (usize, C, f32) {
        let fftcp = fft + cp;
        let total = fftcp * (nsym + 1);
        self.y.clear();
        self.y.resize(total, C::new(0.0, 0.0));
        let mut energy = 0f64;
        for i in 0..total {
            let mut acc = C::new(0.0, 0.0);
            let k0 = i.saturating_sub(31);
            for k in k0..=i {
                acc += taps[i - k] * inp[k];
            }
            self.y[i] = acc;
            energy += acc.norm_sqr() as f64;
        }
        self.sums.clear();
        self.sums.resize(fftcp, C::new(0.0, 0.0));
        for i in 0..fftcp {
            let mut s = C::new(0.0, 0.0);
            for j in 0..nsym {
                s += self.y[i + j * fftcp] * self.y[i + j * fftcp + fft].conj();
            }
            self.sums[i] = s;
        }
        let mut max_mag = -1f32;
        let mut at = 0;
        let mut best = C::new(0.0, 0.0);
        for i in 0..fftcp {
            let mut v = C::new(0.0, 0.0);
            for j in 0..cp {
                v += self.sums[(i + j) % fftcp] * (shape[j] * shape[j + fft]);
            }
            let m = v.norm_sqr();
            if m > max_mag {
                max_mag = m;
                best = v;
                at = (i + fftcp - FILTER_DELAY) % fftcp;
            }
        }
        let q = ((max_mag.max(0.0) as f64).sqrt()
            / (energy / total as f64 * nsym as f64 * cp as f64 + 1e-30)) as f32;
        (at, best, q)
    }
}

// ================================================================ FM receiver

#[derive(Default)]
struct Px {
    dei: PxDeinterleaver,
    buf: Vec<f32>,
    blk: Vec<f32>,
    started: bool,
}

pub struct FmRx {
    inp: Vec<C>,
    side_taps: [Vec<C>; 2],
    idx: usize,
    shape: Vec<f32>,
    cps: CpSearch,
    prev_angle: f32,
    phase: Complex64,
    keep_extra: usize,
    cfo: i32,
    state: i32,
    fft: Arc<dyn Fft<f32>>,
    fft_buf: Vec<C>,
    sb: Vec<C>,
    ph: Vec<f32>,
    c_freq: Vec<f32>,
    c_phase: Vec<f32>,
    sidx: usize,
    psmi: i32,
    bc: usize,
    cfo_wait: i32,
    alpha: f32,
    beta: f32,
    samperr: i32,
    angle: f32,
    err_l: f32,
    err_u: f32,
    mer_cnt: i32,
    mer_l: f32,
    mer_u: f32,
    pm: Vec<f32>,
    started: bool,
    vit: Viterbi,
    soft: Vec<f32>,
    bits: Vec<u8>,
    ber: f64,
    syncs: u64,
    p1_frames: u64,
    p1_bad: u64,
    bad_run: i32,
    last_bc: i32,
    constel: Vec<C>,
    px: [Px; 2],
}

impl Default for FmRx {
    fn default() -> Self {
        Self::new()
    }
}

mod am_rx;
mod am_rx_sync_process;
mod fm_rx;
mod fm_rx_sync_process;
mod fm_tx;

pub use am_rx_sync_process::*;
pub use fm_rx_sync_process::*;
pub use fm_tx::*;
