// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! MT63 receiver (port of core/src/mt63/mt63_rx.cpp) on 8 kHz complex audio (USB, dial at 0 Hz).
//!
//! A 2048-point spectrum finds a flat block of the width of one of the three modes. The synchroniser takes the last
//! 16 symbols through the modem's own front end (the block mixed to 0 Hz, down to 2 x the bandwidth), cuts 512-sample
//! frames with the pulse as window and looks for the symbol timing and the comb of 64 carriers for which the phase
//! steps of consecutive symbols are real (differential BPSK). The frequency error comes from the residual rotation;
//! three comb positions run side by side until the Walsh-Hadamard decoder gives clean codewords on one. Both
//! interleaves are decoded all the time; the cleaner one is shown. Timing and frequency loops follow the signal.

use super::proto::{self, CARR_SEP, CARRIERS, Deinterleaver, FFT, SYM_SEP};
use crate::common::FftPlan;
use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;

pub const FS: f64 = 8000.0;
const N: usize = 2048;
const HOP: usize = 1024;
const BIN_HZ: f64 = FS / N as f64;
const LO_HZ: f64 = 100.0;
const HI_HZ: f64 = 3900.0;
const LO_BIN: usize = (LO_HZ / BIN_HZ) as usize + 1;
const HI_BIN: usize = (HI_HZ / BIN_HZ) as usize;
const RING: usize = 1 << 16;
const SYNC_SYMS: usize = 16;
const TIMING_PHASES: usize = 8;
const BIN_SEARCH: i64 = 12;
const BNOM: i64 = FFT as i64 - 128;
const EL: i64 = 24;
const CHAR_CONF: f32 = 5.0;
const LOCK_CONF: f32 = 6.5;
const DROP_CONF: f32 = 3.8;

fn kaiser_lowpass(n: usize, fc: f64, beta: f64) -> Vec<f32> {
    fn i0(x: f64) -> f64 {
        let mut s = 1.0;
        let mut t = 1.0;
        for k in 1..40 {
            t *= (x / (2.0 * k as f64)).powi(2);
            s += t;
        }
        s
    }
    let m = (n - 1) as f64 / 2.0;
    let i0b = i0(beta);
    let mut h: Vec<f64> = (0..n)
        .map(|i| {
            let x = i as f64 - m;
            let sinc = if x == 0.0 {
                2.0 * fc
            } else {
                (2.0 * PI * fc * x).sin() / (PI * x)
            };
            let r = x / m;
            sinc * i0(beta * (1.0 - r * r).max(0.0).sqrt()) / i0b
        })
        .collect();
    let sum: f64 = h.iter().sum();
    h.iter_mut().for_each(|v| *v /= sum);
    h.into_iter().map(|v| v as f32).collect()
}

/// Complex samples through a real low-pass and down by an integer.
#[derive(Clone, Default)]
struct Decim {
    dec: usize,
    n: usize,
    pos: usize,
    phase: usize,
    taps: Vec<f32>,
    hist: Vec<Complex32>,
}

impl Decim {
    fn new(d: usize, cutoff: f64, ntaps: usize) -> Decim {
        Decim {
            dec: d,
            n: ntaps,
            pos: 0,
            phase: 0,
            taps: kaiser_lowpass(ntaps, cutoff, 6.0),
            hist: vec![Complex32::default(); 2 * ntaps],
        }
    }
    fn push(&mut self, x: Complex32) -> Option<Complex32> {
        self.hist[self.pos] = x;
        self.hist[self.pos + self.n] = x;
        self.pos += 1;
        if self.pos >= self.n {
            self.pos = 0;
        }
        self.phase += 1;
        if self.phase < self.dec {
            return None;
        }
        self.phase = 0;
        let w = &self.hist[self.pos..self.pos + self.n];
        Some(w.iter().zip(&self.taps).map(|(a, b)| *a * *b).sum())
    }
}

#[derive(Clone)]
struct Comb {
    b0: i64,
    prev: [[Complex32; CARRIERS]; 3],
    rot: [Complex32; CARRIERS],
    ds: Deinterleaver,
    dl: Deinterleaver,
    qs: f32,
    ql: f32,
}

impl Comb {
    fn new(b: i64) -> Comb {
        let b0 = b.rem_euclid(FFT as i64);
        let mut rot = [Complex32::default(); CARRIERS];
        for (i, r) in rot.iter_mut().enumerate() {
            let k = (b0 as usize + CARR_SEP * i) & (FFT - 1);
            *r = Complex32::from_polar(
                1.0,
                (-2.0 * PI * k as f64 * SYM_SEP as f64 / FFT as f64) as f32,
            );
        }
        Comb {
            b0,
            prev: [[Complex32::default(); CARRIERS]; 3],
            rot,
            ds: Deinterleaver::new(false),
            dl: Deinterleaver::new(true),
            qs: 0.0,
            ql: 0.0,
        }
    }
    fn bin(&self, i: usize) -> usize {
        (self.b0 as usize + CARR_SEP * i) & (FFT - 1)
    }
}

#[derive(Clone, Copy, Default)]
struct Cand {
    bw: u32,
    fc: f64,
    contrast: f64,
}

#[derive(Clone, Copy, Default)]
struct Sync {
    ok: bool,
    b: i64,
    tau: i64,
    q: f64,
    delta: f64,
}

pub struct Mt63Rx {
    pub bw_req: u32,
    /// 0 automatic, 1 short, 2 long
    pub intl_req: u8,
    ring: Vec<Complex32>,
    n8: i64,
    fft_in: Vec<Complex32>,
    fft: FftPlan,
    fft512: FftPlan,
    win: Vec<f32>,
    win512: Vec<f32>,
    avg_p: Vec<f32>,
    since_search: u32,
    cooldown: f64,
    pub locked: bool,
    pub verified: bool,
    pub bw: u32,
    dec: usize,
    pub sel_intl: u8,
    sym_since_lock: u32,
    low_count: u32,
    pub fc_mix: f64,
    fc_lock: f64,
    theta: f64,
    t_sym: f64,
    dec8: Decim,
    yr: Vec<Complex32>,
    yr_base: i64,
    next_start: i64,
    combs: Vec<Comb>,
    tau_acc: f32,
    pub snr: f32,
    pub quality: f32,
    last_s: (u8, f32),
    last_l: (u8, f32),
    pub syncs: u32,
    pub bad: u64,
    /// characters decoded
    pub chars: Vec<u8>,
    /// what happened (lock, loss)
    pub events: Vec<String>,
}

impl Default for Mt63Rx {
    fn default() -> Self {
        Self::new()
    }
}

mod mt63_rx;
mod mt63_rx_process;
