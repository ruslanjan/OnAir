// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Datawell Waverider buoy HF link monitor, the signal path. Port of core/src/datawell/datawell_rx.cpp.
//!
//! Chain: mix by the signal offset, two integrate-and-dump stages to ~16 kHz, a Hann FFT averaged over a few seconds
//! finds the strongest cluster of energy (centre, width of 90 % of its power); its width tells the format. A narrow
//! chain (mix to the centre, FIR and decimate by 4, low pass of 400 Hz) feeds a frequency discriminator: the mean
//! frequency over a symbol is the tone (continuous phase FSK), a loop over 17 sampling phases tracks the symbol clock,
//! the tones adapt to the signal. 2FSK bits go to the HXV decoder; 4FSK bits to the frame finder.

use super::frames::{self, CrcHit, Sync};
use super::hxv::{BlockDone, HxvDecoder};
use crate::common::{FftPlan, clean};
use onair_core::Complex32;
use std::collections::VecDeque;

pub const BAUD: f64 = 81.92;
pub const SHIFT_2FSK: f64 = 129.0;
pub const SPACING_4FSK: f64 = 78.0;

const FFT_N: usize = 2048;
const HOP: usize = 1024;
const HYP: usize = 17;
const HYP_C: usize = 8;
const BITS_KEEP: usize = 24_000;
const WIN_BITS: usize = 8192;
pub const FRAMES_MAX: usize = 40;

type Cd = num_complex::Complex<f64>;

fn lowpass(taps: usize, cutoff: f64) -> Vec<f32> {
    let mut h: Vec<f64> = (0..taps)
        .map(|i| {
            let x = i as f64 - 0.5 * (taps - 1) as f64;
            let s = if x.abs() < 1e-9 {
                2.0 * cutoff
            } else {
                (std::f64::consts::TAU * cutoff * x).sin() / (std::f64::consts::PI * x)
            };
            s * (0.54 - 0.46 * (std::f64::consts::TAU * i as f64 / (taps - 1) as f64).cos())
        })
        .collect();
    let sum: f64 = h.iter().sum();
    for v in &mut h {
        *v /= sum;
    }
    h.into_iter().map(|v| v as f32).collect()
}

#[derive(Debug, Clone)]
struct Fir {
    h: Vec<f32>,
    hist: Vec<Complex32>,
    idx: usize,
}

impl Fir {
    fn new(h: Vec<f32>) -> Fir {
        let n = h.len();
        Fir {
            h,
            hist: vec![Complex32::default(); n],
            idx: 0,
        }
    }
    fn push(&mut self, v: Complex32) {
        self.idx = if self.idx == 0 {
            self.h.len() - 1
        } else {
            self.idx - 1
        };
        self.hist[self.idx] = v;
    }
    fn out(&self) -> Complex32 {
        let (a, b) = self.hist.split_at(self.idx);
        let mut acc = Complex32::default();
        for (h, v) in self.h.iter().zip(b.iter().chain(a.iter())) {
            acc += v * *h;
        }
        acc
    }
}

/// A frame of the 4FSK bit stream cut at the found period.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct DwFrame {
    pub hex: String,
    pub crc_ok: bool,
}

/// Events of one `process` call.
#[derive(Debug, Default)]
pub struct Events {
    pub blocks: Vec<BlockDone>,
    pub frames: Vec<DwFrame>,
}

/// The format guess from the bandwidth.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Format {
    #[default]
    Tone,
    Fsk2,
    Fsk4,
}

impl Format {
    pub fn name(self) -> &'static str {
        match self {
            Format::Tone => "carrier / narrow tone",
            Format::Fsk2 => "2FSK",
            Format::Fsk4 => "4MFSK",
        }
    }
}

pub struct DwRx {
    pub rate: f64,
    pub offset: f64,
    pub forced: Option<Format>,
    r_a: f64,
    r_b: f64,
    mix_ph: Cd,
    mix_rot: Cd,
    mix_n: u32,
    d_a1: usize,
    d_a2: usize,
    c1: usize,
    c2: usize,
    acc1: Cd,
    acc2: Cd,
    pub n_in: u64,
    n_wide: u64,
    power: f64,
    n_power: u64,
    pub level_db: f32,
    // wide detector
    fft: FftPlan,
    win: Vec<f32>,
    fw: Vec<Complex32>,
    fw_pos: usize,
    fw_new: usize,
    psd: Vec<f32>,
    psd_init: bool,
    fbuf: Vec<Complex32>,
    present: u32,
    absent: u32,
    pub found: bool,
    pub fc: f64,
    pub bw90: f64,
    pub peak_db: f64,
    pub snr100: f64,
    pub cls: Format,
    cur_cls: Option<Format>,
    // narrow chain
    n_ph: Cd,
    fc_used: f64,
    f4: Fir,
    flp: Fir,
    dec4: usize,
    z_prev: Complex32,
    cum: Vec<f64>,
    n_b: i64,
    // symbols
    nl: usize,
    baud_nom: f64,
    pub t_sym: f64,
    t_nom: f64,
    sym_end: f64,
    pub sp: f64,
    lev: [f64; 4],
    err: [f64; HYP],
    kcur: usize,
    q: f64,
    pub locked: bool,
    lock_lost_at: i64,
    pub symbols: u64,
    // bits and frames
    pub hxv: HxvDecoder,
    bits: Vec<u8>,
    abs_base: i64,
    next_analysis: f64,
    pub period: usize,
    pub period_z: f64,
    pub sync: Sync,
    origin_mod: i64,
    next_frame: i64,
    pub hit: CrcHit,
    pub frames_ok: u64,
    pub frames_bad: u64,
    pub frames: VecDeque<DwFrame>,
    next_report: u64,
}

mod dw_rx;
mod dw_rx_analyse;
