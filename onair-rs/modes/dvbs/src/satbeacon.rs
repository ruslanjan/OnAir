// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The "TV sat beacon decoder" mode: the narrow carrier of a geostationary satellite (a Ku or Ka band beacon through
//! an LNB), found anywhere in the capture and followed in frequency and level (C/N0, offset, drift), the other narrow
//! lines listed; a phase-modulated beacon is demodulated: the telemetry subcarrier is found, the BPSK chips recovered at
//! the measured chip rate, bi-phase or NRZ told apart, frames found by their IRIG 106 / CCSDS sync word and cut at the
//! length learned from the repetition. Frames whose checksum (last byte = sum of the others) holds are decoded.
//! Port of `core/src/satbeacon` (see the README for what is left out).

use crate::receiver::level_db;
use crate::signal::Noise;
use onair_core::{
    Complex32, Decode, Error, Generator, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use rustfft::{Fft, FftPlanner};
use std::collections::VecDeque;
use std::f64::consts::{PI, TAU};
use std::sync::Arc;

pub const SATBEACON: ModeId = ModeId("satbeacon");
pub const RATE: f64 = 2e6;
const LF_N: usize = 65536;
const LF_AVG: usize = 30;
const PM_N: usize = 8192;
const MAX_LINES: usize = 6;
const MAX_FRAME_BITS: usize = 65536;

/// The sync words looked for.
pub const SYNC_WORDS: [(&str, u32, u32); 4] = [
    ("FAF320 (IRIG 106)", 24, 0xFAF320),
    ("FE6B2840 (IRIG 106)", 32, 0xFE6B2840),
    ("EB90 (IRIG 106)", 16, 0xEB90),
    ("1ACFFC1D (CCSDS)", 32, 0x1ACFFC1D),
];

/// A narrow line of the spectrum.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Line {
    /// Offset from the centre.
    pub hz: f64,
    /// Amplitude of a tone of this level, dBFS.
    pub level_db: f64,
    pub cn0_dbhz: f64,
}

fn hann(n: usize) -> Vec<f32> {
    (0..n)
        .map(|i| (0.5 - 0.5 * (TAU * i as f64 / n as f64).cos()) as f32)
        .collect()
}

/// Averaged spectrum of the capture and the narrow lines in it.
struct LineFinder {
    fs: f64,
    fft: Arc<dyn Fft<f32>>,
    win: Vec<f32>,
    buf: Vec<Complex32>,
    psd: Vec<f64>,
    n_avg: usize,
    lines: Vec<Line>,
    n0: f64,
}

trait SincOrOne {
    fn sinc_or_one(self) -> f64;
}
impl SincOrOne for f64 {
    /// sin(x)/x of a Hann window's main lobe at x = pi d: (sin(pi d)/(pi d)) / (1 - d^2).
    fn sinc_or_one(self) -> f64 {
        let x = self;
        let d = x / PI;
        if d.abs() < 1e-6 {
            1.0
        } else {
            (x.sin() / x) / (1.0 - d * d)
        }
    }
}

fn lowpass(n: usize, fc: f64) -> Vec<f32> {
    let m = (n - 1) as f64 / 2.0;
    let mut h: Vec<f64> = (0..n)
        .map(|i| {
            let t = i as f64 - m;
            let s = if t == 0.0 {
                2.0 * fc
            } else {
                (TAU * fc * t).sin() / (PI * t)
            };
            s * (0.54 - 0.46 * (TAU * i as f64 / (n - 1) as f64).cos())
        })
        .collect();
    let sum: f64 = h.iter().sum();
    h.iter_mut().for_each(|v| *v /= sum);
    h.into_iter().map(|v| v as f32).collect()
}

/// The strongest bin of a power spectrum between two frequencies (Hz), with its power over the median.
fn peak_between(p: &[f64], fs: f64, lo: f64, hi: f64) -> Option<(f64, f64)> {
    let n = p.len();
    let bin = fs / n as f64;
    let (a, b) = ((lo / bin) as usize, ((hi / bin) as usize).min(n / 2 - 2));
    if a + 2 >= b {
        return None;
    }
    let mut s: Vec<f64> = p[a..b].to_vec();
    s.sort_by(|x, y| x.total_cmp(y));
    let med = s[s.len() / 2].max(1e-30);
    let k = (a..b).max_by(|&i, &j| p[i].total_cmp(&p[j]))?;
    let (l, c, r) = (p[k - 1], p[k], p[k + 1]);
    let d = 0.5 * (l - r) / (l - 2.0 * c + r).min(-1e-30);
    let d = if d.is_finite() {
        d.clamp(-0.5, 0.5)
    } else {
        0.0
    };
    Some(((k as f64 + d) * bin, c / med))
}

/// One frame cut from the bits.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BeaconFrame {
    pub bytes: Vec<u8>,
    /// The last byte is the sum of the others.
    pub checksum_ok: bool,
    pub sync: &'static str,
}

/// Bits in, frames out: sync words, the frame length from the repetition, the frames.
#[derive(Default)]
struct Framer {
    bits: VecDeque<u8>,
    base: u64,
    reg: u64,
    syncs: VecDeque<(u64, usize, bool)>,
    frame_bits: usize,
    sync_idx: Option<usize>,
    inverted: bool,
    next_start: Option<u64>,
    frames: Vec<BeaconFrame>,
}

/// The receiver chain.
pub struct Beacon {
    fs: f64,
    lf: LineFinder,
    dec: usize,
    wrate: f64,
    taps: Vec<f32>,
    hist: Vec<Complex32>,
    phase_cnt: usize,
    // carrier
    pick_hz: Option<f64>,
    carrier: Option<f64>,
    nco: f64,
    nco_step: f64,
    pll_ph: f64,
    pll_w: f64,
    kp: f64,
    ki: f64,
    avg: Complex32,
    avg_abs: f32,
    nwork: u64,
    freq_hist: VecDeque<(f64, f64)>,
    pub lines: Vec<Line>,
    pub n0: f64,
    // PM and subcarrier
    pm_buf: Vec<f32>,
    pm_acc: Vec<f64>,
    pm_count: usize,
    pm_fft: Arc<dyn Fft<f32>>,
    pm_win: Vec<f32>,
    pub sub_hz: Option<f64>,
    sub_ph: f64,
    sub_w: f64,
    sub_taps: Vec<f32>,
    sub_hist: Vec<Complex32>,
    costas_ph: f64,
    costas_w: f64,
    // chip clock
    chip_buf: Vec<f32>,
    chip_buf2: Vec<f32>,
    chip_rate0: f64,
    lp_buf: VecDeque<f32>,
    lp_sum: f64,
    chip_acc2: Vec<f64>,
    diff_hist: VecDeque<f32>,
    chip_acc: Vec<f64>,
    chip_count: usize,
    pub chip_rate: Option<f64>,
    clk: f64,
    prev_s: f32,
    acc: f64,
    acc_n: u32,
    chips: VecDeque<f32>,
    chip_n: u64,
    pair_score: [f64; 2],
    pub biphase: Option<bool>,
    pair_phase: usize,
    framer: Framer,
    out: Vec<BeaconFrame>,
    pub frames_ok: u64,
    pub frames_bad: u64,
    pub counter_byte: Option<usize>,
    last_frame: Option<Vec<u8>>,
    ctr_votes: Vec<u32>,
}

// ------------------------------------------------------------------ the engine mode
pub struct SatBeaconReceiver {
    b: Beacon,
    level: f32,
    centre: Hz,
    announced: Option<f64>,
    decodes: u64,
    since_table: f64,
    carrier_khz: f64,
    recent: VecDeque<BeaconFrame>,
}

impl Default for SatBeaconReceiver {
    fn default() -> Self {
        Self::new()
    }
}

fn hex(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02X}")).collect()
}

// ------------------------------------------------------------------ test signal
/// Settings of the test signal (the C++ defaults).
#[derive(Clone, Copy, Debug)]
pub struct BeaconGenConfig {
    pub rate: f64,
    /// Carrier over the noise in 1 kHz, dB (>= 99: no noise).
    pub snr_db: f64,
    pub carrier_hz: f64,
    pub drift_hz_per_sec: f64,
    pub amp: f64,
    pub telemetry: bool,
    pub reference: bool,
    pub ref_offset_hz: f64,
    pub ref_db: f64,
    pub subcarrier_hz: f64,
    pub bit_rate: f64,
    pub biphase: bool,
    pub clock_ppm: f64,
    pub pm_index: f64,
    pub seed: u32,
}

impl Default for BeaconGenConfig {
    fn default() -> Self {
        BeaconGenConfig {
            rate: RATE,
            snr_db: 30.0,
            carrier_hz: 236_100.0,
            drift_hz_per_sec: -0.4,
            amp: 0.25,
            telemetry: true,
            reference: true,
            ref_offset_hz: 545_642.0,
            ref_db: -8.0,
            subcarrier_hz: 48_000.0,
            bit_rate: 4800.0,
            biphase: true,
            clock_ppm: 7.0,
            pm_index: 1.2,
            seed: 1,
        }
    }
}

fn mix64(mut x: u64) -> u64 {
    x = x.wrapping_add(0x9E3779B97F4A7C15);
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58476D1CE4E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D049BB133111EB);
    x ^ (x >> 31)
}

pub const GEN_FRAME_BYTES: usize = 256;

/// Frame `n` of the test signal: FAF320, FE, a counter 0..31, fixed words, idle fill, commutated and changing words, a
/// clock (byte 15), a copy of the counter (byte 122) and the sum of the others in the last byte.
pub fn frame_bytes(seed: u32, n: u32) -> Vec<u8> {
    let mut b = vec![0u8; GEN_FRAME_BYTES];
    b[..4].copy_from_slice(&[0xFA, 0xF3, 0x20, 0xFE]);
    b[4] = (n % 32) as u8;
    b[7] = 0x1E;
    b[8] = 0xA3;
    b[9] = 0x2B;
    for i in 10..GEN_FRAME_BYTES - 1 {
        let col = mix64(((seed as u64) << 32) ^ i as u64);
        let val = mix64(((seed as u64) << 48) ^ ((n as u64) << 12) ^ i as u64);
        let pv = mix64(((seed as u64) << 48) ^ (((n % 32) as u64) << 12) ^ i as u64 ^ 0x5555);
        b[i] = match col & 15 {
            0..=5 => [0x00, 0x00, 0xFF, 0x60][((col >> 8) & 3) as usize],
            6..=7 => 0xFB,
            8..=11 => pv as u8,
            _ => val as u8,
        };
    }
    b[15] = (17 + n as u64 * 128 / 300) as u8;
    b[122] = (n % 32) as u8;
    let s = b[..GEN_FRAME_BYTES - 1]
        .iter()
        .fold(0u8, |a, &x| a.wrapping_add(x));
    b[GEN_FRAME_BYTES - 1] = s;
    b
}

pub struct BeaconGen {
    c: BeaconGenConfig,
    noise: Noise,
    sigma2: f32,
    ph1: f64,
    ph2: f64,
    phs: f64,
    n: i64,
    frame_no: u32,
    frame: Vec<u8>,
}

impl BeaconGen {
    pub fn new(c: BeaconGenConfig) -> Self {
        let sigma2 = if c.snr_db < 99.0 {
            (c.amp * c.amp * c.rate / (1000.0 * 10f64.powf(c.snr_db / 10.0))) as f32
        } else {
            0.0
        };
        BeaconGen {
            c,
            noise: Noise::new(c.seed as u64 + 77),
            sigma2,
            ph1: 0.0,
            ph2: 0.0,
            phs: 0.0,
            n: 0,
            frame_no: u32::MAX,
            frame: Vec::new(),
        }
    }

    fn bit_at(&mut self, k: i64) -> i32 {
        let k = k.max(0);
        let per = (GEN_FRAME_BYTES * 8) as i64;
        let f = (k / per) as u32;
        if f != self.frame_no {
            self.frame_no = f;
            self.frame = frame_bytes(self.c.seed, f);
        }
        let j = (k % per) as usize;
        ((self.frame[j >> 3] >> (7 - (j & 7))) & 1) as i32
    }

    fn chip_at(&mut self, k: i64) -> f64 {
        if !self.c.biphase {
            return if self.bit_at(k) == 1 { 1.0 } else { -1.0 };
        }
        let b = self.bit_at(k >> 1) == 1;
        let first = k & 1 == 0;
        if b == first { 1.0 } else { -1.0 }
    }

    fn data(&mut self, t: f64) -> f64 {
        let rc = self.c.bit_rate
            * if self.c.biphase { 2.0 } else { 1.0 }
            * (1.0 + self.c.clock_ppm * 1e-6);
        let u = t * rc;
        let k = u.floor() as i64;
        let fr = u - k as f64;
        let w = |x: f64| 0.5 - 0.5 * (PI * x).cos();
        let cur = self.chip_at(k);
        if fr < 0.1 {
            let prev = self.chip_at(k - 1);
            prev + (cur - prev) * w((fr + 0.1) / 0.2)
        } else if fr > 0.9 {
            let next = self.chip_at(k + 1);
            cur + (next - cur) * w((fr - 0.9) / 0.2)
        } else {
            cur
        }
    }
}

impl Generator for BeaconGen {
    fn mode(&self) -> ModeId {
        SATBEACON
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let r = self.c.rate;
        let a2 = self.c.amp * 10f64.powf(self.c.ref_db / 20.0);
        for o in out.iter_mut() {
            let t = self.n as f64 / r;
            self.n += 1;
            let fc = self.c.carrier_hz + self.c.drift_hz_per_sec * t;
            self.ph1 = (self.ph1 + TAU * fc / r) % TAU;
            let mut pm = 0.0;
            if self.c.telemetry {
                self.phs = (self.phs + TAU * self.c.subcarrier_hz / r) % TAU;
                pm = self.c.pm_index * self.data(t) * self.phs.sin();
            }
            let (mut re, mut im) = (
                self.c.amp * (self.ph1 + pm).cos(),
                self.c.amp * (self.ph1 + pm).sin(),
            );
            if self.c.reference {
                self.ph2 = (self.ph2 + TAU * (fc + self.c.ref_offset_hz) / r) % TAU;
                re += a2 * self.ph2.cos();
                im += a2 * self.ph2.sin();
            }
            let mut v = Complex32::new(re as f32, im as f32);
            if self.sigma2 > 0.0 {
                v += self.noise.complex(self.sigma2);
            }
            *o = v;
        }
    }
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(BeaconGen::new(BeaconGenConfig::default()))
}

mod chip;
mod framer;
mod new;

#[cfg(test)]
mod tests;
