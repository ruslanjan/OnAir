// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Analog TV sound (port of `atv_front.cpp` AtvSound and `atv_sound2.cpp`):
//! the FM (or AM) sound carrier, A2 / Zweikanalton (ITU-R BS.707) and
//! NICAM-728 (ETSI EN 300 163), receivers and transmitters.
use crate::util::Iir1;
use onair_core::Complex32;
use onair_dsp::{AudioResampler, FirDecimator, Mixer};
use std::f64::consts::PI;

/// Mixer and first decimation to about 1.25 MHz.
#[derive(Clone, Debug)]
pub struct Downconv {
    mix: Mixer,
    dec: FirDecimator<Complex32>,
    tmp: Vec<Complex32>,
    pub out_rate: f64,
    carrier: f64,
    fs: f64,
}

impl Downconv {
    pub fn new(fs: f64, carrier: f64, passband: f32) -> Downconv {
        let d = ((fs / 1.25e6).round() as usize).max(1);
        Downconv {
            mix: Mixer::new(fs, -carrier),
            dec: FirDecimator::new(d, passband),
            tmp: Vec::new(),
            out_rate: fs / d as f64,
            carrier,
            fs,
        }
    }
    pub fn set_carrier(&mut self, hz: f64) {
        if (hz - self.carrier).abs() > 0.01 {
            self.carrier = hz;
            self.mix = Mixer::new(self.fs, -hz);
        }
    }
    pub fn reset(&mut self) {
        self.dec.reset();
    }
    pub fn process(&mut self, x: &[Complex32], out: &mut Vec<Complex32>) {
        self.tmp.clear();
        self.mix.process(x, &mut self.tmp);
        self.dec.process(&self.tmp, out);
    }
}

/// One sound carrier: FM discriminator (or AM envelope), de-emphasis, 48 kHz.
#[derive(Clone, Debug)]
pub struct FmChain {
    dc: Downconv,
    dec2: FirDecimator<Complex32>,
    pub fs2: f64,
    prev: Complex32,
    deem: Iir1,
    tau: f64,
    dev: f64,
    am: bool,
    am_depth: f32,
    am_mean: f32,
    rs: AudioResampler,
    a: Vec<Complex32>,
    b: Vec<Complex32>,
    aud: Vec<f32>,
    /// The discriminator at fs2 (full deviation = 1), for the A2 pilot.
    pub disc: Vec<f32>,
    pub level: f64,
    level_n: usize,
    pub level_db: f32,
    /// Peak deviation seen in the last block (kHz).
    pub peak_khz: f32,
}

// ------------------------------------------------------------------ A2

pub const A2_CARRIER2_HZ: f64 = 242_187.5;
pub const A2_PILOT_HZ: f64 = 54_687.5;
pub const A2_STEREO_HZ: f64 = 117.5;
pub const A2_DUAL_HZ: f64 = 274.1;

fn goertzel(x: &[f32], f: f64, fs: f64) -> f64 {
    let w = 2.0 * PI * f / fs;
    let c = 2.0 * w.cos();
    let (mut s1, mut s2) = (0.0f64, 0.0f64);
    for &v in x {
        let s0 = v as f64 + c * s1 - s2;
        s2 = s1;
        s1 = s0;
    }
    (s1 * s1 + s2 * s2 - c * s1 * s2).max(0.0).sqrt()
}

/// Envelope of the discriminator at one frequency, block means at about 5 kHz.
#[derive(Clone, Debug)]
struct Branch {
    ph: f64,
    w: f64,
    dec: usize,
    cnt: usize,
    sr: f64,
    si: f64,
    prev: (f64, f64),
}

impl Branch {
    fn new(f: f64, fs: f64) -> Branch {
        Branch {
            ph: 0.0,
            w: -2.0 * PI * f / fs,
            dec: ((fs / 5000.0).round() as usize).max(1),
            cnt: 0,
            sr: 0.0,
            si: 0.0,
            prev: (0.0, 0.0),
        }
    }
    fn run(&mut self, d: &[f32], out: &mut Vec<f32>) {
        out.clear();
        for &v in d {
            let (s, c) = self.ph.sin_cos();
            self.sr += v as f64 * c;
            self.si += v as f64 * s;
            self.ph += self.w;
            if self.ph < -2.0 * PI {
                self.ph += 2.0 * PI;
            }
            self.cnt += 1;
            if self.cnt >= self.dec {
                let (r1, i1) = (self.sr / self.dec as f64, self.si / self.dec as f64);
                self.sr = 0.0;
                self.si = 0.0;
                self.cnt = 0;
                let (r2, i2) = (0.5 * (r1 + self.prev.0), 0.5 * (i1 + self.prev.1));
                self.prev = (r1, i1);
                out.push(r2.hypot(i2) as f32);
            }
        }
    }
}

/// A2 receiver: the second carrier and its pilot; combines with the first carrier's audio.
#[derive(Clone, Debug)]
pub struct A2Rx {
    pub c2: FmChain,
    pil: Branch,
    noi: Branch,
    env_p: Vec<f32>,
    env_n: Vec<f32>,
    win: Vec<f32>,
    win_dc: f64,
    noi_dc: f64,
    win_n: usize,
    win_len: usize,
    fsr: f64,
    cand: i32,
    cand_run: u32,
    /// -1 not known, 0 mono, 1 stereo, 2 dual
    pub mode: i32,
    pub carrier2: bool,
    pub pilot_db: f32,
    a2: Vec<f32>,
}

/// A2 transmitter: the second carrier (R or sound B, and the pilot).
#[derive(Clone, Debug)]
pub struct A2Tx {
    rate: f64,
    /// 0 mono, 1 stereo, 2 dual
    pub mode: u8,
    tone_l: f64,
    tone_r: f64,
    amp: f64,
    pre_us: f64,
    pub level2: f64,
    ph2: f64,
    n: u64,
}

impl A2Tx {
    pub fn new(rate: f64, mode: u8, level2: f64) -> A2Tx {
        A2Tx {
            rate,
            mode,
            tone_l: 1000.0,
            tone_r: 1500.0,
            amp: 0.25,
            pre_us: 50.0,
            level2,
            ph2: 0.0,
            n: 0,
        }
    }
    fn gain(&self, f: f64) -> f64 {
        let w = 2.0 * PI * f * self.pre_us * 1e-6;
        (1.0 + w * w).sqrt()
    }
    /// The first carrier's audio (fraction of full deviation) at time t.
    pub fn first_audio(&self, t: f64) -> f64 {
        let sl = self.amp * self.gain(self.tone_l) * (2.0 * PI * self.tone_l * t).sin();
        let sr = self.amp * self.gain(self.tone_r) * (2.0 * PI * self.tone_r * t).sin();
        if self.mode == 1 { 0.5 * (sl + sr) } else { sl }
    }
    /// Adds the second carrier; `carrier1` from the centre of the output.
    pub fn add(&mut self, out: &mut [Complex32], carrier1: f64) {
        let w2 = 2.0 * PI * (carrier1 + A2_CARRIER2_HZ) / self.rate;
        let dk = 2.0 * PI * 50e3 / self.rate;
        let gr = self.gain(self.tone_r);
        let fm = match self.mode {
            1 => A2_STEREO_HZ,
            2 => A2_DUAL_HZ,
            _ => 0.0,
        };
        for o in out.iter_mut() {
            let t = self.n as f64 / self.rate;
            let sr = self.amp * gr * (2.0 * PI * self.tone_r * t).sin();
            let m2 = if self.mode == 0 { 0.0 } else { sr };
            let pa = if self.mode == 0 {
                1.0
            } else {
                1.0 + 0.5 * (2.0 * PI * fm * t).sin()
            };
            let pil = 0.05 * pa * (2.0 * PI * A2_PILOT_HZ * t).sin();
            self.ph2 = (self.ph2 + w2 + dk * (m2 + pil)) % (2.0 * PI);
            let (s, c) = self.ph2.sin_cos();
            *o += Complex32::new((self.level2 * c) as f32, (self.level2 * s) as f32);
            self.n += 1;
        }
    }
}

// ------------------------------------------------------------------ NICAM

pub const NICAM_RATE: f64 = 364_000.0;
pub const NICAM_SPACING_MHZ: f64 = 5.85;
pub const NICAM_SPACING_I_MHZ: f64 = 6.552;
const FAW: [u8; 8] = [0, 1, 0, 0, 1, 1, 1, 0];

/// The energy dispersal sequence (x^9 + x^4 + 1, ones at the start).
pub fn nicam_prbs() -> [u8; 720] {
    let mut h = [0u8; 729];
    for v in h.iter_mut().take(9) {
        *v = 1;
    }
    let mut out = [0u8; 720];
    for n in 0..720 {
        h[n + 9] = h[n + 4] ^ h[n];
        out[n] = h[n + 9];
    }
    out
}

fn interleaved(t: usize) -> usize {
    t / 16 + 44 * (t % 16)
}

fn shift_from_sf(r: u8) -> u32 {
    match r & 7 {
        7 => 4,
        6 => 3,
        5 => 2,
        3 => 1,
        _ => 0,
    }
}

fn shift_for_peak(p: i32) -> u32 {
    match p {
        _ if p < 512 => 0,
        _ if p < 1024 => 1,
        _ if p < 2048 => 2,
        _ if p < 4096 => 3,
        _ => 4,
    }
}

fn sf_for_peak(p: i32) -> u8 {
    match shift_for_peak(p) {
        4 => 7,
        3 => 6,
        2 => 5,
        1 => 3,
        _ => {
            if p >= 256 {
                4
            } else if p >= 64 {
                2
            } else {
                1
            }
        }
    }
}

fn parity6(x: u32) -> u8 {
    (((x >> 4) ^ (x >> 5) ^ (x >> 6) ^ (x >> 7) ^ (x >> 8) ^ (x >> 9)) & 1) as u8
}

/// ITU-T J.17 at 32 kHz, 0 dB at 2 kHz (pre-emphasis and its inverse).
#[derive(Clone, Copy, Debug, Default)]
pub struct J17 {
    x1: f64,
    y1: f64,
}

fn j17_coeffs() -> (f64, f64, f64, f64, f64) {
    let c = 2.0 * 32000.0 / 3000.0;
    let r = 75f64.sqrt();
    let (n0, n1, d0, d1) = (r + c, r - c, 1.0 + c, 1.0 - c);
    let w = 2.0 * PI * 2000.0 / 32000.0;
    let z1 = num_complex::Complex64::from_polar(1.0, -w);
    let g = ((z1 * d1 + d0) / (z1 * n1 + n0)).norm();
    (n0, n1, d0, d1, g)
}

impl J17 {
    pub fn de(&mut self, x: f32) -> f32 {
        let (n0, n1, d0, d1, g) = j17_coeffs();
        let y = (n0 * x as f64 + n1 * self.x1 - d1 * self.y1) / d0;
        let y = if y.is_finite() { y } else { 0.0 };
        self.x1 = x as f64;
        self.y1 = y;
        (y * g) as f32
    }
    pub fn pre(&mut self, x: f32) -> f32 {
        let (n0, n1, d0, d1, g) = j17_coeffs();
        let y = (d0 * x as f64 + d1 * self.x1 - n1 * self.y1) / n0;
        self.x1 = x as f64;
        self.y1 = y;
        (y / g) as f32
    }
}

/// Root raised cosine at t symbols, roll-off b.
pub fn rrc(t: f64, b: f64) -> f64 {
    if t.abs() < 1e-9 {
        return 1.0 - b + 4.0 * b / PI;
    }
    if b > 0.0 && ((4.0 * b * t).abs() - 1.0).abs() < 1e-9 {
        return b / 2f64.sqrt()
            * ((1.0 + 2.0 / PI) * (PI / (4.0 * b)).sin()
                + (1.0 - 2.0 / PI) * (PI / (4.0 * b)).cos());
    }
    ((PI * t * (1.0 - b)).sin() + 4.0 * b * t * (PI * t * (1.0 + b)).cos())
        / (PI * t * (1.0 - (4.0 * b * t) * (4.0 * b * t)))
}

#[derive(Clone, Debug, Default)]
pub struct NicamStatus {
    pub locked: bool,
    /// -1 unknown, 0 stereo, 1 dual mono, 2 mono + data, 3 data
    pub mode: i32,
    pub frames: u64,
    pub parity_bad: u64,
    pub samples: u64,
    pub error_rate: f32,
}

/// NICAM-728 receiver.
#[derive(Clone, Debug)]
pub struct NicamRx {
    dc: Downconv,
    sps: f64,
    mf: Vec<f32>,
    wide: bool,
    hist: Vec<Complex32>,
    m: Vec<Complex32>,
    a: Vec<Complex32>,
    pos: f64,
    s_prev: Complex32,
    have_prev: bool,
    freq: f64,
    amp: f64,
    theta: f64,
    prbs: [u8; 720],
    bits: Vec<u8>,
    head: usize,
    locked: bool,
    misses: u32,
    frame_no: u32,
    last_c0: i32,
    c0_run: u32,
    mode3_run: u32,
    bad_lock: bool,
    abs_bits: u64,
    lock_phase: u64,
    rejected: Vec<u64>,
    em: [J17; 2],
    last: [i16; 2],
    rs: [AudioResampler; 2],
    a32: [Vec<f32>; 2],
    pub st: NicamStatus,
}

/// NICAM-728 transmitter (test signals): L 1 kHz, R 1.5 kHz (stereo) or two mono channels.
#[derive(Clone, Debug)]
pub struct NicamTx {
    rate: f64,
    /// 0 stereo, 1 dual mono
    pub mode: u8,
    beta: f64,
    level: f32,
    prbs: [u8; 720],
    syms: std::collections::VecDeque<Complex32>,
    sym0: i64,
    quarter: u8,
    frame_no: u64,
    sample: [u64; 2],
    em: [J17; 2],
    t: f64,
    tab: Vec<f32>,
    car: f64,
}

const NTAB: usize = 64;

/// The 1 kHz tone of the analogue sound carrier, with a short break every 1.5 s.
pub fn programme_tone(t: f64, continuous: bool) -> f64 {
    let gap = if continuous {
        false
    } else {
        (t / 1.5).fract() * 1.5 >= 1.3
    };
    if gap {
        0.0
    } else {
        (2.0 * PI * 1000.0 * t).sin()
    }
}

mod a2_rx;
mod nicam_rx;
mod nicam_tx;

#[cfg(test)]
mod tests;
