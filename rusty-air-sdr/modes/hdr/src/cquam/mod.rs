// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! AM stereo, C-QUAM (Motorola). Port of `core/src/cquam/` (receiver and test signal).
//!
//! The channel arrives at 48 kHz centred on the carrier. C-QUAM sends z = (1 + L + R) + j (L - R) on the carrier, with the envelope
//! stretched by 1 / cos(phi) so that a mono envelope detector still hears L + R. A phase-locked loop on the carrier (frequency first from
//! the mean phase step, then a loop of 30 Hz that narrows to 4 Hz) brings the carrier to the real axis: the real part divided by the
//! carrier amplitude is 1 + L + R, the imaginary part is L - R. The 25 Hz pilot (5 % in the quadrature part) is found by a Goertzel
//! analysis of the quadrature channel at 1 kHz (every half second over a Hann window of one second): two hits switch to stereo, three
//! misses back to mono. Without a pilot the output is mono (L = R). The audio has a 50 Hz high-pass and a squelch on the carrier-to-noise
//! ratio. The older Kahn-Hazeltine, Harris and Magnavox systems are not decoded.

use crate::util::{Noise, clean, kaiser_lowpass, push_audio};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::Arc;

pub const ID: ModeId = ModeId("cquam");
pub const RATE: f64 = 48_000.0;
const FS: f64 = RATE;
const NOISE_N: usize = 512;
const NOISE_AVG: usize = 8;
const MEDIAN_TO_MEAN: f64 = 0.959;
const PILOT_DECIM: usize = 48;
const PILOT_WIN: usize = 1000;
const PILOT_HOP: usize = 500;
const WIDE_LOOP_HZ: f64 = 30.0;
const NARROW_LOOP_HZ: f64 = 4.0;
const PILOT_RATIO_DB: f64 = 12.0;
const PILOT_MIN_AMP: f64 = 0.01;
const SQUELCH_ON_DB: f64 = 4.0;
const SQUELCH_OFF_DB: f64 = 2.5;
/// The Q channel spectrum: 0 .. 60 Hz in 1 Hz steps.
pub const PILOT_BINS: usize = 61;
/// Test signal: carrier amplitude and pilot depth.
pub const SYNTH_AMP: f64 = 0.3;
pub const PILOT_DEPTH: f64 = 0.05;

#[derive(Debug, Clone, Copy, Default)]
struct Hp {
    b0: f64,
    b1: f64,
    b2: f64,
    a1: f64,
    a2: f64,
    z1: f64,
    z2: f64,
}

impl Hp {
    /// Second order Butterworth high-pass.
    fn new(fc: f64, fs: f64) -> Self {
        let w = (PI * fc / fs).tan();
        let k = 2f64.sqrt();
        let n = 1.0 / (1.0 + k * w + w * w);
        Hp {
            b0: n,
            b1: -2.0 * n,
            b2: n,
            a1: 2.0 * (w * w - 1.0) * n,
            a2: (1.0 - k * w + w * w) * n,
            z1: 0.0,
            z2: 0.0,
        }
    }
    fn push(&mut self, x: f32) -> f32 {
        let x = x as f64;
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        y as f32
    }
}

/// What the receiver shows (the C++ CquamTelemetry).
#[derive(Debug, Clone, Default)]
pub struct CquamTelemetry {
    /// 0 no carrier, 1 carrier locked (mono), 2 stereo.
    pub state: i32,
    pub cfo_hz: f64,
    pub snr_db: f32,
    pub level_db: f32,
    pub blocks_ok: u64,
    pub blocks_bad: u64,
    pub stereo: bool,
    pub pilot_seen: bool,
    pub pilot_db: f32,
    pub pilot_pct: f32,
    pub lock_quality: f32,
    pub left_db: f32,
    pub right_db: f32,
    pub width_db: f32,
    pub mod_pct: f32,
    pub noise_db: f32,
    pub q_spec_db: Vec<f32>,
}

pub fn summary(t: &CquamTelemetry) -> String {
    match t.state {
        0 => "AM stereo: no carrier yet".into(),
        1 => format!(
            "AM mono, carrier {:+.1} Hz, C/N {:.0} dB{}",
            t.cfo_hz,
            t.snr_db,
            if t.pilot_seen { "" } else { ", no 25 Hz pilot" }
        ),
        _ => format!(
            "C-QUAM stereo, carrier {:+.1} Hz, C/N {:.0} dB, pilot {:.1}%",
            t.cfo_hz, t.snr_db, t.pilot_pct
        ),
    }
}

pub struct CquamReceiver {
    // settings
    stereo_mode: i32,
    width: f64,
    sq_on: bool,
    // channel filter
    taps: Vec<f32>,
    hist: Vec<Complex32>,
    hpos: usize,
    fir_width: f64,
    // noise
    fft: Arc<dyn Fft<f32>>,
    win: Vec<f32>,
    wsum2: f64,
    fbuf: Vec<Complex32>,
    acc: Vec<f64>,
    acc_n: usize,
    noise_psd: f64,
    // carrier loop
    theta: f64,
    omega: f64,
    kp: f64,
    ki: f64,
    loop_hz: f64,
    prev_z: Complex32,
    coh_re: f64,
    coh_im: f64,
    coh_pow: f64,
    coh_n: usize,
    pr: f64,
    pm: f64,
    ps: f64,
    car_a: f64,
    env_a: f64,
    good_sec: f64,
    bad_sec: f64,
    locked: bool,
    // audio
    hp_l: Hp,
    hp_r: Hp,
    g_stereo: f64,
    g_squelch: f64,
    sq_open: bool,
    sq_hang: f64,
    l_pow: f64,
    r_pow: f64,
    lr_n: usize,
    q_pow: f64,
    m_pow: f64,
    mod_peak: f32,
    mod_n: usize,
    mod_out: f32,
    pcm: Vec<f32>,
    // pilot
    pd_acc: usize,
    pd_sum: f64,
    p1k: Vec<f32>,
    p1k_fill: usize,
    hop_cnt: usize,
    hann: Vec<f64>,
    hann_sum: f64,
    pilot_seen: bool,
    stereo_now: bool,
    hits: u32,
    misses: u32,
    pilot_ratio_db: f64,
    pilot_amp: f64,
    q_spec: [f32; PILOT_BINS],
    ok_blocks: u64,
    bad_blocks: u64,
    // telemetry
    pub_count: usize,
    lvl_dbfs: f64,
    snr_db: f64,
    noise_db: f64,
    left_db: f32,
    right_db: f32,
    cos_phi: f64,
    tel: CquamTelemetry,
    last_state: i32,
    decodes: u64,
}

impl Default for CquamReceiver {
    fn default() -> Self {
        Self::new()
    }
}

mod receiver;
mod receiver_publish;

pub use receiver_publish::*;
