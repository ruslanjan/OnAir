// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Meteor scatter detector parts: a third-order CIC decimator to about 12 kHz, the spectrogram (2048-point Hann FFT,
//! hop 256) with the beacon line follower, per-bin background and echo tracker, the counts per UTC hour and day, the
//! annual showers and the CSV. Port of core/src/mscatter/mscatter_dsp.cpp (written from the general idea of
//! forward-scatter meteor detection; no code from other meteor detectors).

use crate::util::{Fft32, civil};
use rusty_air_sdr_core::Complex32;
use std::collections::BTreeMap;
use std::f64::consts::PI;

pub const FFT: usize = 2048;
pub const HOP: usize = 256;
pub const WORK_RATE: f64 = 12000.0;
pub const GUARD_BINS: i64 = 3;
pub const ECHO_SPAN_HZ: f64 = 500.0;
pub const WF_COLS: usize = 86;
pub const WF_ROWS: usize = 60;
pub const PROFILE: usize = 32;
pub const WARM_S: f64 = 5.0;

pub fn clamp_fft(n: usize) -> usize {
    let mut best = 1024usize;
    for c in [1024usize, 2048, 4096, 8192] {
        if c.abs_diff(n) < best.abs_diff(n) {
            best = c;
        }
    }
    best
}
pub fn hop_for(n: usize) -> usize {
    (n / 8).max(16)
}
pub fn clamp_bandwidth_hz(hz: f64) -> f64 {
    if hz.is_finite() {
        hz.clamp(3000.0, 48000.0)
    } else {
        WORK_RATE
    }
}
pub fn wf_half_bins(n: usize) -> i64 {
    ((85.0 * n as f64 / FFT as f64).round() as i64).max(8)
}
pub fn wf_bins_per_column(n: usize) -> f64 {
    2.0 * n as f64 / FFT as f64
}
pub fn guard_bins(n: usize) -> i64 {
    ((3.0 * n as f64 / FFT as f64).round() as i64).max(1)
}
pub fn decimation(input_rate: f64, target: f64) -> usize {
    let d = (input_rate / target.max(1.0)).round();
    if d.is_finite() {
        (d as usize).clamp(1, 100_000)
    } else {
        1
    }
}

/// Output noise variance / input noise variance of the Front.
pub fn cic_noise_gain(d: usize) -> f64 {
    if d <= 1 {
        return 1.0;
    }
    let mut h = vec![1.0 / d as f64];
    let bx = vec![1.0 / d as f64; d];
    for _ in 0..2 {
        let mut o = vec![0.0; h.len() + bx.len() - 1];
        for i in 0..h.len() {
            for j in 0..bx.len() {
                o[i + j] += h[i] * bx[j];
            }
        }
        h = o;
    }
    let e: f64 = h.iter().map(|v| v * v).sum();
    let s: f64 = h.iter().sum();
    e / (s * s)
}

/// Third-order CIC decimator (moving sums), the capture down to the work rate.
#[derive(Clone, Debug)]
pub struct Front {
    d: usize,
    idx: usize,
    cnt: usize,
    rate: f64,
    scale: f64,
    b: [Vec<(f64, f64)>; 3],
    s: [(f64, f64); 3],
}

impl Front {
    pub fn new(input_rate: f64, target: f64) -> Front {
        let d = decimation(input_rate, target);
        Front {
            d,
            idx: 0,
            cnt: 0,
            rate: input_rate,
            scale: 1.0 / (d as f64).powi(3),
            b: [
                vec![(0.0, 0.0); d],
                vec![(0.0, 0.0); d],
                vec![(0.0, 0.0); d],
            ],
            s: [(0.0, 0.0); 3],
        }
    }
    pub fn decim(&self) -> usize {
        self.d
    }
    pub fn work_rate(&self) -> f64 {
        self.rate / self.d as f64
    }
    pub fn process(&mut self, x: &[Complex32], out: &mut Vec<Complex32>) {
        if self.d <= 1 {
            out.extend_from_slice(x);
            return;
        }
        for v in x {
            let (mut re, mut im) = (v.re as f64, v.im as f64);
            for st in 0..3 {
                let old = self.b[st][self.idx];
                self.s[st].0 += re - old.0;
                self.s[st].1 += im - old.1;
                self.b[st][self.idx] = (re, im);
                re = self.s[st].0;
                im = self.s[st].1;
            }
            self.idx += 1;
            if self.idx >= self.d {
                self.idx = 0;
            }
            self.cnt += 1;
            if self.cnt >= self.d {
                self.cnt = 0;
                out.push(Complex32::new(
                    (re * self.scale) as f32,
                    (im * self.scale) as f32,
                ));
            }
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct RawPing {
    pub start_s: f64,
    pub dur_s: f64,
    pub peak_snr_db: f64,
    pub doppler_hz: f64,
    pub drift_hz_per_s: f64,
    /// 0 underdense, 1 overdense.
    pub kind: i32,
    pub profile: Vec<f32>,
}

fn db10(v: f64) -> f64 {
    if v > 1e-30 { 10.0 * v.log10() } else { -300.0 }
}

/// Peak offset of three power values, in bins.
fn parab(a: f64, b: f64, c: f64) -> f64 {
    let (la, lb, lc) = (a.max(1e-30).ln(), b.max(1e-30).ln(), c.max(1e-30).ln());
    let den = la - 2.0 * lb + lc;
    if den >= -1e-9 {
        return 0.0;
    }
    (0.5 * (la - lc) / den).clamp(-0.5, 0.5)
}

/// The spectrogram, the beacon line, the per-bin background and the echo tracker.
pub struct Detector {
    rate: f64,
    bin_hz: f64,
    thr: f64,
    sumw: f64,
    n: usize,
    hop: usize,
    guard: i64,
    fft: Fft32,
    win: Vec<f32>,
    buf: Vec<Complex32>,
    fill: u64,
    frames: u64,
    p: Vec<f32>,
    s: Vec<f32>,
    b: Vec<f32>,
    w: Vec<Complex32>,
    kb: i64,
    cand_count: i32,
    beacon_lost: i32,
    beacon_hz: f64,
    beacon_snr: f64,
    beacon_dbfs: f64,
    noise_dbfs: f64,
    noise_mean: f64,
    active: bool,
    pend: i32,
    pend_bin: i64,
    track_bin: i64,
    silent: i32,
    start_frame: u64,
    last_above: u64,
    active_db: f64,
    lv: Vec<f32>,
    dop: Vec<f32>,
    fr: Vec<u64>,
    bb_prev: bool,
    rejected: u64,
    done: Vec<RawPing>,
    wf: Vec<u8>,
    row: Vec<u8>,
    row_frames: i64,
    wf_rows: usize,
    spec_out: Vec<f32>,
}

mod detector;
mod detector_finish_ping;

pub use detector_finish_ping::*;
