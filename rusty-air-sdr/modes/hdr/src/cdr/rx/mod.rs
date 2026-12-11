// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CDR receiver: GY/T 268.1-2013 physical layer and GY/T 268.2-2013 multiplex. Port of `core/src/cdr/cdr_rx.cpp`.
//!
//! Chain (input at 816 ksps): beacon search with a lag-Nb autocorrelation in two bands (inside +-100 kHz for the all-digital modes,
//! 100 .. 250 kHz for the modes beside an analogue FM programme, whose carrier would swamp a full-band correlation); the spectrum mode
//! and the whole carrier offset from the sync signal's sequence in the frequency domain, the beacon timing from its phase slope; per
//! sub-frame: beacon tracking (timing, carrier), OFDM symbols, scattered pilots interpolated in time and frequency, the system
//! information (Viterbi, CRC-6); per logical frame (after undoing the sub-frame allocation): the service description channel
//! (de-interleaving, Viterbi, descrambling, control multiplex frame) and the service data (de-interleaving of 5.7, LDPC, descrambling,
//! service multiplex frame). The audio units are DRA+, a codec that is not decoded: they are counted. In the hybrid spectrum modes the
//! analogue FM programme in the middle gives the sound.

use super::ldpc::{N as LDPC_N, ldpc, rate_text};
use super::mux::*;
use super::phy::*;
use crate::util::{clean, push_audio};
use num_complex::Complex64 as Cd;
use rusty_air_sdr_core::{
    Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
    TextOut,
};
use rusty_air_sdr_dsp::demod::{Deemphasis, FmDemod};
use rusty_air_sdr_dsp::resample::{AudioResampler, Resampler};
use rustfft::{Fft, FftPlanner};
use std::collections::{BTreeMap, HashMap};
use std::f64::consts::PI;
use std::sync::Arc;

type C = Complex32;

pub const ID: ModeId = ModeId("cdr");
pub const RATE: f64 = FS;

const MAX_SHIFT: i32 = 24;
const MIN_PILOT_COH: f64 = 0.15;
const SURE_PILOT_COH: f64 = 0.8;
const RELAX_AFTER_SEC: f64 = 8.0;
const STALL_DATA: u32 = 8;
const PROBATION_SI: u32 = 6;
const FIRST_SI: u32 = 12;
const STALL_SI: u32 = 8;
const SEARCH_FFT: usize = 2048;
const SEARCH_HOP: usize = 1024;
const SEARCH_DELAY: usize = 512;
/// Samples handed on at a time (10 ms): fixed, so that any block size of the caller gives the same result.
const PIECE: usize = 8160;

fn cd(v: C) -> Cd {
    Cd::new(v.re as f64, v.im as f64)
}

struct Ffts {
    planner: FftPlanner<f32>,
    fwd: HashMap<usize, Arc<dyn Fft<f32>>>,
    inv: HashMap<usize, Arc<dyn Fft<f32>>>,
}

impl Ffts {
    fn new() -> Self {
        Ffts {
            planner: FftPlanner::new(),
            fwd: HashMap::new(),
            inv: HashMap::new(),
        }
    }
    fn forward(&mut self, x: &mut [C]) {
        let n = x.len();
        let p = &mut self.planner;
        self.fwd
            .entry(n)
            .or_insert_with(|| p.plan_fft_forward(n))
            .process(x);
    }
    fn inverse(&mut self, x: &mut [C]) {
        let n = x.len();
        let p = &mut self.planner;
        self.inv
            .entry(n)
            .or_insert_with(|| p.plan_fft_inverse(n))
            .process(x);
    }
}

// ---------------------------------------------------------------- beacon search

/// Overlap-save band split: inner |f| < 104 kHz, outer 96 .. 254 kHz (the output lags the input by SEARCH_DELAY samples).
struct SearchBands {
    inner: Vec<f32>,
    outer: Vec<f32>,
    hist: Vec<C>,
    a: Vec<C>,
    b: Vec<C>,
}

impl SearchBands {
    fn new() -> Self {
        let taper = |f: f64, edge: f64, w: f64| {
            if f <= edge - w / 2.0 {
                1.0
            } else if f >= edge + w / 2.0 {
                0.0
            } else {
                0.5 + 0.5 * (PI * (f - (edge - w / 2.0)) / w).cos()
            }
        };
        let mut inner = vec![0f32; SEARCH_FFT];
        let mut outer = vec![0f32; SEARCH_FFT];
        for k in 0..SEARCH_FFT {
            let kk = if k < SEARCH_FFT / 2 {
                k as f64
            } else {
                k as f64 - SEARCH_FFT as f64
            };
            let f = (kk * FS / SEARCH_FFT as f64).abs();
            inner[k] = (taper(f, 104e3, 8e3) / SEARCH_FFT as f64) as f32;
            outer[k] =
                ((1.0 - taper(f, 96e3, 8e3)) * taper(f, 254e3, 8e3) / SEARCH_FFT as f64) as f32;
        }
        SearchBands {
            inner,
            outer,
            hist: vec![C::new(0.0, 0.0); SEARCH_HOP],
            a: vec![C::new(0.0, 0.0); SEARCH_FFT],
            b: vec![C::new(0.0, 0.0); SEARCH_FFT],
        }
    }
    fn process(&mut self, ffts: &mut Ffts, x: &[C], inner: &mut [C], outer: &mut [C]) {
        self.a[..SEARCH_HOP].copy_from_slice(&self.hist);
        self.a[SEARCH_HOP..].copy_from_slice(&x[..SEARCH_HOP]);
        self.hist.copy_from_slice(&x[..SEARCH_HOP]);
        ffts.forward(&mut self.a);
        for k in 0..SEARCH_FFT {
            self.b[k] = self.a[k] * self.outer[k];
            self.a[k] *= self.inner[k];
        }
        ffts.inverse(&mut self.a);
        ffts.inverse(&mut self.b);
        inner.copy_from_slice(&self.a[SEARCH_DELAY..SEARCH_DELAY + SEARCH_HOP]);
        outer.copy_from_slice(&self.b[SEARCH_DELAY..SEARCH_DELAY + SEARCH_HOP]);
    }
}

#[derive(Clone, Copy, Default)]
struct Candidate {
    band: usize,
    lag: usize,
    d_start: i64,
    d_end: i64,
    sum_p: Cd,
}

/// Normalised autocorrelation at lag `lag` over a window of `lag`: the beacon's two equal halves give a plateau as long as its prefix.
struct AutoCorr {
    band: usize,
    lag: usize,
    ring: Vec<C>,
    p: Cd,
    e1: f64,
    e2: f64,
    count: i64,
    since_fix: i64,
    run: bool,
    too_long: bool,
    start: i64,
    last: i64,
    ms: Vec<f32>,
    ps: Vec<Cd>,
}

impl AutoCorr {
    fn new(band: usize, lag: usize) -> Self {
        AutoCorr {
            band,
            lag,
            ring: vec![C::new(0.0, 0.0); 2 * lag],
            p: Cd::new(0.0, 0.0),
            e1: 0.0,
            e2: 0.0,
            count: 0,
            since_fix: 0,
            run: false,
            too_long: false,
            start: 0,
            last: 0,
            ms: Vec::new(),
            ps: Vec::new(),
        }
    }

    fn push(&mut self, idx: i64, r: C) -> Option<Candidate> {
        let lag = self.lag as i64;
        let s = 2 * lag;
        let at = |i: i64| i.rem_euclid(s) as usize;
        let old = self.ring[at(idx)];
        let mid = self.ring[at(idx - lag)];
        self.p += cd(mid * r.conj()) - cd(old * mid.conj());
        self.e1 += mid.norm_sqr() as f64 - old.norm_sqr() as f64;
        self.e2 += r.norm_sqr() as f64 - mid.norm_sqr() as f64;
        self.ring[at(idx)] = r;
        self.count += 1;
        if self.count < 2 * lag + 8 {
            return None;
        }
        self.since_fix += 1;
        if self.since_fix > 200_000 {
            // keep the running sums exact
            self.since_fix = 0;
            self.p = Cd::new(0.0, 0.0);
            self.e1 = 0.0;
            self.e2 = 0.0;
            for k in 0..lag {
                let a = self.ring[at(idx - 2 * lag + 1 + k)];
                let b = self.ring[at(idx - lag + 1 + k)];
                self.p += cd(a * b.conj());
                self.e1 += a.norm_sqr() as f64;
                self.e2 += b.norm_sqr() as f64;
            }
        }
        let d = idx - 2 * lag + 1;
        let m = self.p.norm_sqr() / (self.e1 * self.e2 + 1e-30);
        let above = m >= 0.04 && self.e1 > 0.0 && self.e2 > 0.0 && m.is_finite();
        if !self.run {
            if !above {
                return None;
            }
            self.run = true;
            self.too_long = false;
            self.start = d;
            self.ms.clear();
            self.ps.clear();
        }
        if above {
            self.last = d;
        }
        if !self.too_long {
            self.ms.push(m as f32);
            self.ps.push(self.p);
            if self.ms.len() > 4 * self.lag + 1500 {
                // a carrier or a steady tone: not a beacon
                self.too_long = true;
                self.ms.clear();
                self.ps.clear();
            }
        }
        if d - self.last <= 32 {
            return None;
        }
        self.run = false;
        if self.too_long {
            return None;
        }
        // the plateau: where the smoothed metric stays within 90 % of its peak
        let n = ((self.last - self.start + 1) as usize).min(self.ms.len());
        if n < 40 {
            return None;
        }
        let mut sm = vec![0f32; n];
        let mut acc = 0f64;
        let w = 16i64;
        for i in 0..(n as i64 + w) {
            if i < n as i64 {
                acc += self.ms[i as usize] as f64;
            }
            if i - 2 * w > 0 {
                acc -= self.ms[(i - 2 * w - 1) as usize] as f64;
            }
            let c = i - w;
            if c >= 0 && c < n as i64 {
                let cnt = i.min(n as i64 - 1) - (i - 2 * w).max(0) + 1;
                sm[c as usize] = (acc / cnt as f64) as f32;
            }
        }
        let mut peak = 0;
        for i in 1..n {
            if sm[i] > sm[peak] {
                peak = i;
            }
        }
        if sm[peak] < 0.08 {
            return None;
        }
        let thr = 0.9 * sm[peak];
        let (mut a, mut b) = (peak, peak);
        while a > 0 && sm[a - 1] >= thr {
            a -= 1;
        }
        while b + 1 < n && sm[b + 1] >= thr {
            b += 1;
        }
        if b - a + 1 < 100 || b - a + 1 > 1200 {
            return None;
        }
        let sum_p = self.ps[a..=b].iter().sum();
        Some(Candidate {
            band: self.band,
            lag: self.lag,
            d_start: self.start + a as i64,
            d_end: self.start + b as i64,
            sum_p,
        })
    }
}

#[derive(Clone, Copy, Default)]
struct SyncFit {
    metric: f64,
    phase: f64,
    coherent: f64,
    shift: i32,
}

/// Differential correlation of the sync carriers with Pb; y2 (optional): the second copy of the sync signal.
fn sync_correlate(y: &[C], y2: Option<&[C]>, nb: usize, l: &Layout, shift: i32) -> SyncFit {
    let mut d = Cd::new(0.0, 0.0);
    let mut nrm = 0f64;
    let nbi = nb as i32;
    let idx = |k: i32| (k + shift).rem_euclid(nbi) as usize;
    for w in 0..if y2.is_some() { 2 } else { 1 } {
        let y = if w == 1 { y2.unwrap_or(y) } else { y };
        for n in 0..l.sync_carrier.len().saturating_sub(1) {
            if l.sync_carrier[n + 1] != l.sync_carrier[n] + 1 {
                continue;
            }
            let a = y[idx(l.sync_carrier[n])];
            let b = y[idx(l.sync_carrier[n + 1])];
            d += cd(b * a.conj() * (l.beacon_seq[n + 1] * l.beacon_seq[n].conj()).conj());
            nrm += (a.norm() * b.norm()) as f64;
        }
    }
    SyncFit {
        metric: if nrm > 0.0 { d.norm() / nrm } else { 0.0 },
        phase: d.arg(),
        coherent: d.norm(),
        shift,
    }
}

#[derive(Clone, Default)]
struct SubData {
    valid: bool,
    super_tag: i64,
    si: SysInfo,
    z: Vec<C>,
    nv: Vec<f32>,
}

#[derive(Clone, Copy, Default)]
struct Acq {
    ok: bool,
    coh: f64,
    metric: f64,
    s1: f64,
    f: f64,
    tm: i32,
    sm: i32,
    d_end: i64,
}

/// One service as the multiplex describes it.
#[derive(Debug, Clone, Default)]
pub struct ServiceInfo {
    pub id: u16,
    pub smf_id: u32,
    pub sub_index: usize,
    pub seen: bool,
    pub audio: bool,
    pub data: bool,
    pub streams: Vec<AudioStreamDesc>,
    pub kbps: f64,
    pub audio_units: usize,
    pub audio_bytes: usize,
    pub units_total: u64,
    pub data_types: Vec<u32>,
    pub data_bytes: usize,
    pub text: String,
    pub sub_ok: u64,
    pub sub_bad: u64,
}

/// What the receiver shows (the C++ CdrTelemetry, without the plots).
#[derive(Debug, Clone, Default)]
pub struct CdrTelemetry {
    /// 0 searching, 1 beacon found, 2 system information decoded, 3 multiplex decoded.
    pub state: i32,
    pub cfo_hz: f64,
    pub snr_db: f32,
    pub level_db: f32,
    pub tm: i32,
    pub sm: i32,
    pub ni: usize,
    pub sync_metric: f32,
    pub timing_drift_ppm: f64,
    pub subframes: u64,
    pub si: Option<SysInfo>,
    pub si_ok: u64,
    pub si_bad: u64,
    pub sdc_ok: u64,
    pub sdc_bad: u64,
    pub tables_ok: u64,
    pub tables_bad: u64,
    pub mux_ok: u64,
    pub mux_bad: u64,
    pub logical_frames: u64,
    pub blocks_ok: u64,
    pub blocks_bad: u64,
    pub ldpc_iterations: f32,
    pub codewords: usize,
    pub capacity_bytes: usize,
    pub locks: u64,
    pub unlocks: u64,
    pub mirrored: bool,
    pub network: String,
    pub country: String,
    pub network_id: u64,
    pub freqs_mhz: Vec<f64>,
    pub notes: Vec<String>,
}

pub fn state_text(s: i32) -> &'static str {
    match s {
        3.. => "decoding the multiplex",
        2 => "reading the system information",
        1 => "synchronised",
        _ => "searching",
    }
}

mod cdr_receiver;
mod cdr_receiver_apply_smct;
mod cdr_receiver_process_subframe;

pub use cdr_receiver::*;
