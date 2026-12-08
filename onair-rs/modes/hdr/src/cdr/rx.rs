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
use onair_core::{
    Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
    TextOut,
};
use onair_dsp::demod::{Deemphasis, FmDemod};
use onair_dsp::resample::{AudioResampler, Resampler};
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
            if i - 2 * w - 1 >= 0 {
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

pub struct CdrReceiver {
    ffts: Ffts,
    tel: CdrTelemetry,
    n_in: i64,
    power: f64,
    n_power: u64,
    inbuf: Vec<C>,
    buf: Vec<C>,
    buf0: i64,
    bands: SearchBands,
    corr: Vec<AutoCorr>,
    search_in: Vec<C>,
    search_next: i64,
    pending: Vec<Candidate>,
    locked: bool,
    tm: i32,
    sm: i32,
    lay: Option<Arc<Layout>>,
    bs: f64,
    cfo: f64,
    cfo_lock: f64,
    mirror: bool,
    bad_beacons: i32,
    bad_si: i32,
    bad_run: i32,
    si_seen: bool,
    n_sub: i64,
    bs_at_lock: f64,
    search_floor: i64,
    good_at: f64,
    no_data_run: u32,
    data_seen: bool,
    probation: bool,
    no_si_run: u32,
    jump_run: i32,
    jump_last: f64,
    rejected: Vec<(i32, i32, f64, f64)>,
    store: [[SubData; 4]; 4],
    svc: BTreeMap<u16, ServiceInfo>,
    svc_order: Vec<u16>,
    snr_avg: f32,
    smct: Option<Smct>,
    decodes: u64,
    next_report: i64,
    // outputs waiting for the caller
    out_decodes: Vec<Decode>,
    out_log: Vec<String>,
    reported_services: BTreeMap<u16, String>,
    reported_network: String,
    tables_sig: String,
    // analogue FM programme of the hybrid modes
    analog_on: bool,
    a_rs: Resampler,
    a_fm: FmDemod,
    a_de: Deemphasis,
    a_out: AudioResampler,
    a_bb: Vec<C>,
    a_x: Vec<f32>,
    a_y: Vec<f32>,
    pcm: Vec<f32>,
}

impl Default for CdrReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl CdrReceiver {
    pub fn new() -> Self {
        let mut r = CdrReceiver {
            ffts: Ffts::new(),
            tel: CdrTelemetry {
                level_db: -200.0,
                ..Default::default()
            },
            n_in: 0,
            power: 0.0,
            n_power: 0,
            inbuf: Vec::with_capacity(PIECE),
            buf: Vec::new(),
            buf0: 0,
            bands: SearchBands::new(),
            corr: Vec::new(),
            search_in: Vec::new(),
            search_next: 0,
            pending: Vec::new(),
            locked: false,
            tm: 0,
            sm: 0,
            lay: None,
            bs: 0.0,
            cfo: 0.0,
            cfo_lock: 0.0,
            mirror: false,
            bad_beacons: 0,
            bad_si: 0,
            bad_run: 0,
            si_seen: false,
            n_sub: 0,
            bs_at_lock: 0.0,
            search_floor: 0,
            good_at: 0.0,
            no_data_run: 0,
            data_seen: false,
            probation: false,
            no_si_run: 0,
            jump_run: 0,
            jump_last: 0.0,
            rejected: Vec::new(),
            store: Default::default(),
            svc: BTreeMap::new(),
            svc_order: Vec::new(),
            snr_avg: 0.0,
            smct: None,
            decodes: 0,
            next_report: 0,
            out_decodes: Vec::new(),
            out_log: Vec::new(),
            reported_services: BTreeMap::new(),
            reported_network: String::new(),
            tables_sig: String::new(),
            analog_on: true,
            a_rs: Resampler::new(RATE, 192_000.0),
            a_fm: FmDemod::new(192_000.0, 75_000.0),
            a_de: Deemphasis::new(192_000.0, 50e-6),
            a_out: AudioResampler::new(192_000.0, 48_000.0),
            a_bb: Vec::new(),
            a_x: Vec::new(),
            a_y: Vec::new(),
            pcm: Vec::new(),
        };
        r.start_search(0);
        r
    }

    pub fn telemetry(&self) -> &CdrTelemetry {
        &self.tel
    }
    pub fn services(&self) -> Vec<ServiceInfo> {
        self.svc_order
            .iter()
            .filter_map(|id| self.svc.get(id).cloned())
            .collect()
    }

    fn now(&self) -> f64 {
        self.n_in as f64 / RATE
    }
    fn search_sec(&self) -> f64 {
        self.now() - self.good_at
    }
    fn say(&mut self, s: impl Into<String>) {
        if self.out_log.len() < 256 {
            self.out_log.push(s.into());
        }
    }

    fn start_search(&mut self, from: i64) {
        self.bands = SearchBands::new();
        self.corr.clear();
        for b in 0..2 {
            for lag in [512, 1024] {
                self.corr.push(AutoCorr::new(b, lag));
            }
        }
        self.search_in.clear();
        self.search_next = from;
        self.pending.clear();
    }

    fn sample(&self, idx: i64) -> C {
        let i = idx - self.buf0;
        if i < 0 || i >= self.buf.len() as i64 {
            return C::new(0.0, 0.0);
        }
        let v = self.buf[i as usize];
        if self.mirror { v.conj() } else { v }
    }
    fn buf_end(&self) -> i64 {
        self.buf0 + self.buf.len() as i64
    }

    /// n samples from absolute index `start`, with the carrier offset taken out (phase referred to the absolute index).
    fn grab(&self, start: i64, f: f64, out: &mut [C]) {
        let w = -2.0 * PI * f / FS;
        let ph0 = (w * start as f64) % (2.0 * PI);
        let mut rot = Cd::new(ph0.cos(), ph0.sin());
        let step = Cd::new(w.cos(), w.sin());
        for (i, o) in out.iter_mut().enumerate() {
            *o = self.sample(start + i as i64) * C::new(rot.re as f32, rot.im as f32);
            rot *= step;
            if i & 255 == 255 {
                rot /= rot.norm();
            }
        }
    }

    // ------------------------------------------------------------ search and acquisition

    fn run_search(&mut self) {
        let mut inner = vec![C::new(0.0, 0.0); SEARCH_HOP];
        let mut outer = vec![C::new(0.0, 0.0); SEARCH_HOP];
        while self.search_next < self.buf_end() {
            let take =
                (self.buf_end() - self.search_next).min((SEARCH_HOP - self.search_in.len()) as i64);
            for i in 0..take {
                let v = self.sample(self.search_next + i);
                self.search_in.push(v);
            }
            self.search_next += take;
            if self.search_in.len() < SEARCH_HOP {
                break;
            }
            let si = std::mem::take(&mut self.search_in);
            self.bands
                .process(&mut self.ffts, &si, &mut inner, &mut outer);
            self.search_in = si;
            self.search_in.clear();
            let first = self.search_next - SEARCH_HOP as i64 - SEARCH_DELAY as i64;
            for i in 0..SEARCH_HOP {
                if first + (i as i64) < 0 {
                    continue;
                }
                for c in self.corr.iter_mut() {
                    let v = if c.band == 0 { inner[i] } else { outer[i] };
                    if let Some(cand) = c.push(first + i as i64, v)
                        && self.pending.len() < 64
                    {
                        self.pending.push(cand);
                    }
                }
            }
        }
        // the candidates of one beacon are judged together once all their samples are here: the most coherent fit wins
        while !self.pending.is_empty() {
            let first = self.pending.iter().map(|c| c.d_start).min().unwrap_or(0);
            let group: Vec<Candidate> = self
                .pending
                .iter()
                .copied()
                .filter(|c| c.d_start - first < 8192)
                .collect();
            let need = group
                .iter()
                .map(|c| c.d_end + 2 * c.lag as i64 + 8 * 2288 + 4096)
                .max()
                .unwrap_or(0);
            if self.buf_end() < need || self.search_next < first + 8192 + 4096 {
                return;
            }
            self.pending.retain(|c| c.d_start - first >= 8192);
            let mut best = Acq::default();
            for c in &group {
                let a = self.evaluate(c);
                if a.ok && !self.was_rejected(&a) && a.metric > best.metric {
                    best = a;
                }
            }
            if !best.ok {
                // a beacon that fits nothing: perhaps the spectrum is mirrored
                self.mirror = !self.mirror;
                for c in &group {
                    let mut c = *c;
                    c.sum_p = c.sum_p.conj();
                    let a = self.evaluate(&c);
                    if a.ok && !self.was_rejected(&a) && a.metric > best.metric {
                        best = a;
                    }
                }
                if !best.ok {
                    self.mirror = !self.mirror;
                }
            }
            if best.ok {
                self.lock_on(&best);
                self.pending.clear();
                return;
            }
        }
    }

    fn pilot_coherence(&mut self, l: &Layout, s1: f64, f: f64) -> f64 {
        let tp = l.tp;
        let mut d = Cd::new(0.0, 0.0);
        let mut nrm = 0f64;
        let mut x = vec![C::new(0.0, 0.0); tp.ns];
        let bo = (tp.tcp / 4).max(2) as i64;
        let ns = tp.ns as i32;
        for a in 1..=6usize {
            let st = s1.round() as i64 + (a * tp.ts) as i64 + tp.tcp as i64 - bo;
            self.grab(st, f, &mut x);
            self.ffts.forward(&mut x);
            let mut prev: Option<usize> = None;
            for c in 0..l.cols {
                if l.kind[a * l.cols + c] != ELEM_PILOT {
                    continue;
                }
                if let Some(pc) = prev
                    && c - pc == 12
                    && l.carrier[c] - l.carrier[pc] == 12
                {
                    let y1 = x[l.carrier[pc].rem_euclid(ns) as usize];
                    let y2 = x[l.carrier[c].rem_euclid(ns) as usize];
                    let p1 = l.pilot[a * l.cols + pc];
                    let p2 = l.pilot[a * l.cols + c];
                    d += cd(y2 * y1.conj() * (p2 * p1.conj()).conj());
                    nrm += (y1.norm() * y2.norm() * p1.norm() * p2.norm()) as f64;
                }
                prev = Some(c);
            }
        }
        if nrm > 0.0 { d.norm() / nrm } else { 0.0 }
    }

    fn was_rejected(&self, a: &Acq) -> bool {
        let now = self.now();
        self.rejected
            .iter()
            .any(|r| r.0 == a.tm && r.1 == a.sm && (r.2 - a.f).abs() < 3000.0 && now - r.3 < 25.0)
    }

    fn evaluate(&mut self, c: &Candidate) -> Acq {
        let mut r = Acq::default();
        let nb = c.lag;
        let frac = -c.sum_p.arg() * FS / (2.0 * PI * nb as f64);
        let w0 = (c.d_start + c.d_end) / 2;
        let mut y = vec![C::new(0.0, 0.0); nb];
        let mut y2 = vec![C::new(0.0, 0.0); nb];
        self.grab(w0, frac, &mut y);
        self.ffts.forward(&mut y);
        self.grab(w0 + nb as i64, frac, &mut y2);
        self.ffts.forward(&mut y2);
        let mut best = SyncFit::default();
        let mut best_sm = 0;
        let tm_probe = if nb == 512 { 2 } else { 1 };
        let modes: &[i32] = if c.band == 0 {
            &[1, 2]
        } else {
            &[2, 9, 10, 22, 23]
        };
        for &sm2 in modes {
            let Some(l) = layout_for(tm_probe, sm2) else {
                continue;
            };
            for q in -MAX_SHIFT..=MAX_SHIFT {
                let f = sync_correlate(&y, Some(&y2), nb, &l, q);
                // only fits that are coherent compete on energy
                if f.metric >= 0.55 && f.coherent > best.coherent {
                    best = f;
                    best_sm = sm2;
                }
            }
        }
        if best_sm == 0 {
            return r;
        }
        let nbf = nb as f64;
        let tau = -best.phase * nbf / (2.0 * PI);
        let s1c = c.d_end as f64 + 2.0 * nbf;
        let s1 = w0 as f64 + tau + nbf * ((s1c - w0 as f64 - tau) / nbf).round();
        let Some(tpp) = tx_params(tm_probe) else {
            return r;
        };
        let f = frac + best.shift as f64 * tpp.dfb;
        let mut t = tm_probe;
        if nb == 1024 {
            let (Some(l1), Some(l3)) = (layout_for(1, best_sm), layout_for(3, best_sm)) else {
                return r;
            };
            let m1 = self.pilot_coherence(&l1, s1, f);
            let m3 = self.pilot_coherence(&l3, s1, f);
            t = if m3 > m1 { 3 } else { 1 };
        }
        let Some(lt) = layout_for(t, best_sm) else {
            return r;
        };
        r.coh = self.pilot_coherence(&lt, s1, f);
        let need = if self.search_sec() > RELAX_AFTER_SEC {
            MIN_PILOT_COH
        } else {
            SURE_PILOT_COH
        };
        if r.coh < need {
            return r;
        }
        r.ok = true;
        r.metric = best.metric;
        r.s1 = s1;
        r.f = f;
        r.tm = t;
        r.sm = best_sm;
        r.d_end = c.d_end;
        r
    }

    fn lock_on(&mut self, r: &Acq) {
        let Some(lay) = layout_for(r.tm, r.sm) else {
            return;
        };
        self.tm = r.tm;
        self.sm = r.sm;
        self.cfo = r.f;
        self.cfo_lock = r.f;
        self.bs = r.s1 - lay.tp.tb as f64;
        while self.bs + ((lay.tp.tbcp / 2) as f64) < self.buf0 as f64 {
            self.bs += SUBFRAME_LEN as f64;
        }
        self.bs_at_lock = self.bs;
        self.search_floor = r.d_end + 1;
        self.locked = true;
        self.probation = r.coh < SURE_PILOT_COH;
        self.tel.locks += 1;
        self.bad_beacons = 0;
        self.bad_run = 0;
        self.bad_si = 0;
        self.n_sub = 0;
        self.si_seen = false;
        self.no_si_run = 0;
        self.jump_run = 0;
        self.no_data_run = 0;
        self.data_seen = false;
        self.tel.tm = self.tm;
        self.tel.sm = self.sm;
        self.tel.ni = lay.ni;
        self.tel.state = self.tel.state.max(1);
        self.tel.mirrored = self.mirror;
        let msg = format!(
            "CDR: beacon found, transmission mode {}, spectrum mode {} ({}), carrier offset {:+.0} Hz{}",
            self.tm,
            self.sm,
            lay.spec.text,
            self.cfo,
            if self.mirror {
                ", mirrored spectrum"
            } else {
                ""
            }
        );
        self.lay = Some(lay);
        self.say(msg);
    }

    fn unlock(&mut self, why: &str) {
        self.tel.unlocks += 1;
        if (!self.si_seen || !self.data_seen) && self.lay.is_some() {
            // a lock that never read anything was a false one (analogue FM lines look like a beacon)
            self.rejected.push((self.tm, self.sm, self.cfo, self.now()));
            if self.rejected.len() > 12 {
                self.rejected.remove(0);
            }
        }
        self.locked = false;
        self.lay = None;
        self.tel.state = 0;
        self.tel.si = None;
        self.store = Default::default();
        let from = self.buf0.max(self.bs as i64 - 4096).max(self.search_floor);
        self.start_search(from);
        self.say(format!("CDR: lost the signal ({why}), searching again"));
    }

    // ------------------------------------------------------------ one sub-frame

    fn process_subframe(&mut self) {
        let Some(lay) = self.lay.clone() else { return };
        let l = &*lay;
        let tp = l.tp;
        let (nb, ns, sn, cols) = (tp.nb, tp.ns, l.sn, l.cols);
        let nsi = ns as i32;
        let b0 = self.bs.round() as i64;
        // beacon: timing from the phase slope of the sync carriers, residual carrier offset from its two halves
        let mut y1 = vec![C::new(0.0, 0.0); nb];
        let mut y2 = vec![C::new(0.0, 0.0); nb];
        let w0 = b0 + (tp.tbcp / 2) as i64;
        self.grab(w0, self.cfo, &mut y1);
        self.grab(w0 + nb as i64, self.cfo, &mut y2);
        self.ffts.forward(&mut y1);
        self.ffts.forward(&mut y2);
        let fit = sync_correlate(&y1, Some(&y2), nb, l, 0);
        let mut half = Cd::new(0.0, 0.0);
        for &k in &l.sync_carrier {
            let i = k.rem_euclid(nb as i32) as usize;
            half += cd(y2[i] * y1[i].conj());
        }
        self.tel.sync_metric = fit.metric as f32;
        let mut terr = 0.0;
        if fit.metric > 0.12 {
            let tau = -fit.phase * nb as f64 / (2.0 * PI);
            let x = w0 as f64 + tau - (b0 as f64 + tp.tbcp as f64);
            let raw = x - nb as f64 * (x / nb as f64).round();
            if raw.abs() < 64.0 {
                terr = raw;
                self.jump_run = 0;
            } else if fit.metric > 0.5 {
                // a timing step (samples lost): follow it when the pilots confirm it, or when it shows twice
                if self.jump_run > 0 && (raw - self.jump_last).abs() < 24.0 {
                    self.jump_run += 1;
                } else {
                    self.jump_run = 1;
                }
                self.jump_last = raw;
                let (mut best_step, mut best_coh) = (raw, -1.0);
                for k in -1..=1 {
                    let cand = raw + k as f64 * nb as f64;
                    if cand.abs() > 1.2 * nb as f64 {
                        continue;
                    }
                    let coh = self.pilot_coherence(l, b0 as f64 + cand + tp.tb as f64, self.cfo);
                    if coh > best_coh {
                        best_coh = coh;
                        best_step = cand;
                    }
                }
                if best_coh >= 0.5 || (self.jump_run >= 2 && best_coh >= 0.15) {
                    self.jump_run = 0;
                    terr = best_step;
                    self.say(format!(
                        "CDR: timing step of {best_step:+.0} samples followed"
                    ));
                } else if self.jump_run >= 2 {
                    self.jump_run = 0;
                    self.bad_run = 4;
                }
            } else {
                self.jump_run = 0;
            }
            let df = half.arg() * FS / (2.0 * PI * nb as f64);
            if fit.metric > 0.3 && df.is_finite() {
                self.cfo += 0.5 * df.clamp(-500.0, 500.0);
                if self.n_sub < 24 {
                    self.cfo_lock = self.cfo;
                } else {
                    self.cfo = self
                        .cfo
                        .clamp(self.cfo_lock - 3000.0, self.cfo_lock + 3000.0);
                }
            }
            self.bad_beacons = (self.bad_beacons - 1).max(0);
            self.bad_run = 0;
        } else {
            self.bad_beacons = (self.bad_beacons + 1).min(12);
            self.bad_run += 1;
        }
        let sub0 = b0 as f64 + terr;
        // OFDM symbols
        let bo = (tp.tcp / 4).max(2);
        let mut yy = vec![C::new(0.0, 0.0); sn * cols];
        let mut x = vec![C::new(0.0, 0.0); ns];
        let s0 = sub0.round() as i64;
        let rot: Vec<C> = l
            .carrier
            .iter()
            .map(|&k| {
                let ph = 2.0 * PI * k as f64 * bo as f64 / ns as f64;
                C::new(ph.cos() as f32, ph.sin() as f32)
            })
            .collect();
        for a in 0..sn {
            let st = s0 + (tp.tb + a * tp.ts + tp.tcp - bo) as i64;
            self.grab(st, self.cfo, &mut x);
            self.ffts.forward(&mut x);
            for c in 0..cols {
                yy[a * cols + c] = x[l.carrier[c].rem_euclid(nsi) as usize] * rot[c];
            }
        }
        // channel: pilots, then linear interpolation in time (per column) and in frequency (per half-sub-band)
        let mut h = vec![C::new(0.0, 0.0); sn * cols];
        let mut have = vec![false; sn * cols];
        let mut pilot_col = vec![false; cols];
        let (mut dsum, mut dn) = (0f64, 0usize);
        for c in 0..cols {
            let mut prev: Option<usize> = None;
            for a in 0..sn {
                let e = a * cols + c;
                if l.kind[e] != ELEM_PILOT {
                    continue;
                }
                pilot_col[c] = true;
                h[e] = yy[e] / l.pilot[e];
                have[e] = true;
                match prev {
                    None => {
                        for r in 0..a {
                            h[r * cols + c] = h[e];
                        }
                    }
                    Some(p) => {
                        for r in p + 1..a {
                            let t = (r - p) as f32 / (a - p) as f32;
                            h[r * cols + c] = h[p * cols + c] * (1.0 - t) + h[e] * t;
                        }
                        if p >= 3 {
                            // noise from the second difference of the pilots of one column (spacing 3 symbols)
                            let pe = p * cols + c;
                            let ppe = (p - 3) * cols + c;
                            if have[ppe] && a - p == 3 {
                                dsum += ((h[pe] - (h[ppe] + h[e]) * 0.5).norm_sqr()
                                    * l.pilot[pe].norm_sqr())
                                    as f64;
                                dn += 1;
                            }
                        }
                    }
                }
                prev = Some(a);
            }
            if let Some(p) = prev {
                for r in p + 1..sn {
                    h[r * cols + c] = h[p * cols + c];
                }
            }
        }
        let half_len = l.nv / 2;
        for a in 0..sn {
            let row = &mut h[a * cols..(a + 1) * cols];
            for h0 in (0..cols).step_by(half_len) {
                let mut prev: Option<usize> = None;
                for c in h0..h0 + half_len {
                    if !pilot_col[c] {
                        continue;
                    }
                    match prev {
                        None => {
                            for k in h0..c {
                                row[k] = row[c];
                            }
                        }
                        Some(p) => {
                            for k in p + 1..c {
                                let t = (k - p) as f32 / (c - p) as f32;
                                row[k] = row[p] * (1.0 - t) + row[c] * t;
                            }
                        }
                    }
                    prev = Some(c);
                }
                if let Some(p) = prev {
                    for k in p + 1..h0 + half_len {
                        row[k] = row[p];
                    }
                }
            }
        }
        let hp = h.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / h.len().max(1) as f64;
        let nvar = (if dn > 0 {
            dsum / dn as f64 / 1.5
        } else {
            hp * 0.01
        })
        .max(1e-12);
        // equalise
        let mut sd = SubData {
            z: vec![C::new(0.0, 0.0); yy.len()],
            nv: vec![0.0; yy.len()],
            ..Default::default()
        };
        for e in 0..yy.len() {
            let g = h[e].norm_sqr() + 1e-20;
            sd.z[e] = yy[e] * h[e].conj() / g;
            sd.nv[e] = (nvar / g as f64) as f32;
        }
        let (mut sig, mut noise, mut cnt) = (0f64, 0f64, 0usize);
        for e in 0..yy.len() {
            if l.kind[e] != ELEM_DATA {
                continue;
            }
            sig += sd.z[e].norm_sqr() as f64;
            noise += sd.nv[e] as f64;
            cnt += 1;
        }
        let mut snr = if cnt > 0 {
            (10.0 * ((sig / cnt as f64) / (noise / cnt as f64).max(1e-12) + 1e-12).log10()) as f32
        } else {
            (10.0 * (hp / nvar + 1e-12).log10()) as f32
        };
        if !snr.is_finite() {
            snr = -30.0;
        }
        self.snr_avg = if self.tel.subframes == 0 {
            snr
        } else {
            0.8 * self.snr_avg + 0.2 * snr
        };
        self.tel.snr_db = self.snr_avg;
        // system information: every copy soft-combined
        let mut llr = [0f32; SI_CODED];
        let mut l2 = [0f32; 2];
        for e in 0..yy.len() {
            if l.kind[e] != ELEM_SI {
                continue;
            }
            demap(sd.z[e], sd.nv[e], QPSK, &mut l2, 2f32.sqrt());
            let s = l.si_sym[e] as usize;
            if 2 * s + 1 < SI_CODED {
                llr[2 * s] += l2[0];
                llr[2 * s + 1] += l2[1];
            }
        }
        let r = interleaver(SI_CODED);
        let mut u = [0f32; SI_CODED];
        for n in 0..SI_CODED {
            u[r[n]] = llr[n];
        }
        let bits = conv_decode(&u, SI_BITS);
        self.tel.subframes += 1;
        match si_from_bits(&bits) {
            Some(si) if si.spec == self.sm && (1..=3).contains(&si.alloc) => {
                self.tel.si_ok += 1;
                self.bad_si = 0;
                self.no_si_run = 0;
                self.good_at = self.now();
                self.si_seen = true;
                self.tel.si = Some(si);
                self.tel.state = self.tel.state.max(2);
                let (p, q) = phys_to_logical(si.alloc, si.frame, si.subframe);
                sd.valid = true;
                sd.si = si;
                sd.super_tag = self.n_sub - (si.frame * 4 + si.subframe) as i64;
                let tag = sd.super_tag;
                self.store[p][q] = sd;
                if self.store[p].iter().all(|s| s.valid && s.super_tag == tag) {
                    self.decode_logical(p);
                    for s in self.store[p].iter_mut() {
                        s.valid = false;
                    }
                }
            }
            _ => {
                self.tel.si_bad += 1;
                self.no_si_run += 1;
                if fit.metric > 0.5 {
                    self.bad_si = (self.bad_si - 1).max(0);
                } else {
                    self.bad_si += 1;
                }
            }
        }
        self.bs = sub0 + SUBFRAME_LEN as f64;
        self.n_sub += 1;
        if self.n_sub > 4 {
            self.tel.timing_drift_ppm =
                ((self.bs - self.bs_at_lock) / (self.n_sub as f64 * SUBFRAME_LEN as f64) - 1.0)
                    * 1e6;
        }
    }

    // ------------------------------------------------------------ one logical frame

    fn decode_logical(&mut self, p: usize) {
        let Some(lay) = self.lay.clone() else { return };
        let l = &*lay;
        let si = self.store[p][3].si;
        let per_sub = l.sn * l.cols;
        let cell = |store: &[SubData; 4], pos: usize| -> (C, f32) {
            let s = &store[pos / per_sub];
            (
                s.z.get(pos % per_sub).copied().unwrap_or_default(),
                s.nv.get(pos % per_sub).copied().unwrap_or(1.0),
            )
        };
        self.tel.notes.clear();
        if si.multi_freq {
            self.tel.notes.push(
                "multi-frequency cooperation is signalled: the receiver stays on this frequency"
                    .into(),
            );
        }
        // service description channel
        if si.sdi_mod <= 2 {
            let mb = mod_bits(si.sdi_mod);
            let t = l.sdi_bits(si.sdi_mod);
            let mut v = vec![0f32; l.sdis_pos.len() * mb];
            for (i, &pos) in l.sdis_pos.iter().enumerate() {
                let (z, nv) = cell(&self.store[p], pos);
                demap(z, nv, si.sdi_mod, &mut v[i * mb..(i + 1) * mb], 1.0);
            }
            let r = interleaver(v.len());
            let mut uu = vec![0f32; v.len()];
            for (n, &x) in v.iter().enumerate() {
                if let Some(&k) = r.get(n) {
                    uu[k] = x;
                }
            }
            let mut bits = conv_decode(&uu, t);
            scramble_bits(&mut bits);
            let mut bytes = vec![0xFFu8; t.div_ceil(8)];
            for (i, &b) in bits.iter().enumerate() {
                if b == 0 {
                    bytes[i / 8] &= !(0x80 >> (i % 8));
                }
            }
            match parse_control_frame(&bytes) {
                Some(cf) => {
                    self.tel.sdc_ok += 1;
                    self.data_seen = true;
                    self.tel.state = 3;
                    self.tel.tables_ok += cf.tables_ok as u64;
                    self.tel.tables_bad += cf.tables_bad as u64;
                    if let Some(nit) = cf.nit {
                        let name = name_text(&nit.name);
                        self.tel.network = name;
                        self.tel.country = nit.country.clone();
                        self.tel.network_id = nit.network_id;
                        self.tel.freqs_mhz =
                            nit.freqs.iter().map(|&f| f as f64 * 10.0 / 1e6).collect();
                        self.network_decode();
                    }
                    if let Some(s) = cf.smct {
                        self.apply_smct(s);
                    }
                }
                None => self.tel.sdc_bad += 1,
            }
        } else {
            self.tel
                .notes
                .push("the service description channel uses a reserved constellation code".into());
        }
        // service data
        if si.hier != 0 {
            self.tel
                .notes
                .push("hierarchical modulation of the service data is not decoded".into());
            return;
        }
        if !si.uniform {
            self.tel
                .notes
                .push("unequal protection of the service data is not decoded".into());
            return;
        }
        if si.msd_mod > 2 {
            self.tel
                .notes
                .push("the service data uses a reserved constellation code".into());
            return;
        }
        let mb = mod_bits(si.msd_mod);
        let code = ldpc(si.rate_hi);
        let cw = l.codewords_for(si.msd_mod);
        let mut llr = vec![0f32; l.msds_pos.len() * mb];
        for (m, &pos) in l.msds_pos.iter().enumerate() {
            let (z, nv) = cell(&self.store[p], pos);
            demap(z, nv, si.msd_mod, &mut llr[m * mb..(m + 1) * mb], 1.0);
        }
        for v in llr.iter_mut() {
            *v = v.clamp(-60.0, 60.0);
        }
        let k = code.k();
        let mut info = vec![0u8; cw * k];
        let (mut iters, mut ok_words) = (0, 0);
        for c in 0..cw {
            let r = code.decode(
                &llr[c * LDPC_N..(c + 1) * LDPC_N],
                &mut info[c * k..(c + 1) * k],
                40,
            );
            iters += r.iterations;
            if r.ok {
                self.tel.blocks_ok += 1;
                ok_words += 1;
            } else {
                self.tel.blocks_bad += 1;
            }
        }
        if ok_words > 0 {
            self.bad_si = (self.bad_si - 1).max(0);
            self.no_data_run = 0;
            self.data_seen = true;
        } else {
            self.no_data_run += 1;
        }
        self.tel.codewords = cw;
        self.tel.ldpc_iterations = if cw > 0 {
            iters as f32 / cw as f32
        } else {
            0.0
        };
        self.tel.logical_frames += 1;
        scramble_bits(&mut info);
        let mut bytes = vec![0u8; info.len() / 8];
        for (i, &b) in info.iter().enumerate().take(bytes.len() * 8) {
            if b != 0 {
                bytes[i / 8] |= 0x80 >> (i % 8);
            }
        }
        self.tel.capacity_bytes = bytes.len();
        match parse_service_frame(&bytes) {
            Some(sf) => {
                self.tel.mux_ok += 1;
                self.apply_service_frame(&sf);
            }
            None => self.tel.mux_bad += 1,
        }
    }

    fn network_decode(&mut self) {
        let t = &self.tel;
        let sig = format!(
            "{}|{}|{}|{:?}",
            t.network, t.country, t.network_id, t.freqs_mhz
        );
        if sig == self.reported_network {
            return;
        }
        self.reported_network = sig;
        let freqs: Vec<String> = t.freqs_mhz.iter().map(|f| format!("{f:.2} MHz")).collect();
        let d = Decode::new(
            ID,
            format!(
                "CDR network \"{}\" ({}), {}",
                t.network,
                t.country,
                freqs.join(", ")
            ),
        )
        .field("type", "network")
        .field("name", &t.network)
        .field("country", &t.country)
        .field("network id", format!("{:X}", t.network_id))
        .field("frequencies", freqs.join(", "));
        let line = format!("CDR: network \"{}\"", t.network);
        self.out_decodes.push(d);
        self.decodes += 1;
        self.say(line);
    }

    fn apply_smct(&mut self, t: Smct) {
        for f in &t.frames {
            for (i, &id) in f.services.iter().enumerate() {
                if !self.svc.contains_key(&id) {
                    if self.svc.len() >= 64 {
                        continue;
                    }
                    self.svc_order.push(id);
                    self.out_log.push(format!(
                        "CDR: service {id:04X} in multiplex frame {}",
                        f.smf_id
                    ));
                }
                let s = self.svc.entry(id).or_default();
                s.id = id;
                s.smf_id = f.smf_id;
                s.sub_index = i;
            }
        }
        self.smct = Some(t);
    }

    fn apply_service_frame(&mut self, sf: &ServiceFrame) {
        let Some(smct) = &self.smct else { return };
        let Some(e) = smct
            .frames
            .iter()
            .find(|f| f.smf_id == sf.h.smf_id)
            .cloned()
        else {
            return;
        };
        for (i, ps) in sf.subs.iter().enumerate().take(e.services.len()) {
            let id = e.services[i];
            let Some(s) = self.svc.get_mut(&id) else {
                continue;
            };
            if !ps.header_ok {
                s.sub_bad += 1;
                continue;
            }
            s.sub_ok += 1;
            s.seen = true;
            s.audio = ps.sf.has_audio;
            s.data = ps.sf.has_data;
            s.kbps = ps.len as f64 * 8.0 / 0.64 / 1000.0;
            s.streams = ps.sf.streams.clone();
            s.audio_units = ps.sf.audio.len();
            s.units_total += ps.sf.audio.len() as u64;
            s.audio_bytes = ps.sf.audio.iter().map(|u| u.data.len()).sum();
            s.data_bytes = ps.sf.data.iter().map(|u| u.data.len()).sum();
            let mut texts = Vec::new();
            for u in &ps.sf.data {
                if !s.data_types.contains(&u.utype) && s.data_types.len() < 16 {
                    s.data_types.push(u.utype);
                }
                if u.utype == 160
                    && let Some(t) = printable_text(&u.data)
                    && t != s.text
                {
                    s.text = t.clone();
                    texts.push(t);
                }
            }
            for t in texts {
                self.out_decodes.push(
                    Decode::new(ID, format!("Service {id:04X} text: {t}"))
                        .field("type", "data broadcast text")
                        .field("service", format!("{id:04X}"))
                        .field("text", &t),
                );
                self.decodes += 1;
                self.out_log.push(format!("CDR text: {t}"));
            }
            self.service_decode(id);
        }
    }

    /// One decode per service, and again when its description changes.
    fn service_decode(&mut self, id: u16) {
        let Some(s) = self.svc.get(&id) else { return };
        let mut what = Vec::new();
        if s.audio {
            for st in &s.streams {
                let mut a = String::from("audio");
                let sr = sample_rate_hz(st.sample_rate_code);
                if sr > 0 {
                    a += &format!(" {} kHz", sr as f64 / 1000.0);
                }
                if st.channels_code > 0 {
                    a += &format!(" {}", channels_text(st.channels_code));
                }
                if st.rate100 >= 0 {
                    a += &format!(" {:.1} kbit/s", st.rate100 as f64 / 10.0);
                }
                if !st.language.is_empty() {
                    a += &format!(" ({})", st.language);
                }
                what.push(a);
            }
        }
        if s.data {
            what.push(format!(
                "data ({})",
                s.data_types
                    .iter()
                    .map(|&t| data_unit_type_text(t))
                    .collect::<Vec<_>>()
                    .join(", ")
            ));
        }
        let summary = format!("CDR service {id:04X}: {}", what.join("; "));
        if self.reported_services.get(&id) == Some(&summary) {
            return;
        }
        self.reported_services.insert(id, summary.clone());
        let mut d = Decode::new(ID, summary)
            .field("type", "service")
            .field("service", format!("{id:04X}"))
            .field("multiplex frame", s.smf_id)
            .field("sub-frame", s.sub_index);
        if s.audio {
            d = d
                .field("audio units per logical frame", s.audio_units)
                .field("audio codec", "DRA+ (not decoded: the units are counted)");
        }
        self.out_decodes.push(d);
        self.decodes += 1;
    }

    fn work(&mut self) {
        if !self.locked {
            self.run_search();
        }
        while self.locked {
            let Some(lay) = self.lay.clone() else { break };
            let need = self.bs.round() as i64 + SUBFRAME_LEN as i64 + 2048;
            if self.buf_end() < need {
                break;
            }
            if (self.bs.round() as i64) + ((lay.tp.tbcp / 2) as i64) < self.buf0 {
                let slip = self.buf0 - (self.bs.round() as i64 + (lay.tp.tbcp / 2) as i64);
                if slip > SUBFRAME_LEN as i64 * 2 {
                    self.unlock("timing");
                    break;
                }
                self.bs = self.buf0 as f64 + (lay.tp.tbcp / 2) as f64 + 64.0;
                continue;
            }
            self.process_subframe();
            if !self.cfo.is_finite() || !self.bs.is_finite() {
                self.unlock("numeric error");
                break;
            }
            let si_lim = if self.si_seen {
                STALL_SI
            } else if self.probation {
                PROBATION_SI
            } else {
                FIRST_SI
            };
            if self.bad_beacons >= 12
                || self.bad_run >= 4
                || self.bad_si >= if self.si_seen { 24 } else { 12 }
                || self.no_si_run >= si_lim
                || self.no_data_run >= STALL_DATA
            {
                let why = if self.bad_beacons >= 12 || self.bad_run >= 4 {
                    "no beacon"
                } else if self.no_data_run >= STALL_DATA {
                    "no data"
                } else {
                    "no system information"
                };
                self.unlock(why);
                break;
            }
        }
        // keep what the next step still needs
        let mut keep = if self.locked {
            self.bs.round() as i64 - 4096
        } else {
            let p = self
                .pending
                .iter()
                .map(|c| c.d_start)
                .min()
                .unwrap_or(self.search_next);
            (self.search_next - SEARCH_HOP as i64).min(p) - 4096
        };
        for c in &self.pending {
            keep = keep.min(c.d_start - 4096);
        }
        let drop = (keep - self.buf0).min(self.buf.len() as i64);
        if drop > 65536 {
            self.buf.drain(..drop as usize);
            self.buf0 += drop;
        }
        // never more than about 2 s of samples (a stuck search must not grow without bound)
        let max = 2 * RATE as usize;
        if self.buf.len() > max {
            let d = self.buf.len() - max;
            self.buf.drain(..d);
            self.buf0 += d as i64;
            if !self.locked && self.search_next < self.buf0 {
                self.start_search(self.buf0);
            }
        }
    }

    fn report(&mut self, out: &mut RxOutput) {
        let t = &mut self.tel;
        t.level_db = if self.n_power > 0 {
            (10.0 * (self.power / self.n_power as f64 + 1e-20).log10()) as f32
        } else {
            -200.0
        };
        self.power = 0.0;
        self.n_power = 0;
        t.cfo_hz = if self.mirror { -self.cfo } else { self.cfo };
        if !self.locked {
            t.state = 0;
        }
        let services = self.services();
        let rows: Vec<Vec<String>> = services
            .iter()
            .map(|s| {
                let st = s.streams.first();
                vec![
                    format!("{:04X}", s.id),
                    if s.audio {
                        "audio".into()
                    } else if s.data {
                        "data".into()
                    } else {
                        "-".into()
                    },
                    format!("{:.1}", s.kbps),
                    st.map(|a| sample_rate_hz(a.sample_rate_code))
                        .filter(|&r| r > 0)
                        .map(|r| format!("{} kHz", r as f64 / 1000.0))
                        .unwrap_or_default(),
                    st.map(|a| channels_text(a.channels_code).to_string())
                        .unwrap_or_default(),
                    format!("{}", s.units_total),
                    s.text.clone(),
                    format!("{} / {}", s.sub_ok, s.sub_bad),
                ]
            })
            .collect();
        let sig = format!("{rows:?}");
        if sig != self.tables_sig {
            self.tables_sig = sig;
            let cols = [
                "Service",
                "Kind",
                "kbit/s",
                "Sample rate",
                "Channels",
                "Audio units",
                "Text",
                "Sub-frames ok / bad",
            ];
            out.tables.push(TableOut {
                key: "cdr_services".into(),
                title: "CDR services".into(),
                columns: cols.iter().map(|s| s.to_string()).collect(),
                rows,
            });
        }
        let t = &self.tel;
        if t.state > 0 {
            let si = t.si;
            let mut rows = vec![
                vec!["Transmission mode".into(), t.tm.to_string()],
                vec![
                    "Spectrum mode".into(),
                    format!("{} ({})", t.sm, spectrum_mode(t.sm).map_or("", |s| s.text)),
                ],
                vec!["SNR (dB)".into(), format!("{:.1}", t.snr_db)],
                vec!["Carrier offset (Hz)".into(), format!("{:.1}", t.cfo_hz)],
                vec![
                    "Sample clock (ppm)".into(),
                    format!("{:.1}", t.timing_drift_ppm),
                ],
                vec![
                    "System information ok / bad".into(),
                    format!("{} / {}", t.si_ok, t.si_bad),
                ],
                vec![
                    "Service description ok / bad".into(),
                    format!("{} / {}", t.sdc_ok, t.sdc_bad),
                ],
                vec![
                    "LDPC code words ok / bad".into(),
                    format!("{} / {}", t.blocks_ok, t.blocks_bad),
                ],
                vec![
                    "LDPC iterations".into(),
                    format!("{:.1}", t.ldpc_iterations),
                ],
                vec![
                    "Multiplex frames ok / bad".into(),
                    format!("{} / {}", t.mux_ok, t.mux_bad),
                ],
                vec![
                    "Spectrum mirrored".into(),
                    if t.mirrored {
                        "yes".into()
                    } else {
                        "no".into()
                    },
                ],
            ];
            if let Some(si) = si {
                rows.push(vec![
                    "Service data".into(),
                    format!(
                        "{}, LDPC rate {}",
                        mod_text(si.msd_mod as i32),
                        rate_text(si.rate_hi as i32)
                    ),
                ]);
                rows.push(vec![
                    "Service description".into(),
                    mod_text(si.sdi_mod as i32).to_string(),
                ]);
                rows.push(vec!["Sub-frame allocation".into(), si.alloc.to_string()]);
            }
            for n in &t.notes {
                rows.push(vec!["Note".into(), n.clone()]);
            }
            out.tables.push(TableOut {
                key: "cdr_signal".into(),
                title: "CDR signal".into(),
                columns: vec![String::new(), String::new()],
                rows,
            });
        }
    }

    fn piece(&mut self, x: &[C], out: &mut RxOutput) {
        let start = self.buf.len();
        for &v in x {
            let v = clean(v);
            self.power += v.norm_sqr() as f64;
            self.buf.push(v);
        }
        self.n_power += x.len() as u64;
        self.n_in += x.len() as i64;
        // the analogue FM programme in the middle of the hybrid modes (or of a plain FM station while searching)
        let hybrid = self.lay.as_ref().is_some_and(|l| l.spec.inner_khz > 0);
        if self.analog_on && (hybrid || !self.locked) {
            self.a_rs.process(&self.buf[start..], &mut self.a_bb);
            if self.mirror {
                for v in self.a_bb.iter_mut() {
                    *v = v.conj();
                }
            }
            self.a_fm.process(&self.a_bb, &mut self.a_x);
            self.a_de.process_in_place(&mut self.a_x);
            self.a_out.process(&self.a_x, &mut self.a_y);
            self.pcm
                .extend(self.a_y.iter().map(|v| (v * 0.8).clamp(-1.0, 1.0)));
        }
        self.work();
        while self.n_in >= self.next_report {
            self.next_report += (0.25 * RATE) as i64;
            self.report(out);
        }
    }

    fn clear(&mut self) {
        let a = self.analog_on;
        *self = Self::new();
        self.analog_on = a;
    }
}

impl Receiver for CdrReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut i = 0;
        while i < iq.len() {
            let k = (PIECE - self.inbuf.len()).min(iq.len() - i);
            self.inbuf.extend_from_slice(&iq[i..i + k]);
            i += k;
            if self.inbuf.len() == PIECE {
                let b = std::mem::take(&mut self.inbuf);
                self.piece(&b, out);
                self.inbuf = b;
                self.inbuf.clear();
            }
        }
        out.decodes.append(&mut self.out_decodes);
        for l in self.out_log.drain(..) {
            out.text.push(TextOut {
                channel: "log".into(),
                text: l + "\n",
            });
        }
        if !self.pcm.is_empty() {
            push_audio(out, 48_000, 1, &self.pcm);
            self.pcm.clear();
        }
    }

    fn status(&self) -> RxStatus {
        let t = &self.tel;
        let text = if t.state == 0 {
            format!("CDR: searching, level {:.1} dBFS", t.level_db)
        } else {
            format!(
                "CDR: {}, mode {}, spectrum {}, SNR {:.1} dB, {} services, LDPC {} ok {} bad",
                state_text(t.state),
                t.tm,
                t.sm,
                t.snr_db,
                self.svc.len(),
                t.blocks_ok,
                t.blocks_bad
            )
        };
        RxStatus {
            locked: t.state >= 2,
            level_db: t.level_db,
            snr_db: (t.state >= 1).then_some(t.snr_db),
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.clear();
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::bool(
            "analog",
            "Analogue FM programme (hybrid modes)",
            self.analog_on,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "analog" => {
                Param::bool("analog", "", false).kind.check(value)?;
                self.analog_on = value == "true";
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }
}
