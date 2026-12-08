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
use onair_core::Complex32;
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

impl FmRx {
    pub fn new() -> Self {
        let mut side_taps: [Vec<C>; 2] = Default::default();
        for (side, taps) in side_taps.iter_mut().enumerate() {
            *taps = vec![C::new(0.0, 0.0); 32];
            let f0 = (if side == 1 { 1.0 } else { -1.0 }) * 451.0 / FFT_FM as f64;
            let fc = 110.0 / FFT_FM as f64;
            let pi = std::f64::consts::PI;
            let mut sum = 0.0;
            for (k, tap) in taps.iter_mut().enumerate().take(31) {
                let x = k as f64 - FILTER_DELAY as f64;
                let lp = if x == 0.0 {
                    2.0 * fc
                } else {
                    (2.0 * pi * fc * x).sin() / (pi * x)
                };
                let w = 0.54 + 0.46 * (pi * x / 16.0).cos();
                *tap = polar((2.0 * pi * f0 * x) as f32) * (lp * w) as f32;
                sum += lp * w;
            }
            for t in taps.iter_mut() {
                *t /= sum as f32;
            }
        }
        let bw = 0.05f32;
        let damp = std::f32::consts::FRAC_1_SQRT_2;
        let den = 1.0 + 2.0 * damp * bw + bw * bw;
        let mut r = FmRx {
            inp: vec![C::new(0.0, 0.0); SYM_FM * (BLK + 1)],
            side_taps,
            idx: 0,
            shape: window_shape(FFT_FM, CP_FM),
            cps: CpSearch::default(),
            prev_angle: 0.0,
            phase: Complex64::new(1.0, 0.0),
            keep_extra: 0,
            cfo: 0,
            state: 0,
            fft: FftPlanner::new().plan_fft_forward(FFT_FM),
            fft_buf: vec![C::new(0.0, 0.0); FFT_FM],
            sb: vec![C::new(0.0, 0.0); FFT_FM * BLK],
            ph: vec![0.0; FFT_FM * BLK],
            c_freq: vec![0.0; FFT_FM],
            c_phase: vec![0.0; FFT_FM],
            sidx: 0,
            psmi: 1,
            bc: 0,
            cfo_wait: 0,
            alpha: 4.0 * damp * bw / den,
            beta: 4.0 * bw * bw / den,
            samperr: 0,
            angle: 0.0,
            err_l: 0.0,
            err_u: 0.0,
            mer_cnt: 0,
            mer_l: 0.0,
            mer_u: 0.0,
            pm: vec![0.0; 16 * PM_BLOCK],
            started: false,
            vit: Viterbi::default(),
            soft: Vec::new(),
            bits: Vec::new(),
            ber: 0.0,
            syncs: 0,
            p1_frames: 0,
            p1_bad: 0,
            bad_run: 0,
            last_bc: -1,
            constel: Vec::new(),
            px: Default::default(),
        };
        r.reset();
        r
    }

    pub fn reset(&mut self) {
        self.idx = 0;
        self.prev_angle = 0.0;
        self.phase = Complex64::new(1.0, 0.0);
        self.keep_extra = 0;
        self.cfo = 0;
        self.state = 0;
        self.c_freq.fill(0.0);
        self.c_phase.fill(0.0);
        self.sidx = 0;
        self.psmi = 1;
        self.bc = 0;
        self.cfo_wait = 0;
        self.samperr = 0;
        self.angle = 0.0;
        self.err_l = 0.0;
        self.err_u = 0.0;
        self.mer_cnt = 0;
        self.mer_l = 0.0;
        self.mer_u = 0.0;
        self.started = false;
        self.ber = 0.0;
        self.bad_run = 0;
        self.last_bc = -1;
        self.constel.clear();
        for x in &mut self.px {
            x.dei.reset(P3_LEN_MP3);
            x.started = false;
        }
    }

    pub fn state(&self) -> i32 {
        self.state
    }

    pub fn stats(&self) -> L1Stats {
        L1Stats {
            state: self.state,
            cfo_hz: (self.prev_angle - 2.0 * PI * self.cfo as f32) as f64 * RATE_FM
                / (2.0 * std::f64::consts::PI * FFT_FM as f64),
            mer_lower: self.mer_l,
            mer_upper: self.mer_u,
            ber: self.ber,
            mode: if self.state == 2 { self.psmi } else { -1 },
            bc: self.last_bc,
            syncs: self.syncs,
            p1_frames: self.p1_frames,
            p1_bad: self.p1_bad,
            constel: self.constel.clone(),
        }
    }

    /// Samples at 744187.5 Hz, the RF spectrum.
    pub fn feed(&mut self, x: &[C], sink: &mut dyn L1Sink) {
        let size = SYM_FM * (BLK + 1);
        for &v in x {
            self.inp[self.idx] = finite(v).conj();
            self.idx += 1;
            if self.idx >= size {
                self.acquire(sink);
            }
        }
    }

    #[inline]
    fn si(k: usize, n: usize) -> usize {
        k * BLK + n
    }

    fn acquire(&mut self, sink: &mut dyn L1Sink) {
        let fftcp = SYM_FM as i32;
        let mut ang: f32;
        let mut se: i32;
        if self.state == 2 {
            se = fftcp / 2 + self.samperr;
            self.samperr = 0;
            let diff = -self.angle;
            self.angle = 0.0;
            ang = self.prev_angle + diff;
            self.prev_angle = ang;
        } else {
            let (sl, bl, ql) = self.cps.run(
                &self.inp,
                FFT_FM,
                CP_FM,
                BLK,
                &self.side_taps[0],
                &self.shape,
            );
            let (su, bu, qu) = self.cps.run(
                &self.inp,
                FFT_FM,
                CP_FM,
                BLK,
                &self.side_taps[1],
                &self.shape,
            );
            let (s, best) = if ql >= qu { (sl, bl) } else { (su, bu) };
            se = s as i32;
            let diff = (best * polar(-self.prev_angle)).arg();
            let factor = if self.prev_angle != 0.0 { 0.25 } else { 1.0 };
            ang = self.prev_angle + diff * factor;
            if !ang.is_finite() {
                ang = 0.0;
            }
            self.prev_angle = ang;
            if self.state == 0 {
                self.state = 1;
            }
        }
        se = se.clamp(0, fftcp);
        self.sync_adjust(fftcp / 2 - se);
        ang -= 2.0 * PI * self.cfo as f32;
        self.phase *= polar64(-((fftcp / 2 - se) as f64) * ang as f64 / FFT_FM as f64);
        let inc = polar64(ang as f64 / FFT_FM as f64);
        let se = se as usize;
        for i in 0..BLK {
            for j in 0..SYM_FM {
                let s = c32(self.phase) * self.inp[i * SYM_FM + j + se];
                if j < CP_FM {
                    self.fft_buf[j] = s * self.shape[j];
                } else if j < FFT_FM {
                    self.fft_buf[j] = s;
                } else {
                    self.fft_buf[j - FFT_FM] += s * self.shape[j];
                }
                self.phase *= inc;
            }
            let n = self.phase.norm();
            self.phase = if n > 0.0 && n.is_finite() {
                self.phase / n
            } else {
                Complex64::new(1.0, 0.0)
            };
            self.fft.process(&mut self.fft_buf);
            for k in 0..FFT_FM {
                self.sb[Self::si(k, self.sidx)] = self.fft_buf[(k + FFT_FM / 2) % FFT_FM];
            }
            self.sidx += 1;
            if self.sidx == BLK {
                self.sidx = 0;
                self.sync_process(sink);
            }
        }
        let size = SYM_FM * (BLK + 1);
        let keep = ((fftcp + (fftcp / 2 - se as i32)) as usize + self.keep_extra).min(size);
        self.keep_extra = 0;
        self.inp.copy_within(self.idx - keep..self.idx, 0);
        self.idx = keep;
    }

    fn sync_adjust(&mut self, adj: i32) {
        for i in 0..14 * PW + 1 {
            let k = LB_START + i;
            self.c_phase[k] -=
                adj as f32 * (k as f32 - (FFT_FM / 2) as f32) * 2.0 * PI / FFT_FM as f32;
            let k = UB_END - i;
            self.c_phase[k] -=
                adj as f32 * (k as f32 - (FFT_FM / 2) as f32) * 2.0 * PI / FFT_FM as f32;
        }
    }

    fn adjust_ref(&mut self, r: usize, c: i32) {
        const SYNC: [i8; 32] = [
            -1, 1, -1, -1, -1, 1, 1, 0, 1, -1, 0, 0, 0, -1, -1, 0, 0, 0, 0, 0, -1, 1, -1, 0, 0, 0,
            0, 0, 0, 0, 0, -1,
        ];
        let cfo_freq = 2.0 * PI * c as f32 * CP_FM as f32 / FFT_FM as f32;
        let mut cp = self.c_phase[r];
        let mut cf = self.c_freq[r];
        for n in 0..BLK {
            let v = self.sb[Self::si(r, n)];
            let mut err = (v * v * polar(-2.0 * cp)).arg() * 0.5;
            if !err.is_finite() {
                err = 0.0;
            }
            self.ph[Self::si(r, n)] = cp;
            self.sb[Self::si(r, n)] = v * polar(-cp);
            cf += self.beta * err;
            cf = cf.clamp(-0.5, 0.5);
            cp += cf + cfo_freq + self.alpha * err;
            if cp > PI {
                cp -= 2.0 * PI;
            }
            if cp < -PI {
                cp += 2.0 * PI;
            }
            if !cp.is_finite() {
                cp = 0.0;
            }
        }
        let x: f32 = (0..BLK)
            .map(|n| self.sb[Self::si(r, n)].re * SYNC[n] as f32)
            .sum();
        if x < 0.0 {
            for n in 0..BLK {
                self.ph[Self::si(r, n)] += PI;
                self.sb[Self::si(r, n)] = -self.sb[Self::si(r, n)];
            }
            cp += PI;
        }
        self.c_phase[r] = cp;
        self.c_freq[r] = cf;
    }

    fn reset_ref(&mut self, r: usize) {
        for n in 0..BLK {
            let i = Self::si(r, n);
            self.sb[i] *= polar(self.ph[i]);
        }
    }

    fn needle_for(rsid: usize) -> [i8; 32] {
        let mut nd: [i8; 32] = [
            0, 1, 0, 0, 0, 1, 1, -1, 1, 0, 0, 0, -1, 0, 0, -1, -1, -1, -1, -1, 0, 1, 0, -1, -1, -1,
            -1, -1, -1, -1, -1, 0,
        ];
        nd[10] = (rsid >> 1) as i8;
        nd[11] = ((rsid >> 1) ^ (rsid & 1)) as i8;
        nd
    }

    fn decode_ref(&self, r: usize, rsid: usize) -> Option<(usize, usize)> {
        let nd = Self::needle_for(rsid);
        for (n, &want) in nd.iter().enumerate().take(BLK) {
            let b = (self.sb[Self::si(r, n)].re > 0.0) as i8;
            if want >= 0 && want != b {
                return None;
            }
        }
        let mut d = [0usize; 32];
        let mut prev = 0;
        for (n, dn) in d.iter_mut().enumerate() {
            let b = (self.sb[Self::si(r, n)].re > 0.0) as usize;
            *dn = b ^ prev;
            prev = b;
        }
        let bc = (d[16] << 3) | (d[17] << 2) | (d[18] << 1) | d[19];
        let psmi = (d[25] << 5) | (d[26] << 4) | (d[27] << 3) | (d[28] << 2) | (d[29] << 1) | d[30];
        Some((bc, psmi))
    }

    fn find_ref(&self, r: usize, rsid: usize) -> Option<usize> {
        let nd = Self::needle_for(rsid);
        let mut d = [0u8; 32];
        for (n, dn) in d.iter_mut().enumerate() {
            *dn = (self.sb[Self::si(r, n)].re > 0.0) as u8;
        }
        if let Some(m) = fuzzy_match(&nd, &d) {
            return Some(m);
        }
        for v in &mut d {
            *v ^= 1;
        }
        fuzzy_match(&nd, &d)
    }

    fn smag(&self, r: usize) -> f32 {
        (0..BLK)
            .map(|n| self.sb[Self::si(r, n)].re.abs())
            .sum::<f32>()
            / BLK as f32
    }

    fn adjust_data(&mut self, lower: usize, upper: usize) {
        let s0 = self.smag(lower);
        let s19 = self.smag(upper);
        for n in 0..BLK {
            let up = polar(self.ph[Self::si(upper, n)]);
            let lo = polar(self.ph[Self::si(lower, n)]);
            for k in 1..PW {
                let den = up * (k as f32 * s19) + lo * ((PW - k) as f32 * s0);
                let cc = C::new(PW as f32, PW as f32) / den;
                let i = Self::si(lower + k, n);
                self.sb[i] = finite(self.sb[i] * cc);
            }
        }
    }

    fn detect_cfo(&mut self) {
        for c in -2 * PW as i32..2 * PW as i32 {
            let mut cnt = [0i32; 32];
            for i in 0..=10usize {
                let r = (c + (LB_START + i * PW) as i32) as usize;
                self.adjust_ref(r, c);
                let off = self.find_ref(r, (MIDDLE_REF - i) & 3);
                self.reset_ref(r);
                if let Some(o) = off {
                    cnt[o] += 1;
                }
                let r = (c + (UB_END - i * PW) as i32) as usize;
                self.adjust_ref(r, c);
                let off = self.find_ref(r, (MIDDLE_REF - i) & 3);
                self.reset_ref(r);
                if let Some(o) = off {
                    cnt[o] += 1;
                }
            }
            let mut best = None;
            let mut best_cnt = 0;
            for (o, &n) in cnt.iter().enumerate() {
                if n > best_cnt {
                    best = Some(o);
                    best_cnt = n;
                }
            }
            if let Some(b) = best
                && best_cnt >= 3
            {
                self.keep_extra = ((BLK - b) % BLK) * SYM_FM;
                self.cfo += c;
                self.cfo_wait = 8;
                break;
            }
        }
    }

    fn sync_process(&mut self, sink: &mut dyn L1Sink) {
        let ppb = match compat(self.psmi) {
            2 => 11,
            3 => 12,
            5 | 6 | 11 => 14,
            _ => 10,
        };
        let mut i = 0;
        while i < ppb * PW + 1 {
            self.adjust_ref(LB_START + i, 0);
            self.adjust_ref(UB_END - i, 0);
            i += PW;
        }
        if self.state == 1 {
            let mut good = 0;
            let mut seen_bc = [0; 16];
            let mut seen_psmi = [0; 64];
            for i in 0..=ppb {
                for r in [LB_START + i * PW, UB_END - i * PW] {
                    if let Some((b, p)) = self.decode_ref(r, (MIDDLE_REF - i) & 3) {
                        good += 1;
                        seen_bc[b] += 1;
                        seen_psmi[p] += 1;
                    }
                }
            }
            if good >= 4 {
                let mb = (0..16).rfind(|&b| seen_bc[b] > good / 2);
                let mp = (0..64).rfind(|&p| seen_psmi[p] > good / 2);
                if let (Some(mb), Some(mp)) = (mb, mp) {
                    self.bc = mb;
                    self.psmi = mp as i32;
                    self.state = 2;
                    self.syncs += 1;
                    self.started = false;
                    self.bad_run = 0;
                    let fl = if compat(self.psmi) == 2 {
                        P3_LEN_MP2
                    } else {
                        P3_LEN_MP3
                    };
                    for x in &mut self.px {
                        x.dei.reset(fl);
                        x.started = false;
                    }
                    sink.block_sync();
                }
            } else if self.cfo_wait == 0 {
                self.detect_cfo();
            } else {
                self.cfo_wait -= 1;
            }
        }
        if self.state != 2 {
            return;
        }
        // channel estimate between the references, sample clock and frequency tracking
        let (mut se, mut ang, mut sxy, mut sx2) = (0f32, 0f32, 0f32, 0f32);
        let mut i = 0;
        while i < ppb * PW {
            self.adjust_data(LB_START + i, LB_START + i + PW);
            self.adjust_data(UB_END - i - PW, UB_END - i);
            se += phase_diff(
                self.ph[Self::si(LB_START + i, 0)],
                self.ph[Self::si(LB_START + i + PW, 0)],
            );
            se += phase_diff(
                self.ph[Self::si(UB_END - i - PW, 0)],
                self.ph[Self::si(UB_END - i, 0)],
            );
            i += PW;
        }
        se = se / (ppb * 2) as f32 * FFT_FM as f32 / PW as f32 / (2.0 * PI);
        let mut i = 0;
        while i < ppb * PW + 1 {
            for k in [LB_START + i, UB_END - i] {
                let x = k as f32 - (FFT_FM / 2) as f32;
                let y = self.c_freq[k];
                ang += y;
                sxy += x * y;
                sx2 += x * x;
            }
            i += PW;
        }
        se -= (sxy / sx2) * FFT_FM as f32 / (2.0 * PI) * BLK as f32;
        self.samperr = if se.is_finite() {
            (se.round() as i32).clamp(-(SYM_FM as i32) / 2, SYM_FM as i32 / 2)
        } else {
            0
        };
        ang /= ((ppb + 1) * 2) as f32;
        if !ang.is_finite() {
            ang = 0.0;
        }
        self.angle = ang;
        let mut i = 0;
        while i < ppb * PW + 1 {
            self.c_freq[LB_START + i] -= ang;
            self.c_freq[UB_END - i] -= ang;
            i += PW;
        }
        // modulation error of the primary main data subcarriers
        let hard = |c: C| {
            C::new(
                if c.re >= 0.0 { 1.0 } else { -1.0 },
                if c.im >= 0.0 { 1.0 } else { -1.0 },
            )
        };
        let (mut e_l, mut e_u) = (0f32, 0f32);
        for n in 0..BLK {
            let mut i = 0;
            while i < PM_PART * PW {
                for j in 1..PW {
                    let c = self.sb[Self::si(LB_START + i + j, n)];
                    e_l += (hard(c) - c).norm_sqr();
                    let c = self.sb[Self::si(UB_END - i - PW + j, n)];
                    e_u += (hard(c) - c).norm_sqr();
                }
                i += PW;
            }
        }
        self.err_l += e_l;
        self.err_u += e_u;
        let sig_blk = 2.0 * BLK as f32 * PM_PART as f32 * 18.0;
        self.mer_cnt += 1;
        if self.mer_cnt == 4 {
            self.mer_l = 10.0 * (sig_blk * 4.0 / self.err_l.max(1e-9)).log10();
            self.mer_u = 10.0 * (sig_blk * 4.0 / self.err_u.max(1e-9)).log10();
            self.mer_cnt = 0;
            self.err_l = 0.0;
            self.err_u = 0.0;
        }
        let mult = |e: f32| {
            let m = sig_blk / e.max(1e-9) * 10.0;
            if m.is_finite() {
                m.clamp(1.0, 127.0)
            } else {
                1.0
            }
        };
        let mult_l = mult(e_l);
        let mult_u = mult(e_u);
        let bc = self.bc;
        let mut o = bc * PM_BLOCK;
        for n in 0..BLK {
            let mut i = LB_START;
            while i < LB_START + PM_PART * PW {
                for j in 1..PW {
                    let c = self.sb[Self::si(i + j, n)];
                    self.pm[o] = clamp1(c.re) * mult_l;
                    self.pm[o + 1] = clamp1(c.im) * mult_l;
                    o += 2;
                }
                i += PW;
            }
            let mut i = UB_END - PM_PART * PW;
            while i < UB_END {
                for j in 1..PW {
                    let c = self.sb[Self::si(i + j, n)];
                    self.pm[o] = clamp1(c.re) * mult_u;
                    self.pm[o + 1] = clamp1(c.im) * mult_u;
                    o += 2;
                }
                i += PW;
            }
        }
        self.constel.clear();
        for n in (0..BLK).step_by(8) {
            let mut i = 0;
            while i < PM_PART * PW {
                let mut j = 1;
                while j < PW {
                    self.constel.push(self.sb[Self::si(LB_START + i + j, n)]);
                    self.constel
                        .push(self.sb[Self::si(UB_END - PM_PART * PW + i + j, n)]);
                    j += 3;
                }
                i += PW;
            }
        }
        // the extended partitions (MP2: one per side, MP3: two, MP11: four in two channels)
        let cm = compat(self.psmi);
        if cm == 2 || cm == 3 || cm == 11 {
            let np = if cm == 2 { 1 } else { 2 };
            let chans = if cm == 11 { 2 } else { 1 };
            for ch in 0..chans {
                let mut xb = std::mem::take(&mut self.px[ch].blk);
                xb.clear();
                let first = PM_PART + ch * 2;
                for n in 0..BLK {
                    for p in first..first + np {
                        for j in 1..PW {
                            let c = self.sb[Self::si(LB_START + p * PW + j, n)];
                            xb.push(clamp1(c.re) * mult_l);
                            xb.push(clamp1(c.im) * mult_l);
                        }
                    }
                    for p in (first..first + np).rev() {
                        for j in 1..PW {
                            let c = self.sb[Self::si(UB_END - (p + 1) * PW + j, n)];
                            xb.push(clamp1(c.re) * mult_u);
                            xb.push(clamp1(c.im) * mult_u);
                        }
                    }
                }
                self.px[ch].blk = xb;
                self.decode_px(ch, if cm == 2 { P3_LEN_MP2 } else { P3_LEN_MP3 }, sink);
            }
        }
        self.last_bc = bc as i32;
        self.decode_pids(sink);
        if bc == 0 {
            self.started = true;
        }
        if self.started && bc == 15 {
            self.decode_p1(sink);
        }
        if self.state == 2 {
            self.bc = (self.bc + 1) % 16;
        }
    }

    fn decode_px(&mut self, ch: usize, frame_len: usize, sink: &mut dyn L1Sink) {
        let bc = self.bc;
        let x = &mut self.px[ch];
        if x.dei.frame_len() != frame_len {
            x.dei.reset(frame_len);
            x.started = false;
        }
        if bc.is_multiple_of(2) {
            x.started = true;
        }
        if !x.started {
            return;
        }
        x.buf.resize(frame_len * 2, 0.0);
        let off = frame_len * (bc % 2);
        let n = x.blk.len().min(frame_len);
        x.buf[off..off + n].copy_from_slice(&x.blk[..n]);
        if bc.is_multiple_of(2) {
            return;
        }
        if !x.dei.push(&x.buf, &mut self.soft) {
            return;
        }
        self.bits.clear();
        self.bits.resize(frame_len, 0);
        self.vit.decode(&CODE_FM, &self.soft, &mut self.bits);
        scramble(&mut self.bits);
        sink.transfer(&self.bits, 1 + ch);
    }

    fn decode_pids(&mut self, sink: &mut dyn L1Sink) {
        let pos = fm_pids_pos();
        let blk = &self.pm[self.bc * PM_BLOCK..(self.bc + 1) * PM_BLOCK];
        self.soft.clear();
        self.soft.resize(PIDS_LEN * 3, 0.0);
        let mut out = 0;
        for &p in pos.iter().take(PIDS_ENC_FM) {
            self.soft[out] = blk[p as usize];
            out += 1;
            if out % 6 == 5 {
                self.soft[out] = 0.0;
                out += 1;
            }
        }
        self.bits.clear();
        self.bits.resize(PIDS_LEN, 0);
        self.vit.decode(&CODE_FM, &self.soft, &mut self.bits);
        scramble(&mut self.bits);
        sink.pids(&self.bits);
    }

    fn decode_p1(&mut self, sink: &mut dyn L1Sink) {
        let pos = fm_p1_pos();
        self.soft.clear();
        self.soft.resize(P1_LEN_FM * 3, 0.0);
        let mut out = 0;
        for &p in pos {
            self.soft[out] = self.pm[p as usize];
            out += 1;
            if out % 6 == 5 {
                self.soft[out] = 0.0;
                out += 1;
            }
        }
        self.bits.clear();
        self.bits.resize(P1_LEN_FM, 0);
        self.vit.decode(&CODE_FM, &self.soft, &mut self.bits);
        let (e, cnt) = reencode_errors(&CODE_FM, &self.soft, &self.bits);
        self.ber = if cnt > 0 { e as f64 / cnt as f64 } else { 0.0 };
        scramble(&mut self.bits);
        self.p1_frames += 1;
        if !sink.transfer(&self.bits, 0) {
            self.p1_bad += 1;
            self.bad_run += 1;
            if self.bad_run >= 2 {
                self.state = 0;
                self.bad_run = 0;
            }
        } else {
            self.bad_run = 0;
        }
    }
}

// ================================================================ AM receiver

const CENTER_AM: usize = FFT_AM / 2;
const REF_AM: usize = 1;
const PIDS_INNER: usize = 27;
const PIDS_OUTER: usize = 53;
const INNER_START: usize = 2;
const MIDDLE_START: usize = 28;
const OUTER_START: usize = 57;
const MAX_AM: usize = 81;

fn taps_ma3() -> Vec<C> {
    let mut v = vec![C::new(-1.0 / 31.0, 0.0); 32];
    v[31] = C::new(0.0, 0.0);
    v[FILTER_DELAY] += C::new(1.0, 0.0);
    v
}

pub struct AmRx {
    taps: Vec<f32>,
    taps_hyb: Vec<C>,
    taps_ma3: Vec<C>,
    inp: Vec<C>,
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
    sidx: usize,
    psmi: i32,
    bc: usize,
    rdbi: u8,
    cfo_wait: i32,
    history: u32,
    wide_cp: bool,
    cp_blocks: i32,
    ang_f: [f32; 2],
    valid_age: i32,
    pn_corr: Vec<C>,
    pn_lp: Vec<C>,
    pn_ph: Vec<f32>,
    dr_cum: f64,
    dr_e0: f64,
    ppm_out: f64,
    dr_blocks: i32,
    dr_have: bool,
    ppm_new: bool,
    samperr: i32,
    slope: f32,
    constel: Vec<C>,
    pl: Vec<f32>,
    pu: Vec<f32>,
    ss: Vec<f32>,
    tt: Vec<f32>,
    ss6: Vec<f32>,
    tt6: Vec<f32>,
    ml_hist: Vec<Vec<f32>>,
    mu_hist: Vec<Vec<f32>>,
    eml_hist: Vec<Vec<f32>>,
    emu_hist: Vec<Vec<f32>>,
    vit: Viterbi,
    soft: Vec<f32>,
    cw: Vec<f32>,
    bits: Vec<u8>,
    ber: f64,
    mer: f32,
    mer_acc: f32,
    mer_n: i32,
    syncs: u64,
    p1_frames: u64,
    p1_bad: u64,
    bad_run: i32,
    last_bc: i32,
    ring: Vec<C>,
    rpos: usize,
    dphase: usize,
}

impl Default for AmRx {
    fn default() -> Self {
        Self::new()
    }
}

impl AmRx {
    pub fn new() -> Self {
        // decimation by 16: a Kaiser windowed sinc, passband 16 kHz, stopband from 30 kHz
        let taps = crate::util::kaiser_lowpass(256, 23000.0 / RATE_FM, 7.0);
        let n_el = 8 * 32 * AM_COLS;
        let mut r = AmRx {
            ring: vec![C::new(0.0, 0.0); taps.len() * 2],
            taps,
            taps_hyb: TAPS_AM.iter().map(|&t| C::new(t, 0.0)).collect(),
            taps_ma3: taps_ma3(),
            inp: vec![C::new(0.0, 0.0); SYM_AM * (BLK + 1)],
            idx: 0,
            shape: window_shape(FFT_AM, CP_AM),
            cps: CpSearch::default(),
            prev_angle: 0.0,
            phase: Complex64::new(1.0, 0.0),
            keep_extra: 0,
            cfo: 0,
            state: 0,
            fft: FftPlanner::new().plan_fft_forward(FFT_AM),
            fft_buf: vec![C::new(0.0, 0.0); FFT_AM],
            sb: vec![C::new(0.0, 0.0); FFT_AM * BLK],
            sidx: 0,
            psmi: 1,
            bc: 0,
            rdbi: 0,
            cfo_wait: 0,
            history: 0,
            wide_cp: false,
            cp_blocks: 0,
            ang_f: [0.0; 2],
            valid_age: 99,
            pn_corr: Vec::new(),
            pn_lp: Vec::new(),
            pn_ph: Vec::new(),
            dr_cum: 0.0,
            dr_e0: 0.0,
            ppm_out: 0.0,
            dr_blocks: 0,
            dr_have: false,
            ppm_new: false,
            samperr: 0,
            slope: 0.0,
            constel: Vec::new(),
            pl: vec![0.0; n_el * 6],
            pu: vec![0.0; n_el * 6],
            ss: vec![0.0; n_el * 4],
            tt: vec![0.0; n_el * 2],
            ss6: vec![0.0; n_el * 6],
            tt6: vec![0.0; n_el * 6],
            ml_hist: Vec::new(),
            mu_hist: Vec::new(),
            eml_hist: Vec::new(),
            emu_hist: Vec::new(),
            vit: Viterbi::default(),
            soft: Vec::new(),
            cw: Vec::new(),
            bits: Vec::new(),
            ber: 0.0,
            mer: 0.0,
            mer_acc: 0.0,
            mer_n: 0,
            syncs: 0,
            p1_frames: 0,
            p1_bad: 0,
            bad_run: 0,
            last_bc: -1,
            rpos: 0,
            dphase: 0,
        };
        r.reset();
        r
    }

    pub fn reset(&mut self) {
        self.idx = 0;
        self.prev_angle = 0.0;
        self.phase = Complex64::new(1.0, 0.0);
        self.keep_extra = 0;
        self.cfo = 0;
        self.state = 0;
        self.slope = 0.0;
        self.sidx = 0;
        self.psmi = 1;
        self.bc = 0;
        self.rdbi = 0;
        self.cfo_wait = 0;
        self.history = 0;
        self.samperr = 0;
        self.wide_cp = false;
        self.cp_blocks = 0;
        self.ang_f = [0.0; 2];
        self.valid_age = 99;
        self.dr_cum = 0.0;
        self.dr_e0 = 0.0;
        self.dr_blocks = 0;
        self.dr_have = false;
        self.ppm_new = false;
        self.ml_hist.clear();
        self.mu_hist.clear();
        self.eml_hist.clear();
        self.emu_hist.clear();
        self.ber = 0.0;
        self.mer = 0.0;
        self.mer_acc = 0.0;
        self.mer_n = 0;
        self.bad_run = 0;
        self.last_bc = -1;
        self.ring.fill(C::new(0.0, 0.0));
        self.rpos = 0;
        self.dphase = 0;
    }

    pub fn state(&self) -> i32 {
        self.state
    }

    /// A new measurement of the sample clock error left in the input (positive: too many samples).
    pub fn clock_ppm(&mut self) -> Option<f64> {
        if !self.ppm_new || self.state != 2 {
            return None;
        }
        self.ppm_new = false;
        Some(self.ppm_out)
    }

    pub fn stats(&self) -> L1Stats {
        L1Stats {
            state: self.state,
            cfo_hz: -((self.prev_angle - 2.0 * PI * self.cfo as f32) as f64 / FFT_AM as f64
                - self.slope as f64)
                * RATE_AM
                / (2.0 * std::f64::consts::PI),
            mer_lower: self.mer,
            mer_upper: self.mer,
            ber: self.ber,
            mode: if self.state == 2 { self.psmi } else { -1 },
            bc: self.last_bc,
            syncs: self.syncs,
            p1_frames: self.p1_frames,
            p1_bad: self.p1_bad,
            constel: self.constel.clone(),
        }
    }

    /// Samples at 744187.5 Hz; decimated by 16 inside.
    pub fn feed(&mut self, x: &[C], sink: &mut dyn L1Sink) {
        let l = self.taps.len();
        let size = SYM_AM * (BLK + 1);
        for &v in x {
            let v = finite(v);
            self.ring[self.rpos] = v;
            self.ring[self.rpos + l] = v;
            self.rpos = (self.rpos + 1) % l;
            self.dphase += 1;
            if self.dphase < 16 {
                continue;
            }
            self.dphase = 0;
            let hp = &self.ring[self.rpos..self.rpos + l];
            let (mut re, mut im) = (0f32, 0f32);
            for (t, s) in self.taps.iter().zip(hp) {
                re += t * s.re;
                im += t * s.im;
            }
            self.inp[self.idx] = C::new(re, im);
            self.idx += 1;
            if self.idx >= size {
                self.acquire(sink);
            }
        }
    }

    #[inline]
    fn si(k: usize, n: usize) -> usize {
        k * BLK + n
    }

    fn acquire(&mut self, sink: &mut dyn L1Sink) {
        let fftcp = SYM_AM as i32;
        let off = (FFT_AM - CP_AM) / 2;
        let mut ang: f32;
        let mut se: i32;
        if self.state == 2 {
            se = fftcp / 2 + self.samperr;
            self.samperr = 0;
            ang = self.prev_angle;
        } else {
            // hybrid (MA1) or all-digital (MA3): the two prefix filters take turns, 10 blocks each, until block sync
            self.cp_blocks += 1;
            if self.cp_blocks > 10 && (self.valid_age >= 3 || self.cp_blocks > 30) {
                self.ang_f[self.wide_cp as usize] = self.prev_angle;
                self.cp_blocks = 0;
                self.wide_cp = !self.wide_cp;
                self.prev_angle = self.ang_f[self.wide_cp as usize];
            }
            let taps = if self.wide_cp {
                &self.taps_ma3
            } else {
                &self.taps_hyb
            };
            let (s, best, _) = self
                .cps
                .run(&self.inp, FFT_AM, CP_AM, BLK, taps, &self.shape);
            se = s as i32;
            let diff = (best * polar(-self.prev_angle)).arg();
            let factor = if self.prev_angle != 0.0 { 0.25 } else { 1.0 };
            ang = self.prev_angle + diff * factor;
            if !ang.is_finite() {
                ang = 0.0;
            }
            self.prev_angle = ang;
            if self.state == 0 {
                self.state = 1;
            }
        }
        se = se.clamp(0, fftcp);
        ang -= 2.0 * PI * self.cfo as f32;
        self.phase *= polar64(-((fftcp / 2 - se) as f64) * ang as f64 / FFT_AM as f64);
        let mut inc = polar64(ang as f64 / FFT_AM as f64);
        let seu = se as usize;
        self.carrier_wander(seu, inc);
        // the analog carrier gives the phase and the fine frequency (nrsc5 acquire.c, AM)
        {
            let (mut y, mut sy, mut sxy, mut sx2) = (0f32, 0f32, 0f32, 0f32);
            let mut last_c = C::new(1.0, 0.0);
            let mut tp = self.phase;
            let mut mag = vec![0f32; FFT_AM];
            for i in 0..BLK {
                self.symbol_fft(i, seu, &mut tp, inc, off);
                let x = fftcp as f32 * (i as f32 - (BLK - 1) as f32 / 2.0);
                let c = self.fft_buf[(CENTER_AM + FFT_AM / 2) % FFT_AM];
                if i == 0 {
                    y = c.arg();
                } else {
                    y += (c / last_c).arg();
                }
                if !y.is_finite() {
                    y = 0.0;
                }
                last_c = c;
                sy += y;
                sxy += x * y;
                sx2 += x * x;
                if self.state != 2 {
                    for (j, m) in mag
                        .iter_mut()
                        .enumerate()
                        .take(CENTER_AM + PIDS_OUTER + 1)
                        .skip(CENTER_AM - PIDS_OUTER)
                    {
                        *m += self.fft_buf[(j + FFT_AM / 2) % FFT_AM].norm();
                    }
                }
            }
            if self.state != 2 {
                let mut mi = CENTER_AM;
                for j in CENTER_AM - PIDS_OUTER..=CENTER_AM + PIDS_OUTER {
                    if mag[j] > mag[mi] {
                        mi = j;
                    }
                }
                self.cfo += mi as i32 - CENTER_AM as i32;
                self.cfo = self.cfo.clamp(-(FFT_AM as i32), FFT_AM as i32);
            }
            self.slope = sxy / sx2;
            if !self.slope.is_finite() {
                self.slope = 0.0;
            }
            inc *= polar64(-(self.slope as f64));
            if self.state == 2 && self.slope.abs() < 0.02 {
                self.prev_angle -= 0.3 * self.slope * FFT_AM as f32;
            }
            self.phase *=
                polar64((-sy / BLK as f32 + self.slope * BLK as f32 * fftcp as f32 / 2.0) as f64);
        }
        for i in 0..BLK {
            let mut ph = self.phase;
            self.symbol_fft(i, seu, &mut ph, inc, off);
            self.phase = ph;
            for k in 0..FFT_AM {
                self.sb[Self::si(k, self.sidx)] = self.fft_buf[(k + FFT_AM / 2) % FFT_AM];
            }
            self.sidx += 1;
            if self.sidx == BLK {
                self.sidx = 0;
                self.sync_process(sink);
            }
        }
        let size = SYM_AM * (BLK + 1);
        let keep = ((fftcp + (fftcp / 2 - se)) as usize + self.keep_extra).min(size);
        self.keep_extra = 0;
        self.inp.copy_within(self.idx - keep..self.idx, 0);
        self.idx = keep;
    }

    /// The oscillator's phase noise: the carrier's phase sample by sample (a zero-phase 40 Hz low-pass), less its straight line, is
    /// taken out of every sample.
    fn carrier_wander(&mut self, se: usize, inc: Complex64) {
        let l = BLK * SYM_AM;
        self.pn_lp.resize(l, C::new(0.0, 0.0));
        self.pn_corr.resize(l, C::new(0.0, 0.0));
        let mut ph = self.phase;
        for n in 0..l {
            self.pn_lp[n] = c32(ph) * self.inp[n + se];
            ph *= inc;
            if n & 255 == 255 {
                let m = ph.norm();
                ph = if m > 0.0 && m.is_finite() {
                    ph / m
                } else {
                    Complex64::new(1.0, 0.0)
                };
            }
        }
        let a = (1.0 - (-2.0 * std::f64::consts::PI * 40.0 / RATE_AM).exp()) as f32;
        let mut z = self.pn_lp[0];
        for n in 0..l {
            z += (self.pn_lp[n] - z) * a;
            self.pn_lp[n] = z;
        }
        for n in (0..l).rev() {
            z += (self.pn_lp[n] - z) * a;
            self.pn_lp[n] = z;
        }
        let mut y = self.pn_lp[0].arg() as f64;
        let (mut sx, mut sy, mut sxx, mut sxy) = (0f64, 0f64, 0f64, 0f64);
        self.pn_ph.resize(l, 0.0);
        for n in 0..l {
            if n > 0 {
                y += (self.pn_lp[n] * self.pn_lp[n - 1].conj()).arg() as f64;
            }
            self.pn_ph[n] = y as f32;
            let x = n as f64;
            sx += x;
            sy += y;
            sxx += x * x;
            sxy += x * y;
        }
        let nn = l as f64;
        let b = (nn * sxy - sx * sy) / (nn * sxx - sx * sx);
        let a0 = (sy - b * sx) / nn;
        let ok = b.is_finite() && a0.is_finite();
        for n in 0..l {
            self.pn_corr[n] = if ok {
                finite(polar(-(self.pn_ph[n] as f64 - (a0 + b * n as f64)) as f32))
            } else {
                C::new(1.0, 0.0)
            };
        }
    }

    fn symbol_fft(&mut self, i: usize, se: usize, ph: &mut Complex64, inc: Complex64, off: usize) {
        let have_pc = self.pn_corr.len() == BLK * SYM_AM;
        for j in 0..SYM_AM {
            let mut s = c32(*ph) * self.inp[i * SYM_AM + j + se];
            if have_pc {
                s *= self.pn_corr[i * SYM_AM + j];
            }
            let d = (j + off) % FFT_AM;
            if j < CP_AM {
                self.fft_buf[d] = s * self.shape[j];
            } else if j < FFT_AM {
                self.fft_buf[d] = s;
            } else {
                self.fft_buf[d] += s * self.shape[j];
            }
            *ph *= inc;
        }
        let m = ph.norm();
        *ph = if m > 0.0 && m.is_finite() {
            *ph / m
        } else {
            Complex64::new(1.0, 0.0)
        };
        self.fft.process(&mut self.fft_buf);
    }

    fn find_block(&mut self, r: usize) -> Option<u32> {
        const ND: [i8; 32] = [
            0, 1, 1, 0, 0, 1, 0, -1, -1, 1, -1, -1, -1, -1, 0, -1, -1, -1, -1, -1, -1, 1, 1, -1,
            -1, -1, -1, -1, -1, -1, -1, -1,
        ];
        let mut d = [0u8; 32];
        for n in 0..BLK {
            d[n] = (self.sb[Self::si(r, n)].im > 0.0) as u8;
            if ND[n] >= 0 && d[n] != ND[n] as u8 {
                return None;
            }
        }
        if d[7] ^ d[8] != 0
            || d[10] ^ d[11] ^ d[12] ^ d[13] != 0
            || d[15] ^ d[16] ^ d[17] ^ d[18] ^ d[19] ^ d[20] != 0
            || d[23..32].iter().fold(0, |a, &b| a ^ b) != 0
        {
            return None;
        }
        let b = ((d[17] as u32) << 2) | ((d[18] as u32) << 1) | d[19] as u32;
        if b == 0 {
            self.psmi = ((d[26] as i32) << 4)
                | ((d[27] as i32) << 3)
                | ((d[28] as i32) << 2)
                | ((d[29] as i32) << 1)
                | d[30] as i32;
            self.rdbi = d[15];
        }
        Some(b)
    }

    fn find_ref(&self, r: usize) -> Option<usize> {
        const ND: [i8; 23] = [
            0, 1, 1, 0, 0, 1, 0, -1, -1, 1, -1, -1, -1, -1, 0, -1, -1, -1, -1, -1, -1, 1, 1,
        ];
        let mut d = [0u8; 32];
        for (n, dn) in d.iter_mut().enumerate() {
            *dn = (self.sb[Self::si(r, n)].im > 0.0) as u8;
        }
        fuzzy_match(&ND, &d)
    }

    fn sync_process(&mut self, sink: &mut dyn L1Sink) {
        for i in REF_AM..=MAX_AM {
            for n in 0..BLK {
                let k = Self::si(CENTER_AM - i, n);
                self.sb[k] = -self.sb[k].conj();
            }
        }
        let ma3 = self.psmi == 2;
        if !ma3 {
            for i in REF_AM..=PIDS_OUTER {
                for n in 0..BLK {
                    let lo = self.sb[Self::si(CENTER_AM - i, n)];
                    self.sb[Self::si(CENTER_AM + i, n)] += lo;
                }
            }
        }
        if self.state == 1 && self.cfo_wait == 0 {
            if let Some(o) = self.find_ref(CENTER_AM + REF_AM)
                && o > 0
            {
                self.keep_extra = ((BLK - o) % BLK) * SYM_AM;
                self.cfo_wait = 8;
            }
        } else if self.cfo_wait > 0 {
            self.cfo_wait -= 1;
        }
        if self.state == 1 {
            let b = self.find_block(CENTER_AM + REF_AM);
            match b {
                None => {
                    self.valid_age += 1;
                    self.history = 0;
                }
                Some(b) => {
                    self.valid_age = 0;
                    self.history = (self.history << 4) | b;
                }
            }
            if self.history & 0xFFFF == 0x5670 {
                self.bc = 0;
                self.state = 2;
                self.syncs += 1;
                self.history = 0;
                self.cp_blocks = 0;
                self.ml_hist.clear();
                self.mu_hist.clear();
                self.eml_hist.clear();
                self.emu_hist.clear();
                self.bad_run = 0;
                sink.block_sync();
            }
        }
        if self.state != 2 {
            return;
        }
        let ma3 = self.psmi == 2;
        self.last_bc = self.bc as i32;
        let s = |k: usize, n: usize| self.sb[Self::si(k, n)];
        // PIDS: two 16-QAM subcarriers with training symbols in rows 8 and 24
        let (p1, p2) = if ma3 {
            (CENTER_AM - PIDS_INNER, CENTER_AM + PIDS_INNER)
        } else {
            (CENTER_AM + PIDS_INNER, CENTER_AM + PIDS_OUTER)
        };
        let tr16 = C::new(1.5, -0.5);
        let m1 = finite(tr16 * 2.0 / (s(p1, 8) + s(p1, 24)));
        let m2 = finite(tr16 * 2.0 / (s(p2, 8) + s(p2, 24)));
        let mut ps = vec![0f32; BLK * 2 * 4];
        for n in 0..BLK {
            let a = s(p1, n) * m1;
            let b = s(p2, n) * m2;
            soft16(a.re, &mut ps[n * 8..]);
            soft16(a.im, &mut ps[n * 8 + 2..]);
            soft16(b.re, &mut ps[n * 8 + 4..]);
            soft16(b.im, &mut ps[n * 8 + 6..]);
        }
        // primary, secondary and tertiary: each column has two training symbols
        let pri = if ma3 { INNER_START } else { OUTER_START };
        let sec = MIDDLE_START;
        let ter = if ma3 { MIDDLE_START } else { INNER_START };
        let mut pl_m = [C::new(0.0, 0.0); AM_COLS];
        let mut pu_m = pl_m;
        let mut s_m = pl_m;
        let mut t_m = pl_m;
        let mut se = 0f32;
        for col in 0..AM_COLS {
            let t1 = (5 + 11 * col) % 32;
            let t2 = (21 + 11 * col) % 32;
            let mult = |k: usize, r: C| finite(r * 2.0 / (s(k, t1) + s(k, t2)));
            let tr64 = C::new(2.5, -2.5);
            pl_m[col] = mult(CENTER_AM - pri - col, tr64);
            pu_m[col] = mult(CENTER_AM + pri + col, tr64);
            if !ma3 {
                s_m[col] = mult(CENTER_AM + sec + col, C::new(1.5, -0.5));
                t_m[col] = mult(CENTER_AM + ter + col, C::new(-0.5, 0.5));
            } else {
                s_m[col] = mult(CENTER_AM + sec + col, tr64);
                t_m[col] = mult(CENTER_AM - ter - col, tr64);
            }
            if col > 0 {
                se += phase_diff(pl_m[col].arg(), pl_m[col - 1].arg());
                se += phase_diff(pu_m[col].arg(), pu_m[col - 1].arg());
            }
        }
        se = se / (2 * (AM_COLS - 1)) as f32 * FFT_AM as f32 / (2.0 * PI);
        if !se.is_finite() {
            se = 0.0;
        }
        self.samperr = (se.round() as i32).clamp(-(SYM_AM as i32) / 2, SYM_AM as i32 / 2);
        // the sample clock, measured over 8 blocks
        {
            let e = self.dr_cum + se as f64;
            if !self.dr_have {
                self.dr_e0 = e;
                self.dr_blocks = 0;
                self.dr_have = true;
            } else {
                self.dr_blocks += 1;
                if self.dr_blocks >= 8 {
                    let ppm =
                        (e - self.dr_e0) / (self.dr_blocks as f64 * (BLK * SYM_AM) as f64) * 1e6;
                    if ppm.abs() < 400.0 {
                        self.ppm_out = ppm;
                        self.ppm_new = true;
                    }
                    self.dr_have = false;
                    self.dr_cum = 0.0;
                }
            }
            if self.dr_have {
                self.dr_cum += self.samperr as f64;
            }
        }
        // soft bits, weighted by the noise
        let mut e = 0f32;
        let mut ne = 0;
        let base = self.bc * 32 * AM_COLS;
        let nearest = |v: f32| (v.floor() + 0.5).clamp(-3.5, 3.5);
        self.constel.clear();
        for n in 0..BLK {
            for col in 0..AM_COLS {
                let el = base + n * AM_COLS + col;
                let a = self.sb[Self::si(CENTER_AM - pri - col, n)] * pl_m[col];
                let b = self.sb[Self::si(CENTER_AM + pri + col, n)] * pu_m[col];
                if n & 3 == 0 {
                    self.constel.push(a);
                    self.constel.push(b);
                }
                soft64(a.re, &mut self.pl[el * 6..]);
                soft64(a.im, &mut self.pl[el * 6 + 3..]);
                soft64(b.re, &mut self.pu[el * 6..]);
                soft64(b.im, &mut self.pu[el * 6 + 3..]);
                e += (a - C::new(nearest(a.re), nearest(a.im))).norm_sqr()
                    + (b - C::new(nearest(b.re), nearest(b.im))).norm_sqr();
                ne += 2;
                if !ma3 {
                    let sv = self.sb[Self::si(CENTER_AM + sec + col, n)] * s_m[col];
                    let tv = self.sb[Self::si(CENTER_AM + ter + col, n)] * t_m[col];
                    soft16(sv.re, &mut self.ss[el * 4..]);
                    soft16(sv.im, &mut self.ss[el * 4 + 2..]);
                    self.tt[el * 2] = tv.re;
                    self.tt[el * 2 + 1] = tv.im;
                } else {
                    let sv = self.sb[Self::si(CENTER_AM + sec + col, n)] * s_m[col];
                    let tv = self.sb[Self::si(CENTER_AM - ter - col, n)] * t_m[col];
                    soft64(sv.re, &mut self.ss6[el * 6..]);
                    soft64(sv.im, &mut self.ss6[el * 6 + 3..]);
                    soft64(tv.re, &mut self.tt6[el * 6..]);
                    soft64(tv.im, &mut self.tt6[el * 6 + 3..]);
                }
            }
        }
        let m = 10.5 * ne as f32 / e.max(1e-6);
        let m = if m.is_finite() { m } else { 0.0 };
        self.mer_acc += m;
        self.mer_n += 1;
        if self.mer_n == 8 {
            self.mer = 10.0 * (self.mer_acc / 8.0).max(1e-6).log10();
            self.mer_acc = 0.0;
            self.mer_n = 0;
        }
        let w = m.min(100.0);
        let r = base * 6..(base + BLK * AM_COLS) * 6;
        let fix = |v: &mut f32| *v = if v.is_finite() { *v * w } else { 0.0 };
        self.pl[r.clone()].iter_mut().for_each(fix);
        self.pu[r.clone()].iter_mut().for_each(fix);
        if ma3 {
            self.ss6[r.clone()].iter_mut().for_each(fix);
            self.tt6[r].iter_mut().for_each(fix);
        } else {
            let r4 = base * 4..(base + BLK * AM_COLS) * 4;
            let r2 = base * 2..(base + BLK * AM_COLS) * 2;
            let fix0 = |v: &mut f32| {
                if !v.is_finite() {
                    *v = 0.0
                }
            };
            self.ss[r4].iter_mut().for_each(fix0);
            self.tt[r2].iter_mut().for_each(fix0);
        }
        self.decode_pids(&ps, sink);
        if self.bc == 7 {
            self.frame_done(ma3, sink);
        }
        self.bc = (self.bc + 1) % 8;
    }

    fn decode_pids(&mut self, ps: &[f32], sink: &mut dyn L1Sink) {
        let mm = am_maps();
        let off1 = self.psmi == 1 && self.rdbi != 0;
        self.soft.clear();
        self.soft.resize(240, 0.0);
        for i in 0..10 {
            for j in 0..12 {
                let n = i * 12 + j;
                let il = ps[mm.pids_row_l[n] * 8 + mm.pids_bit_l[n]];
                let iu = ps[mm.pids_row_u[n] * 8 + 4 + mm.pids_bit_u[n]];
                self.soft[i * 24 + PIDS_IL_DELAY[j]] = if off1 { 0.0 } else { il };
                self.soft[i * 24 + PIDS_IU_DELAY[j]] = iu;
            }
        }
        self.bits.clear();
        self.bits.resize(PIDS_LEN, 0);
        self.vit.decode(&CODE_E2, &self.soft, &mut self.bits);
        scramble(&mut self.bits);
        sink.pids(&self.bits);
    }

    fn frame_done(&mut self, ma3: bool, sink: &mut dyn L1Sink) {
        let mm = am_maps();
        let get =
            |mat: &[f32], words: usize, b: &AmBit| mat[b.elem as usize * words + b.bit as usize];
        let ml: Vec<f32> = mm.ml.iter().map(|b| get(&self.pl, 6, b)).collect();
        let mu: Vec<f32> = mm.mu.iter().map(|b| get(&self.pu, 6, b)).collect();
        self.ml_hist.push(ml);
        self.mu_hist.push(mu);
        if self.ml_hist.len() > 4 {
            self.ml_hist.remove(0);
            self.mu_hist.remove(0);
        }
        if ma3 {
            let eml: Vec<f32> = mm.ml.iter().map(|b| get(&self.tt6, 6, b)).collect();
            let emu: Vec<f32> = mm.mu.iter().map(|b| get(&self.ss6, 6, b)).collect();
            self.eml_hist.push(eml);
            self.emu_hist.push(emu);
            if self.eml_hist.len() > 4 {
                self.eml_hist.remove(0);
                self.emu_hist.remove(0);
            }
        } else {
            self.eml_hist.clear();
            self.emu_hist.clear();
        }
        if self.ml_hist.len() < 4 {
            return;
        }
        // the code words of this frame: B bits now, M bits from three frames ago
        let mut p1 = vec![0f32; 72000];
        {
            let ml_d = &self.ml_hist[0];
            let mu_d = &self.mu_hist[0];
            for i in 0..6000 {
                for j in 0..3 {
                    let k = i * 3 + j;
                    p1[i * 12 + BL_DELAY[j]] = get(&self.pl, 6, &mm.bl[k]);
                    p1[i * 12 + ML_DELAY[j]] = ml_d[k];
                    p1[i * 12 + BU_DELAY[j]] = get(&self.pu, 6, &mm.bu[k]);
                    p1[i * 12 + MU_DELAY[j]] = mu_d[k];
                }
            }
        }
        depuncture(&p1, &PUNCT_E1, 8 * P1_LEN_AM * 3, &mut self.cw);
        let (mut errs, mut cnt) = (0, 0);
        self.bits.clear();
        self.bits.resize(P1_LEN_AM, 0);
        for b in 0..8 {
            let sp = &self.cw[b * P1_LEN_AM * 3..(b + 1) * P1_LEN_AM * 3];
            self.vit.decode(&CODE_E1, sp, &mut self.bits);
            let (e, c) = reencode_errors(&CODE_E1, sp, &self.bits);
            errs += e;
            cnt += c;
            scramble(&mut self.bits);
            self.p1_frames += 1;
            if !sink.transfer(&self.bits, 0) {
                self.p1_bad += 1;
                self.bad_run += 1;
                if self.bad_run >= 8 {
                    self.state = 0;
                    self.bad_run = 0;
                    return;
                }
            } else {
                self.bad_run = 0;
            }
        }
        self.ber = if cnt > 0 {
            errs as f64 / cnt as f64
        } else {
            0.0
        };
        if self.rdbi == 0 && ma3 && self.eml_hist.len() == 4 {
            let mut p3 = vec![0f32; 72000];
            let eml_d = &self.eml_hist[0];
            let emu_d = &self.emu_hist[0];
            for i in 0..6000 {
                for j in 0..3 {
                    let k = i * 3 + j;
                    let bl = &mm.ml[k];
                    let bu = &mm.mu[k];
                    p3[i * 12 + BL_DELAY[j]] = self.tt6[bl.elem as usize * 6 + bl.bit as usize - 3];
                    p3[i * 12 + ML_DELAY[j]] = eml_d[k];
                    p3[i * 12 + BU_DELAY[j]] = self.ss6[bu.elem as usize * 6 + bu.bit as usize - 3];
                    p3[i * 12 + MU_DELAY[j]] = emu_d[k];
                }
            }
            depuncture(&p3, &PUNCT_E1, P3_LEN_MA3 * 3, &mut self.cw);
            self.bits.clear();
            self.bits.resize(P3_LEN_MA3, 0);
            self.vit.decode(&CODE_E1, &self.cw, &mut self.bits);
            scramble(&mut self.bits);
            sink.transfer(&self.bits, 1);
        } else if self.rdbi == 0 && !ma3 {
            let mut p3 = vec![0f32; 36000];
            for i in 0..6000 {
                for j in 0..2 {
                    p3[i * 6 + EL_DELAY[j]] = get(&self.tt, 2, &mm.el[i * 2 + j]);
                }
                for j in 0..4 {
                    p3[i * 6 + EU_DELAY[j]] = get(&self.ss, 4, &mm.eu[i * 4 + j]);
                }
            }
            depuncture(&p3, &PUNCT_E2, P3_LEN_MA1 * 3, &mut self.cw);
            self.bits.clear();
            self.bits.resize(P3_LEN_MA1, 0);
            self.vit.decode(&CODE_E2, &self.cw, &mut self.bits);
            scramble(&mut self.bits);
            sink.transfer(&self.bits, 1);
        }
    }
}

fn depuncture(kept: &[f32], pat: &[u8], len: usize, cw: &mut Vec<f32>) {
    cw.clear();
    cw.resize(len, 0.0);
    let mut o = 0;
    for (i, c) in cw.iter_mut().enumerate() {
        if pat[i % pat.len()] != 0 {
            *c = kept.get(o).copied().unwrap_or(0.0);
            o += 1;
        }
    }
}

// ================================================================ modulators

/// FM modulator: output at 744187.5 Hz, the RF spectrum, digital part only.
pub struct FmTx {
    x: Vec<C>,
    shape: Vec<f32>,
    ifft: Arc<dyn Fft<f32>>,
}

impl Default for FmTx {
    fn default() -> Self {
        Self::new()
    }
}

impl FmTx {
    pub fn new() -> Self {
        FmTx {
            x: vec![C::new(0.0, 0.0); FFT_FM],
            shape: window_shape(FFT_FM, CP_FM),
            ifft: FftPlanner::new().plan_fft_inverse(FFT_FM),
        }
    }

    /// One L1 block: `pm` 32 rows of 720 bits of the 20 primary main partitions; `px` (MP2 / MP3) 32 rows of the extended partition bits.
    pub fn block(
        &mut self,
        pm: &[u8],
        px: Option<&[u8]>,
        bc: usize,
        psmi: i32,
        amp: f32,
        out: &mut Vec<C>,
    ) {
        let cm = compat(psmi);
        let ppb = match cm {
            2 => 11,
            3 => 12,
            5 | 6 | 11 => 14,
            _ => 10,
        };
        let np = match cm {
            2 => 1,
            3 => 2,
            _ => 0,
        };
        const RSID_OF: [usize; 4] = [2, 1, 0, 3];
        let mut rr = [[0u8; 32]; 61];
        for (col, rcol) in rr.iter_mut().enumerate() {
            let rsid = if col <= 30 {
                RSID_OF[col % 4]
            } else {
                RSID_OF[(60 - col) % 4]
            };
            let mut r = [0u8; 32];
            let (res2, sci, res1, p3isi, res0) = (0u8, 0u8, 0u8, 1u8, 0u8);
            let r1 = (rsid >> 1) as u8;
            let r0 = (rsid & 1) as u8;
            r[..7].copy_from_slice(&[0, 1, 1, 0, 0, 1, 0]);
            r[7] = res2;
            r[8] = res2;
            r[9] = 1;
            r[10] = r1;
            r[11] = r0;
            r[12] = sci;
            r[13] = sci ^ r1 ^ r0;
            r[14] = 0;
            r[15] = res1;
            for i in 0..4 {
                r[16 + i] = ((bc >> (3 - i)) & 1) as u8;
            }
            r[20] = res1 ^ (((bc >> 3) ^ (bc >> 2) ^ (bc >> 1) ^ bc) & 1) as u8;
            r[21] = 1;
            r[22] = 1;
            r[23] = p3isi;
            r[24] = res0;
            let mut par = p3isi ^ res0;
            for i in 0..6 {
                r[25 + i] = ((psmi >> (5 - i)) & 1) as u8;
                par ^= r[25 + i];
            }
            r[31] = par;
            let mut prev = 0;
            for i in 0..32 {
                prev ^= r[i];
                rcol[i] = prev;
            }
        }
        let qp = |a: u8, b: u8| {
            C::new(
                if a != 0 { 1.0 } else { -1.0 },
                if b != 0 { 1.0 } else { -1.0 },
            )
        };
        for n in 0..BLK {
            self.x.fill(C::new(0.0, 0.0));
            let x = &mut self.x;
            let mut put = |sc: i32, v: C| x[((sc + FFT_FM as i32) as usize) % FFT_FM] = v * amp;
            for i in 0..=ppb {
                let lo = if rr[i][n] != 0 {
                    C::new(1.0, 1.0)
                } else {
                    C::new(-1.0, -1.0)
                };
                let hi = if rr[60 - i][n] != 0 {
                    C::new(1.0, 1.0)
                } else {
                    C::new(-1.0, -1.0)
                };
                put(-546 + (i * PW) as i32, lo);
                put(546 - (i * PW) as i32, hi);
            }
            if let Some(px) = px
                && np > 0
            {
                let xr = &px[n * np * 72..];
                let mut q = 0;
                for p in 10..10 + np {
                    for j in 1..PW {
                        put(-546 + (p * PW + j) as i32, qp(xr[q], xr[q + 1]));
                        q += 2;
                    }
                }
                for p in (10..10 + np).rev() {
                    for j in 1..PW {
                        put(546 - ((p + 1) * PW) as i32 + j as i32, qp(xr[q], xr[q + 1]));
                        q += 2;
                    }
                }
            }
            let row = &pm[n * 720..(n + 1) * 720];
            for p in 0..20 {
                let first = if p < 10 {
                    -546 + (p * PW) as i32
                } else {
                    356 + ((p - 10) * PW) as i32
                };
                for j in 1..PW {
                    let c = p * 36 + (j - 1) * 2;
                    put(first + j as i32, qp(row[c], row[c + 1]));
                }
            }
            self.ifft.process(&mut self.x);
            for j in 0..SYM_FM {
                out.push((self.x[j % FFT_FM] * self.shape[j]).conj());
            }
        }
    }
}

pub fn am_qam64(w: u8) -> C {
    const LV: [f32; 8] = [-3.5, 3.5, -0.5, 0.5, -2.5, 2.5, -1.5, 1.5];
    C::new(LV[(w & 7) as usize], LV[((w >> 3) & 7) as usize])
}
pub fn am_qam16(w: u8) -> C {
    const LV: [f32; 4] = [-1.5, 1.5, -0.5, 0.5];
    C::new(LV[(w & 3) as usize], LV[((w >> 2) & 3) as usize])
}
pub fn am_qpsk(w: u8) -> C {
    C::new(
        if w & 1 != 0 { 0.5 } else { -0.5 },
        if w & 2 != 0 { 0.5 } else { -0.5 },
    )
}

/// Amplitude scale of each AM sideband.
#[derive(Debug, Clone, Copy, Default)]
pub struct AmLevels {
    pub pri: f32,
    pub sec: f32,
    pub ter: f32,
    pub pids: f32,
    pub reference: f32,
}

/// AM modulator: 32 symbols of 4320 samples at 744187.5 Hz per block.
pub struct AmTx {
    x: Vec<C>,
    shape: Vec<f32>,
    ifft: Arc<dyn Fft<f32>>,
}

impl Default for AmTx {
    fn default() -> Self {
        Self::new()
    }
}

impl AmTx {
    pub fn new() -> Self {
        AmTx {
            x: vec![C::new(0.0, 0.0); 4096],
            shape: window_shape(4096, 16 * CP_AM),
            ifft: FftPlanner::new().plan_fft_inverse(4096),
        }
    }

    /// The words of the PL, PU (6 bits), S (4 bits) and T (2 bits) matrices of this block (32 x 25 row-major), the PIDS words (32 x 2),
    /// the block count 0..7. MA3: S and T are 6-bit words too.
    #[allow(clippy::too_many_arguments)]
    pub fn block(
        &mut self,
        pl: &[u8],
        pu: &[u8],
        s: &[u8],
        t: &[u8],
        pids: &[u8],
        bc: usize,
        lv: &AmLevels,
        out: &mut Vec<C>,
        ma3: bool,
    ) {
        const N: usize = 4096;
        const CP: usize = 16 * CP_AM;
        let off = 16 * ((FFT_AM - CP_AM) / 2);
        let mut r = [0u8; 32];
        r[..7].copy_from_slice(&[0, 1, 1, 0, 0, 1, 0]);
        let smi: u8 = if ma3 { 2 } else { 1 };
        r[9] = 1;
        for i in 0..3 {
            r[17 + i] = ((bc >> (2 - i)) & 1) as u8;
        }
        r[20] = (((bc >> 2) ^ (bc >> 1) ^ bc) & 1) as u8;
        r[21] = 1;
        r[22] = 1;
        let mut par = 0;
        for i in 0..5 {
            r[26 + i] = (smi >> (4 - i)) & 1;
            par ^= r[26 + i];
        }
        r[31] = par;
        for n in 0..BLK {
            self.x.fill(C::new(0.0, 0.0));
            let x = &mut self.x;
            let pair = |x: &mut Vec<C>, sc: usize, v: C| {
                x[sc] = v;
                x[N - sc] = -v.conj();
            };
            let lower = |x: &mut Vec<C>, sc: usize, v: C| x[N - sc] = -v.conj();
            pair(
                x,
                1,
                C::new(0.0, if r[n] != 0 { 0.5 } else { -0.5 }) * lv.reference,
            );
            if !ma3 {
                pair(x, PIDS_INNER, am_qam16(pids[n * 2]) * lv.pids);
                pair(x, PIDS_OUTER, am_qam16(pids[n * 2 + 1]) * lv.pids);
            } else {
                lower(x, PIDS_INNER, am_qam16(pids[n * 2]) * lv.pids);
                x[PIDS_INNER] = am_qam16(pids[n * 2 + 1]) * lv.pids;
            }
            for c in 0..AM_COLS {
                let e = n * AM_COLS + c;
                if !ma3 {
                    x[OUTER_START + c] = am_qam64(pu[e]) * lv.pri;
                    lower(x, OUTER_START + c, am_qam64(pl[e]) * lv.pri);
                    pair(x, MIDDLE_START + c, am_qam16(s[e]) * lv.sec);
                    pair(x, INNER_START + c, am_qpsk(t[e]) * lv.ter);
                } else {
                    x[INNER_START + c] = am_qam64(pu[e]) * lv.pri;
                    lower(x, INNER_START + c, am_qam64(pl[e]) * lv.pri);
                    x[MIDDLE_START + c] = am_qam64(s[e]) * lv.sec;
                    lower(x, MIDDLE_START + c, am_qam64(t[e]) * lv.ter);
                }
            }
            self.ifft.process(&mut self.x);
            for j in 0..N + CP {
                out.push(self.x[(j + off) % N] * self.shape[j]);
            }
        }
    }
}
