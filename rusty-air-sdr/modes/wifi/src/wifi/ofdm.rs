// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Wi-Fi OFDM PHY (IEEE 802.11-2020 clause 17, non-HT): the 6 Mbit/s BPSK 1/2 format every AP sends its 5 / 6 GHz beacons in, and 12 Mbit/s
//! QPSK 1/2 when a mode asks for it. 20 Msps, 64-point FFT, 16-sample guard, 48 data and 4 pilot carriers. Port of wifi_ofdm.cpp and
//! wifi_ofdm_rx.cpp: the receiver finds the short training by its lag-16 autocorrelation (rejecting narrowband signals that also repeat
//! after 8 samples), takes the coarse offset from it, finds the long training by cross-correlation, refines the offset, estimates the
//! channel, tracks the pilots' common phase and slope, decodes SIGNAL and DATA by soft Viterbi and checks the FCS. The convolutional code,
//! Viterbi decoder, scrambler and pilot polarity are those of the HaLow crate (the same clause 17 code).

use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_mode_halow::halow::phy::{
    conv_encode, fft_plan, pilot_polarity, scrambler_from, scrambler_seq, viterbi,
};
use rustfft::Fft;
use rustfft::num_complex::Complex64;
use std::f64::consts::PI;
use std::sync::{Arc, OnceLock};

use crate::util::crc32;

mod sync;

pub const RATE: f64 = 20e6;
const FFT: usize = 64;
const CP: i64 = 16;
const SYM: i64 = 80;
pub const RATE6: u32 = 0xB;
pub const RATE12: u32 = 0xA;

const LTF: [i8; 53] = [
    1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 0, 1, -1,
    -1, 1, 1, -1, 1, -1, 1, -1, -1, -1, -1, -1, 1, 1, -1, -1, 1, -1, 1, -1, 1, 1, 1, 1,
];
/// Short training: carrier k (-26..26) -> sign of (1 + j), 0 unused.
fn stf(k: i32) -> i8 {
    match k {
        -24 | -16 | -4 | 12 | 16 | 20 | 24 => 1,
        -20 | -12 | -8 | 4 | 8 => -1,
        _ => 0,
    }
}
const PILOT_K: [i32; 4] = [-21, -7, 7, 21];
const PILOT_BASE: [f32; 4] = [1., 1., 1., -1.];

fn bin(k: i32) -> usize {
    ((k + FFT as i32) % FFT as i32) as usize
}

fn data_k() -> &'static [i32] {
    static V: OnceLock<Vec<i32>> = OnceLock::new();
    V.get_or_init(|| {
        (-26..=26)
            .filter(|&k| k != 0 && !PILOT_K.contains(&k))
            .collect()
    })
}

fn to_time(mut x: Vec<Complex32>) -> Vec<Complex32> {
    fft_plan(FFT, true).process(&mut x);
    let s = 1.0 / 52f32.sqrt();
    x.iter_mut().for_each(|v| *v *= s);
    x
}

/// The 64 time samples of one long training symbol.
pub fn ltf_symbol() -> &'static [Complex32] {
    static V: OnceLock<Vec<Complex32>> = OnceLock::new();
    V.get_or_init(|| {
        let mut x = vec![Complex32::new(0., 0.); FFT];
        for k in -26..=26 {
            x[bin(k)] = Complex32::new(LTF[(k + 26) as usize] as f32, 0.);
        }
        to_time(x)
    })
}

fn put_symbol(out: &mut Vec<Complex32>, coded: &[u8], qpsk: bool, pol: i32) {
    let mut x = vec![Complex32::new(0., 0.); FFT];
    let dc = data_k();
    if qpsk {
        let mut il = [0u8; 96];
        for k in 0..96 {
            il[6 * (k % 16) + k / 16] = coded[k];
        }
        let a = std::f32::consts::FRAC_1_SQRT_2;
        for j in 0..48 {
            x[bin(dc[j])] = Complex32::new(
                if il[2 * j] != 0 { a } else { -a },
                if il[2 * j + 1] != 0 { a } else { -a },
            );
        }
    } else {
        for k in 0..48 {
            let j = 3 * (k % 16) + k / 16;
            x[bin(dc[j])] = Complex32::new(if coded[k] != 0 { 1. } else { -1. }, 0.);
        }
    }
    for i in 0..4 {
        x[bin(PILOT_K[i])] = Complex32::new(PILOT_BASE[i] * pol as f32, 0.);
    }
    let t = to_time(x);
    out.extend_from_slice(&t[FFT - CP as usize..]);
    out.extend_from_slice(&t);
}

/// The whole PPDU at 20 Msps (unit power): preamble, SIGNAL, DATA. mpdu includes its FCS; 6 Mbit/s or 12 Mbit/s with `qpsk`.
pub fn tx_ppdu(mpdu: &[u8], seed: u8, qpsk: bool) -> Vec<Complex32> {
    let mut out = Vec::new();
    let mut s = vec![Complex32::new(0., 0.); FFT];
    let sc = (13.0f32 / 6.0).sqrt();
    for k in -26..=26 {
        let v = stf(k) as f32 * sc;
        s[bin(k)] = Complex32::new(v, v);
    }
    let st = to_time(s);
    out.extend((0..160).map(|i| st[i % FFT]));
    let lt = ltf_symbol();
    out.extend_from_slice(&lt[32..]);
    out.extend_from_slice(lt);
    out.extend_from_slice(lt);
    let len = mpdu.len();
    let mut sig: Vec<u8> = if qpsk {
        vec![0, 1, 0, 1, 0]
    } else {
        vec![1, 1, 0, 1, 0]
    };
    sig.extend((0..12).map(|i| (len >> i & 1) as u8));
    let par = sig.iter().fold(0, |a, b| a ^ b);
    sig.push(par);
    sig.extend_from_slice(&[0; 6]);
    put_symbol(&mut out, &conv_encode(&sig), false, pilot_polarity(0));
    let mut d = vec![0u8; 16];
    for &b in mpdu {
        d.extend((0..8).map(|k| b >> k & 1));
    }
    let tail_at = d.len();
    let dbps = if qpsk { 48 } else { 24 };
    d.resize((tail_at + 6).div_ceil(dbps) * dbps, 0);
    let seq = scrambler_seq(if seed != 0 { seed } else { 0x5D }, d.len());
    d.iter_mut().zip(seq).for_each(|(b, s)| *b ^= s);
    d[tail_at..tail_at + 6].fill(0);
    let coded = conv_encode(&d);
    let cbps = if qpsk { 96 } else { 48 };
    for (s, c) in coded.chunks(cbps).enumerate() {
        put_symbol(&mut out, c, qpsk, pilot_polarity(s + 1));
    }
    out
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Info {
    pub cfo_hz: f64,
    pub snr_db: f32,
    pub rssi_db: f32,
    /// sample index of the long training start
    pub at: i64,
    pub length: usize,
    pub rate_mbps: u32,
}

/// A frame whose FCS passed: `data` holds the PSDU with its FCS.
pub struct OfdmFrame {
    pub data: Vec<u8>,
    pub info: Info,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Stats {
    pub triggers: u64,
    pub no_sync: u64,
    pub signal_ok: u64,
    pub signal_bad: u64,
    pub other_rate: u64,
    pub frames_ok: u64,
    pub frames_bad: u64,
    pub narrow: u64,
}

const W: i64 = 80;
const LAG: i64 = 16;
const THRESH: f64 = 0.5;
const MIN_RUN: i32 = 24;
const SYNC_WAIT: i64 = 400;
const SEARCH: i64 = 560;
const KEEP: i64 = 1200;

pub struct OfdmRx {
    pub stats: Stats,
    pub allow_qpsk: bool,
    b: Vec<Complex32>,
    base: i64,
    n: i64,
    c: Complex64,
    p: f64,
    run: i32,
    best_m: f64,
    best_c: Complex64,
    trig: i64,
    skip_until: i64,
    cfo_coarse: f64,
    fft: Arc<dyn Fft<f32>>,
    pending: bool,
    pd: i64,
    pend: i64,
    pcfo: f64,
    plen: usize,
    pnsym: usize,
    pqpsk: bool,
    h: [Complex32; 53],
    havg: f32,
    err: f32,
    n_err: u32,
}

impl Default for OfdmRx {
    fn default() -> Self {
        Self::new()
    }
}

impl OfdmRx {
    pub fn new() -> Self {
        OfdmRx {
            stats: Stats::default(),
            allow_qpsk: false,
            b: Vec::new(),
            base: 0,
            n: 0,
            c: Complex64::new(0., 0.),
            p: 0.,
            run: 0,
            best_m: 0.,
            best_c: Complex64::new(0., 0.),
            trig: -1,
            skip_until: 0,
            cfo_coarse: 0.,
            fft: fft_plan(FFT, false),
            pending: false,
            pd: 0,
            pend: 0,
            pcfo: 0.,
            plen: 0,
            pnsym: 0,
            pqpsk: false,
            h: [Complex32::new(0., 0.); 53],
            havg: 1.,
            err: 0.,
            n_err: 0,
        }
    }

    /// Forget the buffer; the counters stay.
    pub fn reset(&mut self) {
        let (st, q) = (self.stats, self.allow_qpsk);
        *self = Self::new();
        self.stats = st;
        self.allow_qpsk = q;
    }

    fn at(&self, i: i64) -> Complex32 {
        self.b[(i - self.base) as usize]
    }

    fn at64(&self, i: i64) -> Complex64 {
        let v = self.at(i);
        Complex64::new(v.re as f64, v.im as f64)
    }

    /// 20 Msps samples, any block size; good frames are appended to `out`.
    pub fn feed(&mut self, x: &[Complex32], out: &mut Vec<OfdmFrame>) {
        self.b.extend(x.iter().map(|&v| {
            if v.re.is_finite() && v.im.is_finite() && v.re.abs() < 1e18 && v.im.abs() < 1e18 {
                v
            } else {
                Complex32::new(0., 0.)
            }
        }));
        for _ in 0..x.len() {
            self.step(out);
        }
        self.trim();
    }

    fn step(&mut self, out: &mut Vec<OfdmFrame>) {
        let m = self.n;
        let x = self.at64(m);
        let mut dc = Complex64::new(0., 0.);
        let mut dp = x.norm_sqr();
        if m >= LAG {
            dc = self.at64(m - LAG) * x.conj();
        }
        if m >= W {
            let v = self.at64(m - W);
            dp -= v.norm_sqr();
            if m >= W + LAG {
                dc -= self.at64(m - W - LAG) * v.conj();
            }
        }
        self.c += dc;
        self.p += dp;
        if m & 0xFFFF == 0xFFFF && m >= W + LAG {
            // re-add the window exactly now and then: the running sums must not drift
            let (mut c, mut p) = (Complex64::new(0., 0.), 0.);
            for i in m - W + 1..=m {
                let v = self.at64(i);
                c += self.at64(i - LAG) * v.conj();
                p += v.norm_sqr();
            }
            self.c = c;
            self.p = p;
        }
        self.n += 1;
        let nc = self.c.norm_sqr();
        let pp = self.p;
        if m < W + LAG + 2 || m < self.skip_until || self.pending || self.trig >= 0 {
            if self.trig < 0 {
                self.run = 0;
            }
        } else if pp > 1e-12 && nc > THRESH * pp * pp {
            let met = nc / (pp * pp);
            if met > self.best_m {
                self.best_m = met;
                self.best_c = self.c;
            }
            self.run += 1;
            if self.run >= MIN_RUN {
                let mut c8 = Complex64::new(0., 0.);
                for i in m - W + 9..=m {
                    c8 += self.at64(i - 8) * self.at64(i).conj();
                }
                if c8.norm() > 0.5 * nc.sqrt() {
                    self.run = 0;
                    self.best_m = 0.;
                    self.stats.narrow += 1;
                } else {
                    self.trig = m;
                    self.stats.triggers += 1;
                    self.cfo_coarse = -self.best_c.arg() * RATE / (2. * PI * LAG as f64);
                }
            }
        } else if self.run != 0 {
            self.run = 0;
            self.best_m = 0.;
        }
        if (self.trig >= 0 && self.n >= self.trig + SYNC_WAIT)
            || (self.pending && self.n >= self.pend + 4)
        {
            self.run_(out);
        }
    }

    fn run_(&mut self, out: &mut Vec<OfdmFrame>) {
        loop {
            if self.pending {
                if self.n < self.pend + 4 {
                    return;
                }
                self.decode_data(out);
                self.pending = false;
                self.skip_until = self.pend;
                self.trig = -1;
                self.run = 0;
                self.best_m = 0.;
                continue;
            }
            if self.trig >= 0 && self.n >= self.trig + SYNC_WAIT {
                if self.sync() {
                    self.pending = true;
                }
                self.trig = -1;
                self.run = 0;
                self.best_m = 0.;
                if self.pending {
                    continue;
                }
            }
            return;
        }
    }

    fn trim(&mut self) {
        let mut keep = self.n - KEEP;
        if self.trig >= 0 {
            keep = keep.min(self.trig - 300);
        }
        if self.pending {
            keep = keep.min(self.pd - 400);
        }
        if keep - self.base > 1 << 16 {
            self.b.drain(..(keep - self.base) as usize);
            self.base = keep;
        }
    }
}

#[cfg(test)]
mod tests;
