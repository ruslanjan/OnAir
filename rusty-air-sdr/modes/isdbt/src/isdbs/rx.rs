// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ISDB-S receiver (port of `core/src/isdbs/isdbs_rx.cpp`). Chain: root raised cosine matched filter and Gardner
//! symbol timing (this port's own front end; the C++ one is the DVB-S front end) -> coarse carrier from the 8th
//! power -> frame sync on the coded W1 and W2 / W3 words of the BPSK header -> carrier phase and frequency from W1
//! and the 192 bursts of each frame (squared: their content is not relied on) -> header Viterbi (TMCC bits, first
//! frame of a super-frame) -> TMCC of the super-frame (RS(64,48)), applied two super-frames later -> Viterbi over
//! the selected stream's slots (TC8PSK's uncoded bit decided after) -> de-interleaving across the 8 frames, energy
//! dispersal, Reed-Solomon -> the packets of one transport stream. Clear streams only: scrambled streams come
//! out scrambled.
use super::core::*;
use super::tx::rrc_at;
use crate::isdbt::fec::RS;
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_dsp::ComplexFir;
use rayon::prelude::*;
use rustfft::FftPlanner;
use std::f64::consts::PI;

const TWO_PI: f64 = 2.0 * PI;
const COARSE_N: usize = 32768;
const SEARCH_WIN: usize = 2 * FRAME_SYMS + 256;
const BACK: usize = 16;
const EXTRA: usize = 12;
const SYNC_THR: f64 = 0.30;
const MARGIN: usize = 240;
const IDLE_SKIP_SYMS: f64 = 7.0 * (SEARCH_WIN - FRAME_SYMS - HEADER_SYMS) as f64;
const GRID_SKIP_SYMS: f64 = 24.0 * FRAME_SYMS as f64;

/// out[i] = in[i] * exp(-j 2 pi (f i + ph0)).
fn derotate(inp: &[Complex32], f: f64, out: &mut Vec<Complex32>) {
    out.clear();
    if f == 0.0 {
        out.extend_from_slice(inp);
        return;
    }
    let (s, c) = (-TWO_PI * f).sin_cos();
    for (i0, blk) in inp.chunks(512).enumerate() {
        let a = -TWO_PI * f * (i0 * 512) as f64;
        let (mut rr, mut ri) = (a.cos(), a.sin());
        for v in blk {
            out.push(*v * Complex32::new(rr as f32, ri as f32));
            let nr = rr * c - ri * s;
            ri = rr * s + ri * c;
            rr = nr;
        }
    }
}

/// Metric of the header's fixed parts for a frame at y[0] (1 for a clean frame) and the two correlations.
fn sync_metric(y: &[Complex32]) -> (f64, Complex32, Complex32) {
    if y.len() < HEADER_SYMS {
        return (0.0, Complex32::default(), Complex32::default());
    }
    let a = w1_tail();
    let b = w2_tail();
    let (mut c1, mut c2, mut e) = (Complex32::default(), Complex32::default(), 0f32);
    for i in 0..20 {
        let u = y[W1_TAIL_POS + i];
        let v = y[W2_TAIL_POS + i];
        c1 += u * a[i];
        c2 += v * b[i];
        e += u.norm_sqr() + v.norm_sqr();
    }
    let m = if e > 1e-9 {
        (c1.norm_sqr() + c2.norm_sqr()) as f64 / (20.0 * e as f64)
    } else {
        0.0
    };
    (m, c1, c2)
}

/// The best frame start in y (at least two frames): the fixed header symbols there and one frame later.
fn find_sync(y: &[Complex32]) -> Option<(usize, f64)> {
    if y.len() < FRAME_SYMS + HEADER_SYMS + 1 {
        return None;
    }
    let n = y.len() - FRAME_SYMS - HEADER_SYMS;
    let mut best: Option<(usize, f64)> = None;
    for p in 0..n {
        let m1 = sync_metric(&y[p..]).0;
        if m1 < SYNC_THR {
            continue;
        }
        let m2 = sync_metric(&y[p + FRAME_SYMS..]).0;
        let s = m1.min(m2);
        if s >= SYNC_THR && best.is_none_or(|b| s > b.1) {
            best = Some((p, s));
        }
    }
    best
}

/// Carrier offset (cycles per symbol) from the 8th power; and the peak-to-mean ratio.
fn coarse_cfo(z: &[Complex32]) -> (f64, f64) {
    let n = z.len().min(COARSE_N).next_power_of_two();
    let n = if n > z.len() { n / 2 } else { n };
    if n < 64 {
        return (0.0, 0.0);
    }
    let mut v: Vec<Complex32> = z[..n]
        .iter()
        .map(|&x| {
            let a = x.norm();
            let mut u = if a > 1e-9 && a.is_finite() {
                x / a
            } else {
                Complex32::new(1.0, 0.0)
            };
            u = u * u;
            u = u * u;
            u * u
        })
        .collect();
    FftPlanner::new().plan_fft_forward(n).process(&mut v);
    let mag: Vec<f64> = v.iter().map(|c| c.norm() as f64).collect();
    let kp = (0..n).fold(0, |a, i| if mag[i] > mag[a] { i } else { a });
    let sum: f64 = mag.iter().map(|m| m * m).sum();
    let mean = (sum - mag[kp] * mag[kp]) / (n - 1) as f64;
    let ratio = mag[kp] * mag[kp] / mean.max(1e-30);
    let (a, b, c) = (mag[(kp + n - 1) % n], mag[kp], mag[(kp + 1) % n]);
    let den = a - 2.0 * b + c;
    let d = if den != 0.0 { 0.5 * (a - c) / den } else { 0.0 };
    let mut f8 = (kp as f64 + d) / n as f64;
    if f8 > 0.5 {
        f8 -= 1.0;
    }
    (f8 / 8.0, ratio)
}

fn burst_sq(f: &[Complex32], j: usize) -> (f64, f64) {
    let (mut r, mut i) = (0.0, 0.0);
    for k in 0..BURST_SYMS {
        let y = f[HEADER_SYMS + j * BLOCK_SYMS + BLOCK_DATA + k];
        let (a, b) = (y.re as f64, y.im as f64);
        r += a * a - b * b;
        i += 2.0 * a * b;
    }
    (r, i)
}

/// The header of a frame (carrier phase removed): the 64 TMCC bits, whether W2 was sent, the path metric.
fn decode_header(f: &[Complex32]) -> ([u8; 64], bool, f32) {
    let mut br = [Branch::default(); HEADER_BITS];
    header_branches(f, &mut br, HEADER_BITS);
    let mut best = ([0u8; 64], false, f32::NEG_INFINITY);
    for w in 0..2 {
        let end = if w == 0 { W2 } else { W3 };
        let mut forced = [-1i8; HEADER_BITS];
        for i in 6..16 {
            forced[i] = ((W1 >> (15 - i)) & 1) as i8;
        }
        for i in 80..96 {
            forced[i] = ((end >> (15 - (i - 80))) & 1) as i8;
        }
        let es = (0..16).fold(0, |s, i| conv_next(s, ((end >> (15 - i)) & 1) as u32));
        let mut bits = [0u8; HEADER_BITS];
        let m = viterbi(
            &br[6..],
            Some(w1_state()),
            Some(es),
            &forced[6..],
            &mut bits[6..],
            None,
        );
        if m > best.2 {
            let mut t = [0u8; 64];
            t.copy_from_slice(&bits[16..80]);
            best = (t, w == 0, m);
        }
    }
    best
}

fn header_quality(f: &[Complex32]) -> f64 {
    let (_, _, m) = decode_header(f);
    let e: f64 = f[12..HEADER_SYMS]
        .iter()
        .map(|v| (v.re.abs() + v.im.abs()) as f64)
        .sum();
    if e > 1e-9 { m as f64 / (2.0 * e) } else { 0.0 }
}

/// Matched filter, Gardner timing (cubic interpolation) and gain control: samples in, symbols out.
struct Front {
    sps: f64,
    fir: ComplexFir,
    fb: Vec<Complex32>,
    t: f64,
    period: f64,
    prev: Complex32,
    have_prev: bool,
    kp: f64,
    ki: f64,
    power: f64,
    tmp: Vec<Complex32>,
}

impl Front {
    fn new(fs: f64) -> Front {
        let sps = fs / SYMBOL_RATE;
        let half = (8.0 * sps).ceil() as i64;
        let mut taps: Vec<f32> = (-half..=half)
            .map(|n| rrc_at(n as f64 / sps, ROLL_OFF) as f32)
            .collect();
        let s: f32 = taps.iter().map(|t| t * t).sum::<f32>().sqrt();
        for t in taps.iter_mut() {
            *t /= s.max(1e-9);
        }
        Front {
            sps,
            fir: ComplexFir::new(taps),
            fb: Vec::new(),
            t: 2.0,
            period: sps,
            prev: Complex32::default(),
            have_prev: false,
            kp: 0.02,
            ki: 0.0004,
            power: 0.0,
            tmp: Vec::new(),
        }
    }

    fn set_narrow(&mut self, narrow: bool) {
        if narrow {
            self.kp = 0.005;
            self.ki = 0.00002;
        } else {
            self.kp = 0.02;
            self.ki = 0.0004;
        }
    }

    fn reset(&mut self) {
        self.fir.reset();
        self.fb.clear();
        self.t = 2.0;
        self.period = self.sps;
        self.have_prev = false;
        self.power = 0.0;
    }

    fn interp(&self, t: f64) -> Complex32 {
        let i = t.floor() as usize;
        let mu = (t - t.floor()) as f32;
        let (y0, y1, y2, y3) = (self.fb[i - 1], self.fb[i], self.fb[i + 1], self.fb[i + 2]);
        // cubic Lagrange through the four samples
        let c0 = -mu * (mu - 1.0) * (mu - 2.0) / 6.0;
        let c1 = (mu + 1.0) * (mu - 1.0) * (mu - 2.0) / 2.0;
        let c2 = -(mu + 1.0) * mu * (mu - 2.0) / 2.0;
        let c3 = (mu + 1.0) * mu * (mu - 1.0) / 6.0;
        y0 * c0 + y1 * c1 + y2 * c2 + y3 * c3
    }

    fn process(&mut self, x: &[Complex32], out: &mut Vec<Complex32>) {
        self.fir.process(x, &mut self.tmp);
        self.fb.extend_from_slice(&self.tmp);
        if self.power <= 0.0 && !self.tmp.is_empty() {
            let p: f64 =
                self.tmp.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / self.tmp.len() as f64;
            self.power = if p.is_finite() && p > 0.0 { p } else { 0.0 };
        }
        let half = 0.5 * self.period;
        while self.t + 3.0 < self.fb.len() as f64 {
            if self.t - half < 1.0 {
                self.t += self.period;
                continue;
            }
            let y = self.interp(self.t);
            let mid = self.interp(self.t - 0.5 * self.period);
            let g = if self.power > 1e-20 {
                1.0 / self.power.sqrt()
            } else {
                1.0
            };
            let (yn, mn) = (y * g as f32, mid * g as f32);
            let mut step = self.period;
            if self.have_prev {
                let d = self.prev - yn;
                let e = (d.re * mn.re + d.im * mn.im) as f64;
                let e = e.clamp(-2.0, 2.0);
                self.period =
                    (self.period + self.ki * e * self.sps).clamp(0.99 * self.sps, 1.01 * self.sps);
                step = self.period + self.kp * e * self.sps;
            }
            self.prev = yn;
            self.have_prev = true;
            let p = yn.norm_sqr() as f64;
            if p.is_finite() {
                self.power *= 1.0 + 0.0005 * (p - 1.0).clamp(-1.0, 3.0);
            }
            out.push(if yn.re.is_finite() && yn.im.is_finite() {
                yn
            } else {
                Complex32::default()
            });
            self.t += step;
        }
        let drop = (self.t.floor() as usize).saturating_sub(8);
        if drop > 4096 {
            self.fb.drain(..drop);
            self.t -= drop as f64;
        }
    }
}

/// A stream of the multiplex (from the TMCC).
#[derive(Clone, Debug)]
pub struct StreamRow {
    pub rel: u8,
    pub ts_id: u16,
    pub slots: usize,
    pub modulation: u8,
    pub bitrate: f64,
    pub mixed: bool,
}

/// Decoded packets with their RS result.
pub struct Packet {
    pub ok: bool,
    pub data: [u8; 188],
}

pub struct IsdbsRx {
    rate: f64,
    front: Front,
    sy: Vec<Complex32>,
    head: usize,
    pub locked: bool,
    cfo: f64,
    misses: u32,
    snr_lin: f32,
    collecting: bool,
    next_frame: usize,
    sf_data: Vec<Vec<Complex32>>,
    tmcc_bits: [u8; TMCC_CODED],
    first_of: [bool; FRAMES_PER_SUPER],
    hist: [Tmcc; 3],
    pub cfg: Tmcc,
    layout: Layout,
    pub rows: Vec<StreamRow>,
    pub active: Option<u8>,
    pub select: Option<u8>,
    pub rs_ok: u64,
    pub rs_failed: u64,
    pub frames: u64,
    pub super_frames: u64,
    pub tmcc_good: u64,
    pub tmcc_bad: u64,
    failures: u32,
    idle_skip: u64,
    pub packets: Vec<Packet>,
    /// Signal seconds of the super-frames decoded since the last take.
    secs: f64,
    syms: Vec<Complex32>,
    work: Vec<Complex32>,
}

mod decode_frame;
mod frame;
