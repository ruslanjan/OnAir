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
use onair_core::Complex32;
use onair_dsp::ComplexFir;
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

impl IsdbsRx {
    pub fn new(rate: f64) -> IsdbsRx {
        IsdbsRx {
            rate,
            front: Front::new(rate.max(SYMBOL_RATE * 1.2)),
            sy: Vec::new(),
            head: 0,
            locked: false,
            cfo: 0.0,
            misses: 0,
            snr_lin: 0.0,
            collecting: false,
            next_frame: 0,
            sf_data: vec![Vec::new(); FRAMES_PER_SUPER],
            tmcc_bits: [0; TMCC_CODED],
            first_of: [false; FRAMES_PER_SUPER],
            hist: [Tmcc::default(); 3],
            cfg: Tmcc::default(),
            layout: Layout::build(&Tmcc::default()),
            rows: Vec::new(),
            active: None,
            select: None,
            rs_ok: 0,
            rs_failed: 0,
            frames: 0,
            super_frames: 0,
            tmcc_good: 0,
            tmcc_bad: 0,
            failures: 0,
            idle_skip: 0,
            packets: Vec::new(),
            secs: 0.0,
            syms: Vec::new(),
            work: Vec::new(),
        }
    }

    pub fn ready(&self) -> bool {
        self.rate >= 39.0e6
    }

    pub fn reset(&mut self) {
        let sel = self.select;
        *self = IsdbsRx::new(self.rate);
        self.select = sel;
    }

    pub fn cfo_hz(&self) -> f64 {
        self.cfo * SYMBOL_RATE
    }
    pub fn snr_db(&self) -> f64 {
        if self.snr_lin > 0.0 {
            10.0 * (self.snr_lin as f64).log10()
        } else {
            0.0
        }
    }
    pub fn take_time(&mut self) -> f64 {
        std::mem::take(&mut self.secs)
    }

    pub fn feed(&mut self, x: &[Complex32]) {
        if !self.ready() || x.is_empty() {
            return;
        }
        let mut x = x;
        while !x.is_empty() {
            if !self.locked && self.idle_skip > 0 {
                let k = (self.idle_skip as usize).min(x.len());
                x = &x[k..];
                self.idle_skip -= k as u64;
                if self.idle_skip > 0 {
                    break;
                }
                self.front.reset();
            }
            let k = if self.locked {
                x.len()
            } else {
                x.len().min(32768)
            };
            let (a, b) = x.split_at(k);
            x = b;
            self.syms.clear();
            let mut s = std::mem::take(&mut self.syms);
            self.front.process(a, &mut s);
            self.sy.extend_from_slice(&s);
            self.syms = s;
            self.run();
        }
        if self.sy.len() > 8 * FRAME_SYMS {
            let cut = self.sy.len() - 4 * FRAME_SYMS;
            self.sy.drain(..cut);
            self.head = self.head.saturating_sub(cut);
        }
        if let Some(sel) = self.select
            && self.cfg.valid
            && self.active != Some(sel)
            && self.cfg.packets_of(sel) > 0
        {
            let t = self.cfg;
            self.apply_config(&t);
        }
    }

    fn run(&mut self) {
        loop {
            if !self.locked && self.idle_skip > 0 {
                break;
            }
            let progressed = if self.locked {
                self.frame()
            } else {
                self.search()
            };
            if !progressed {
                break;
            }
            if self.head > FRAME_SYMS * 2 + 4096 {
                let cut = self.head - BACK;
                self.sy.drain(..cut);
                self.head -= cut;
            }
        }
    }

    fn header_at(y: &[Complex32], f: f64) -> f64 {
        let mut h = Vec::new();
        derotate(&y[..HEADER_SYMS], f, &mut h);
        let (_, c1, _) = sync_metric(&h);
        let m = c1.norm();
        if m < 1e-9 {
            return 0.0;
        }
        let r = c1.conj() / m;
        for v in h.iter_mut() {
            *v *= r;
        }
        header_quality(&h)
    }

    fn refine_cfo(f: &[Complex32]) -> (f64, f64) {
        let c: Vec<(f64, f64)> = (0..BLOCKS).map(|j| burst_sq(f, j)).collect();
        let total: f64 = c.iter().map(|z| z.0 * z.0 + z.1 * z.1).sum();
        let (mut best_v, mut best_f) = (-1.0, 0.0);
        for q in -121i32..=121 {
            let fr = q as f64 * 1e-5;
            let w = -TWO_PI * 2.0 * fr * BLOCK_SYMS as f64;
            let (ar, ai) = c.iter().enumerate().fold((0.0, 0.0), |acc, (j, z)| {
                let (s, co) = (w * j as f64).sin_cos();
                (acc.0 + z.0 * co - z.1 * s, acc.1 + z.0 * s + z.1 * co)
            });
            let v = ar * ar + ai * ai;
            if v > best_v {
                best_v = v;
                best_f = fr;
            }
        }
        let coh = if total > 1e-9 {
            best_v / (BLOCKS as f64 * total)
        } else {
            0.0
        };
        (best_f, coh)
    }

    fn search(&mut self) -> bool {
        if self.sy.len() - self.head < SEARCH_WIN {
            return false;
        }
        let w = self.sy[self.head..self.head + SEARCH_WIN].to_vec();
        let (c8, ratio) = coarse_cfo(&w);
        let mut cands = Vec::new();
        if ratio > 10.0 {
            // the 8th power folds every 1/8 cycle per symbol (3.6 MHz): the neighbours too
            cands.extend([c8, c8 + 0.125, c8 - 0.125]);
        }
        cands.push(0.0);
        let grid = self.failures % 4 == 3;
        if grid {
            for k in 1..=14 {
                cands.push(k as f64 * 0.0048);
                cands.push(-(k as f64) * 0.0048);
            }
        }
        let mut best: Option<(usize, f64, f64)> = None;
        let mut d = Vec::new();
        for f in cands {
            derotate(&w, f, &mut d);
            let Some((pos, _)) = find_sync(&d) else {
                continue;
            };
            let (fres, coh) = Self::refine_cfo(&d[pos..pos + FRAME_SYMS]);
            if coh < 0.2 {
                continue;
            }
            let (mut q, mut fb) = (f64::NEG_INFINITY, 0.0);
            for k in -8i32..=8 {
                let ff = fres + k as f64 / (2.0 * BLOCK_SYMS as f64);
                let v =
                    Self::header_at(&d[pos..], ff) + Self::header_at(&d[pos + FRAME_SYMS..], ff);
                if v > q {
                    q = v;
                    fb = ff;
                }
            }
            if best.is_none_or(|b| q > b.2) {
                best = Some((pos, f + fb, q));
            }
        }
        match best {
            Some((pos, f, q)) if q >= 0.5 => {
                self.failures = 0;
                self.locked = true;
                self.cfo = f;
                self.misses = 0;
                self.front.set_narrow(true);
                self.head += pos;
                self.collecting = false;
                self.next_frame = 0;
            }
            _ => {
                self.failures += 1;
                let syms = if grid { GRID_SKIP_SYMS } else { IDLE_SKIP_SYMS };
                self.idle_skip = (syms * self.rate / SYMBOL_RATE) as u64;
                self.sy.clear();
                self.head = 0;
            }
        }
        true
    }

    fn frame(&mut self) -> bool {
        let need = FRAME_SYMS + EXTRA + 8;
        if self.sy.len() - self.head < need {
            return false;
        }
        // local alignment: the header may have moved a few symbols
        let mut shift = 0i64;
        let mut t = Vec::new();
        let (mut m0, mut best_m) = (0.0, 0.0);
        for d in -3i64..=3 {
            let st = self.head as i64 + d;
            if st < 0 {
                continue;
            }
            derotate(
                &self.sy[st as usize..st as usize + HEADER_SYMS],
                self.cfo,
                &mut t,
            );
            let m = sync_metric(&t).0;
            if d == 0 {
                m0 = m;
            }
            if m > best_m {
                best_m = m;
                shift = d;
            }
        }
        if best_m < m0 + 0.1 {
            shift = 0;
            best_m = m0;
        }
        if best_m < 0.15 {
            self.head += FRAME_SYMS;
            self.collecting = false;
            self.misses += 1;
            if self.misses >= 3 {
                self.locked = false;
                self.cfg.valid = false;
                self.front.set_narrow(false);
            }
            return true;
        }
        self.misses = 0;
        self.head = (self.head as i64 + shift) as usize;
        let mut f = std::mem::take(&mut self.work);
        derotate(
            &self.sy[self.head..self.head + FRAME_SYMS + EXTRA],
            self.cfo,
            &mut f,
        );
        // carrier phase: W1 (known), then W2 / W3 and the bursts squared, each moved by half turns next to the one before
        let np = BLOCKS + 2;
        let mut pos = vec![0f64; np];
        let mut ph = vec![0f64; np];
        let mut z = vec![(0f64, 0f64); np];
        let (_, c1, c2) = sync_metric(&f);
        pos[0] = W1_TAIL_POS as f64 + 9.5;
        ph[0] = (c1.im as f64).atan2(c1.re as f64);
        pos[1] = W2_TAIL_POS as f64 + 9.5;
        let (a, b) = (c2.re as f64, c2.im as f64);
        z[1] = ((a * a - b * b) / 20.0, 2.0 * a * b / 20.0);
        for j in 0..BLOCKS {
            pos[j + 2] = (HEADER_SYMS + j * BLOCK_SYMS + BLOCK_DATA) as f64 + 1.5;
            z[j + 2] = burst_sq(&f, j);
        }
        for k in 1..np {
            let (mut ar, mut ai) = (0.0, 0.0);
            for q in k.saturating_sub(3).max(1)..=(k + 3).min(np - 1) {
                ar += z[q].0;
                ai += z[q].1;
            }
            let mut th = 0.5 * ai.atan2(ar);
            while th - ph[k - 1] > PI / 2.0 {
                th -= PI;
            }
            while th - ph[k - 1] < -PI / 2.0 {
                th += PI;
            }
            ph[k] = th;
        }
        let mut sm = vec![0f64; np];
        for k in 0..np {
            let (lo, hi) = (k.saturating_sub(4), (k + 4).min(np - 1));
            let (mut sx, mut sy2, mut sxx, mut sxy, mut n) = (0.0, 0.0, 0.0, 0.0, 0.0);
            for q in lo..=hi {
                let x = pos[q] - pos[k];
                sx += x;
                sy2 += ph[q];
                sxx += x * x;
                sxy += x * ph[q];
                n += 1.0;
            }
            let den = n * sxx - sx * sx;
            sm[k] = if den > 1e-9 {
                (sy2 - sx * (n * sxy - sx * sy2) / den) / n
            } else {
                ph[k]
            };
        }
        {
            let mut k = 0;
            let total = FRAME_SYMS + EXTRA;
            for i in 0..total {
                while k + 2 < np && i as f64 > pos[k + 1] {
                    k += 1;
                }
                let slp = (sm[k + 1] - sm[k]) / (pos[k + 1] - pos[k]);
                let a0 = sm[k] + slp * (i as f64 - pos[k]);
                let (s, c) = (-a0).sin_cos();
                f[i] *= Complex32::new(c as f32, s as f32);
            }
        }
        let slope = (sm[np - 1] - sm[0]) / (pos[np - 1] - pos[0]) / TWO_PI;
        if slope.is_finite() {
            self.cfo += 0.7 * slope;
        }
        // Es/N0 from the bursts (constant amplitude): second and fourth moments
        {
            let (mut m2, mut m4) = (0.0f64, 0.0f64);
            for j in 0..BLOCKS {
                for i in 0..BURST_SYMS {
                    let e = f[HEADER_SYMS + j * BLOCK_SYMS + BLOCK_DATA + i].norm_sqr() as f64;
                    m2 += e;
                    m4 += e * e;
                }
            }
            let n = (BLOCKS * BURST_SYMS) as f64;
            m2 /= n;
            m4 /= n;
            let sq = 2.0 * m2 * m2 - m4;
            if sq > 0.0 {
                let s = sq.sqrt();
                let nn = m2 - s;
                let v = if nn > 1e-9 { (s / nn) as f32 } else { 1e4 };
                self.snr_lin = if self.snr_lin > 0.0 {
                    0.8 * self.snr_lin + 0.2 * v
                } else {
                    v
                };
            }
        }
        let (t64, first, _) = decode_header(&f);
        self.frames += 1;
        if first {
            self.collecting = true;
            self.next_frame = 0;
        }
        if self.collecting {
            let fi = self.next_frame;
            self.tmcc_bits[fi * 64..fi * 64 + 64].copy_from_slice(&t64);
            self.first_of[fi] = first;
            std::mem::swap(&mut self.sf_data[fi], &mut f);
            self.next_frame += 1;
            if self.next_frame == FRAMES_PER_SUPER {
                self.finish_super();
                self.collecting = false;
            }
        }
        self.work = f;
        self.head += FRAME_SYMS;
        true
    }

    fn apply_config(&mut self, t: &Tmcc) {
        self.cfg = *t;
        self.layout = Layout::build(t);
        self.rows.clear();
        let (mut best_n, mut best_rel) = (0, None);
        for r in 0..MAX_STREAMS as u8 {
            let n = t.slots_of(r);
            if n == 0 {
                continue;
            }
            let m = t.mod_of(r).unwrap_or(UNUSED);
            let mut mixed = false;
            let mut br = 0.0;
            for s in 0..SLOTS {
                if t.slot_ts[s] == r && t.slot_mod(s) != UNUSED {
                    mixed |= t.slot_mod(s) != m;
                    br += slot_ts_bitrate(t.slot_mod(s));
                }
            }
            self.rows.push(StreamRow {
                rel: r,
                ts_id: t.ts_id[r as usize],
                slots: n,
                modulation: m,
                bitrate: br,
                mixed,
            });
            if t.packets_of(r) > best_n {
                best_n = t.packets_of(r);
                best_rel = Some(r);
            }
        }
        self.active = match self.select {
            Some(s) if t.packets_of(s) > 0 => Some(s),
            _ => best_rel,
        };
    }

    fn wanted(&self, s: usize) -> bool {
        Some(self.cfg.slot_ts[s]) == self.active && self.layout.ordinal[s].is_some()
    }

    /// The slot bytes (interleaved) of frame fi of the super-frame, wanted slots only.
    fn decode_frame(&self, fi: usize) -> Vec<u8> {
        let mut slot_bytes = vec![0u8; SLOTS * SLOT_BYTES];
        let f = &self.sf_data[fi];
        if f.len() < FRAME_SYMS + EXTRA {
            return slot_bytes;
        }
        let l = &self.layout;
        let total = l.total_steps + 6;
        let mut br = vec![Branch::default(); total];
        header_branches(f, &mut br, HEADER_BITS);
        let mut want = Vec::new();
        for s in 0..SLOTS {
            if !self.wanted(s) {
                continue;
            }
            let (Some(g), Some(o)) = (l.group[s], l.ordinal[s]) else {
                continue;
            };
            let gr = l.groups[g];
            let per = if gr.modulation == TC8PSK23 {
                SLOT_SYMS
            } else {
                SLOT_BYTES * 8
            };
            let a = gr.step0 + o * per;
            want.push((a, a + per));
        }
        if want.is_empty() {
            return slot_bytes;
        }
        for (g, gr) in l.groups.iter().enumerate() {
            let need = want
                .iter()
                .any(|w| w.0 < gr.step0 + gr.steps + MARGIN && w.1 + MARGIN > gr.step0);
            if need {
                group_branches(l, g, f, &mut br[gr.step0..]);
            }
        }
        header_branches(&f[FRAME_SYMS..], &mut br[l.total_steps..], 6);
        let mut forced = vec![-1i8; total];
        for i in 0..6 {
            forced[l.total_steps + i] = ((W1 >> (15 - i)) & 1) as i8;
        }
        let end = if self.first_of[fi] { W2 } else { W3 };
        let hs = (0..16).fold(0, |s, i| conv_next(s, ((end >> (15 - i)) & 1) as u32));
        want.sort();
        let mut win: Vec<(usize, usize)> = Vec::new();
        for w in &want {
            let a = HEADER_BITS.max(w.0.saturating_sub(MARGIN));
            let b = total.min(w.1 + MARGIN);
            match win.last_mut() {
                Some(last) if a <= last.1 => last.1 = last.1.max(b),
                _ => win.push((a, b)),
            }
        }
        let mut bits = vec![0u8; total];
        let mut states = vec![0u8; total + 1];
        for &(a, b) in &win {
            viterbi(
                &br[a..b],
                (a == HEADER_BITS).then_some(hs),
                (b == total).then_some(w1_state()),
                &forced[a..b],
                &mut bits[a..b],
                Some(&mut states[a..=b]),
            );
        }
        let mut wb = vec![0u8; SLOT_SYMS];
        for s in 0..SLOTS {
            if !self.wanted(s) {
                continue;
            }
            let (Some(g), Some(o)) = (l.group[s], l.ordinal[s]) else {
                continue;
            };
            let gr = l.groups[g];
            let out = &mut slot_bytes[s * SLOT_BYTES..(s + 1) * SLOT_BYTES];
            if gr.modulation == TC8PSK23 {
                let a = o * SLOT_SYMS;
                let st = gr.step0 + a;
                tc8_uncoded(
                    l,
                    g,
                    f,
                    &states[st..],
                    &bits[st..],
                    a,
                    a + SLOT_SYMS,
                    &mut wb,
                );
                for (k, ob) in out.iter_mut().enumerate() {
                    let mut v = 0u32;
                    for q in 0..4 {
                        v = (v << 2) | ((wb[4 * k + q] as u32) << 1) | bits[st + 4 * k + q] as u32;
                    }
                    *ob = v as u8;
                }
            } else {
                let a = gr.step0 + o * SLOT_BYTES * 8;
                for (k, ob) in out.iter_mut().enumerate() {
                    *ob = bits[a + 8 * k..a + 8 * k + 8]
                        .iter()
                        .fold(0u8, |v, &b| (v << 1) | b);
                }
            }
        }
        slot_bytes
    }

    fn finish_super(&mut self) {
        let pr = tmcc_prbs();
        let c: Vec<u8> = (0..TMCC_CODED).map(|i| self.tmcc_bits[i] ^ pr[i]).collect();
        let t = tmcc_decode(&c).and_then(|info| tmcc_unpack(&info));
        if t.is_some() {
            self.tmcc_good += 1;
        } else {
            self.tmcc_bad += 1;
        }
        // it describes the super-frame after next: the one for this super-frame came two super-frames ago
        self.hist[2] = self.hist[1];
        self.hist[1] = self.hist[0];
        self.hist[0] = t.unwrap_or_default();
        let use_t = if self.hist[2].valid {
            self.hist[2]
        } else if self.hist[1].valid {
            self.hist[1]
        } else {
            self.hist[0]
        };
        self.super_frames += 1;
        let secs = FRAMES_PER_SUPER as f64 * FRAME_SECONDS;
        self.secs += secs;
        if !use_t.valid {
            return;
        }
        if !self.cfg.valid || use_t != self.cfg {
            self.apply_config(&use_t);
        }
        if !self.layout.ok || self.active.is_none() {
            return;
        }
        let inter: Vec<Vec<u8>> = (0..FRAMES_PER_SUPER)
            .into_par_iter()
            .map(|fi| self.decode_frame(fi))
            .collect();
        for fi in 0..FRAMES_PER_SUPER {
            for s in 0..SLOTS {
                if !self.wanted(s) {
                    continue;
                }
                let mut blk = [0u8; 204];
                blk[0] = 0x47;
                for j in 0..SLOT_BYTES {
                    let (ff, k) = interleave_pos(fi, j);
                    blk[j + 1] = inter[ff][s * SLOT_BYTES + k] ^ prbs_byte(fi, s, j + 1);
                }
                let r = RS.decode(&mut blk, false);
                let mut data = [0u8; 188];
                data.copy_from_slice(&blk[..188]);
                data[0] = 0x47;
                if r < 0 {
                    self.rs_failed += 1;
                } else {
                    self.rs_ok += 1;
                }
                self.packets.push(Packet { ok: r >= 0, data });
            }
        }
        if self.packets.len() > 100_000 {
            let cut = self.packets.len() - 50_000;
            self.packets.drain(..cut);
        }
    }
}
