// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Meteor-M LRPT receiver (port of core/src/meteor/meteor_rx.cpp).
//!
//! Mixed to 0 Hz and decimated to 3 - 5 samples a symbol; a coarse carrier search (for OQPSK the two
//! lines of the squared signal, else the raised-cosine shape fitted to the averaged spectrum); root
//! raised cosine (alpha 0.6), Gardner timing with cubic interpolation, a Costas loop whose frequency is
//! handed to the mixer (Doppler), soft symbols. QPSK 72k (N2), OQPSK 72k with NRZ-M (N2-3, N2-4) or
//! OQPSK 80k with NRZ-M, sync markers and the 36 x 2048 convolutional interleaver; automatic tries them
//! in turn. The phase ambiguity is settled with the encoded sync word, then Viterbi, frames,
//! Reed-Solomon (conventional basis), packets and the JPEG-coded MSU-MR strips.

use super::proto::*;
use crate::apt::parse_bool;
use crate::ccsds::{self, PacketDemux, Viterbi, xform};
use crate::util::{Picture, finite, sat8};
use onair_core::{Complex32, Error, ImageOut, ModeId, Param, Receiver, Result, RxOutput, RxStatus};
use rustfft::FftPlanner;
use rustfft::num_complex::Complex64;
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("meteor_m_lrpt");
pub const RATE: f64 = 288_000.0;

const ALPHA: f64 = 0.6;
const PUB_SEC: f64 = 0.25;
const HAND_OVER: f64 = 0.003;
const HIST: usize = 4096;
const ACQ_LOG2: u32 = 10;
const ACQ_N: usize = 1 << ACQ_LOG2;
const ACQ_BLOCKS: usize = 48;
const LINE_HOLD: f64 = 300.0;
const LINE_HOLD_SEC: f64 = 1.0;
const ASM_ERR: u32 = 10;
const LINE_BN: f64 = 0.002;
const LINE_KP: f64 = 0.25;
const NARROW_BN: f64 = 0.002;
const NARROW_KP: f64 = 0.25;
const LINE_N: usize = 1 << 15;
const MAX_ROWS: usize = 1000;
const FRAME_SYMS: usize = 8192;

pub const VIEWS: [&str; 12] = [
    "automatic",
    "123",
    "125",
    "1",
    "2",
    "3",
    "4",
    "5",
    "6",
    "124",
    "vegetation",
    "avhrr221",
];

fn rrc_tap(t: f64, a: f64) -> f64 {
    crate::util::rrc(t, a)
}

#[derive(Clone, Debug)]
struct Fir {
    h: Vec<f32>,
    buf: Vec<Complex32>,
    n: usize,
    pos: usize,
    d: usize,
    ph: usize,
}

impl Fir {
    fn new(h: Vec<f32>, d: usize) -> Self {
        let n = h.len().max(1);
        Fir {
            h,
            buf: vec![Complex32::new(0.0, 0.0); 2 * n],
            n,
            pos: 0,
            d: d.max(1),
            ph: 0,
        }
    }
    fn push(&mut self, x: Complex32) -> Option<Complex32> {
        self.buf[self.pos] = x;
        self.buf[self.pos + self.n] = x;
        self.pos = if self.pos + 1 == self.n {
            0
        } else {
            self.pos + 1
        };
        self.ph += 1;
        if self.ph < self.d {
            return None;
        }
        self.ph = 0;
        let b = &self.buf[self.pos..self.pos + self.n];
        let (mut re, mut im) = (0f32, 0f32);
        for (v, h) in b.iter().zip(&self.h) {
            re += v.re * h;
            im += v.im * h;
        }
        Some(Complex32::new(re, im))
    }
}

#[inline]
fn sgn(v: f32) -> f32 {
    if v >= 0.0 { 1.0 } else { -1.0 }
}

#[inline]
fn diff_soft(x: i32, px: i32) -> i32 {
    let m = x.abs().min(px.abs());
    if (x >= 0) == (px >= 0) { m } else { -m }
}

/// The transform on the raw pairs that matches transform t found in the difference domain (N2-x).
fn raw_transform(t: usize) -> Option<usize> {
    (0..8).find(|&r| {
        (0..16).all(|s| {
            let a = if s & 1 != 0 { 1 } else { -1 };
            let b = if s & 2 != 0 { 1 } else { -1 };
            let pa = if s & 4 != 0 { 1 } else { -1 };
            let pb = if s & 8 != 0 { 1 } else { -1 };
            let (ta, tb) = xform(t, diff_soft(a, pa), -diff_soft(b, pb));
            let (ra, rb) = xform(r, a, b);
            let (pra, prb) = xform(r, pa, pb);
            (ta > 0) == ((ra > 0) != (pra > 0)) && (tb > 0) == ((rb > 0) != (prb > 0))
        })
    })
}

pub struct LrptReceiver {
    pub rate: f64,
    mod_setting: u8,
    md: u8,
    rs: f64,
    oqpsk: bool,
    diff: bool,
    inter: bool,
    // front end
    rot: Complex64,
    step: Complex64,
    coarse_hz: f64,
    fd: f64,
    sps: f64,
    lpf: Fir,
    rrc: Fir,
    hist: Vec<Complex32>,
    h_n: i64,
    tau: f64,
    sps_est: f64,
    theta: f64,
    omega: f64,
    alpha: f64,
    beta: f64,
    kp: f64,
    ki: f64,
    amp: f32,
    prev_i: f32,
    prev_q: f32,
    n_sym: i64,
    lock_avg: f32,
    var_avg: f32,
    m2: f64,
    m4: f64,
    coarse_done: bool,
    acq_buf: Vec<Complex32>,
    psd: Vec<f32>,
    acq_blocks: usize,
    ln_z: Vec<Complex32>,
    ln_tries: u32,
    ln_start: i64,
    hold_sym: i64,
    line_hz: f64,
    line_hold: bool,
    narrowed: bool,
    // chain
    diff_prev_a: i32,
    diff_prev_b: i32,
    mk_ring: Vec<i8>,
    mk_n: i64,
    mk_last: i64,
    mk_lock: bool,
    mk_t: usize,
    mk_pos: usize,
    mk_bad: u32,
    mk_err: u32,
    mk_pair: u8,
    mk_pair_buf: i8,
    deint: Vec<i8>,
    de_j: i64,
    de_half: u8,
    de_first: i8,
    skip_to_marker: bool,
    pairs: Vec<i8>,
    pairs_since: usize,
    search_lock: bool,
    xt: usize,
    raw_t: Option<usize>,
    slip: bool,
    held_b: i8,
    bad_run: u32,
    nrzm_prev: u8,
    vit: Viterbi,
    sr: u32,
    in_frame: bool,
    inv: bool,
    frame_lock: bool,
    frame_bits: usize,
    misses: u32,
    frame: Vec<u8>,
    since_frame: i64,
    last_good: f64,
    last_asm: f64,
    mod_start: f64,
    lock_lost: f64,
    demux: Vec<PacketDemux>,
    // picture
    pic: Picture,
    ch_packets: [u64; NUM_CHANNELS],
    rows: StripRows,
    view: String,
    // counters
    n_in: i64,
    next_report: i64,
    pub frames_ok: u64,
    pub frames_bad: u64,
    rs_corrected: u64,
    packets: u64,
    scid: Option<u32>,
    last_q: i32,
    power: f64,
    n_power: u64,
    level_db: f32,
}

impl LrptReceiver {
    pub fn new(rate: f64) -> Self {
        let mut r = LrptReceiver {
            rate: if rate.is_finite() && rate > 0.0 {
                rate
            } else {
                RATE
            },
            mod_setting: 0,
            md: 1,
            rs: 72000.0,
            oqpsk: true,
            diff: true,
            inter: false,
            rot: Complex64::new(1.0, 0.0),
            step: Complex64::new(1.0, 0.0),
            coarse_hz: 0.0,
            fd: 0.0,
            sps: 4.0,
            lpf: Fir::new(vec![1.0], 1),
            rrc: Fir::new(vec![1.0], 1),
            hist: vec![Complex32::new(0.0, 0.0); HIST],
            h_n: 0,
            tau: 0.0,
            sps_est: 4.0,
            theta: 0.0,
            omega: 0.0,
            alpha: 0.0,
            beta: 0.0,
            kp: 0.0,
            ki: 0.0,
            amp: 0.0,
            prev_i: 0.0,
            prev_q: 0.0,
            n_sym: 0,
            lock_avg: 0.0,
            var_avg: 1.0,
            m2: 1.0,
            m4: 2.0,
            coarse_done: false,
            acq_buf: Vec::new(),
            psd: vec![0.0; ACQ_N],
            acq_blocks: 0,
            ln_z: Vec::new(),
            ln_tries: 0,
            ln_start: 0,
            hold_sym: 0,
            line_hz: 0.0,
            line_hold: false,
            narrowed: false,
            diff_prev_a: 0,
            diff_prev_b: 0,
            mk_ring: Vec::new(),
            mk_n: 0,
            mk_last: 0,
            mk_lock: false,
            mk_t: 0,
            mk_pos: 0,
            mk_bad: 0,
            mk_err: 0,
            mk_pair: 0,
            mk_pair_buf: 0,
            deint: Vec::new(),
            de_j: 0,
            de_half: 0,
            de_first: 0,
            skip_to_marker: false,
            pairs: Vec::new(),
            pairs_since: 0,
            search_lock: false,
            xt: 0,
            raw_t: None,
            slip: false,
            held_b: 0,
            bad_run: 0,
            nrzm_prev: 0,
            vit: Viterbi::new(),
            sr: 0,
            in_frame: false,
            inv: false,
            frame_lock: false,
            frame_bits: 0,
            misses: 0,
            frame: vec![0; 1020],
            since_frame: 0,
            last_good: -1e9,
            last_asm: -1e9,
            mod_start: 0.0,
            lock_lost: 0.0,
            demux: vec![PacketDemux::default(); 64],
            pic: Picture::new("lrpt", "MSU-MR", IMAGE_WIDTH, NUM_CHANNELS, MAX_ROWS * 8),
            ch_packets: [0; NUM_CHANNELS],
            rows: StripRows::default(),
            view: "automatic".into(),
            n_in: 0,
            next_report: 0,
            frames_ok: 0,
            frames_bad: 0,
            rs_corrected: 0,
            packets: 0,
            scid: None,
            last_q: 0,
            power: 0.0,
            n_power: 0,
            level_db: -200.0,
        };
        r.set_mod(1);
        r.init_demod();
        r
    }

    pub fn set_modulation(&mut self, m: u8) {
        self.mod_setting = m.min(3);
        self.set_mod(if m == 0 { 1 } else { m.min(3) });
        self.coarse_hz = 0.0;
        self.init_demod();
        self.mod_start = self.now();
    }

    pub fn picture(&self) -> &Picture {
        &self.pic
    }

    fn now(&self) -> f64 {
        self.n_in as f64 / self.rate
    }

    fn set_mod(&mut self, m: u8) {
        self.md = m;
        self.rs = if m == 3 { 80000.0 } else { 72000.0 };
        self.oqpsk = m != 2;
        self.diff = m != 2;
        self.inter = m == 3;
    }

    fn loop_gains(&mut self, bn: f64) {
        let (a, b) = crate::util::loop_gains(bn, 0.707);
        self.alpha = a;
        self.beta = b;
    }

    fn set_step(&mut self) {
        let w = -2.0 * PI * self.coarse_hz / self.rate;
        self.step = Complex64::new(w.cos(), w.sin());
    }

    fn init_demod(&mut self) {
        let rate = self.rate;
        let dec = ((rate / (4.0 * self.rs)).floor() as usize).max(1);
        self.fd = rate / dec as f64;
        self.sps = self.fd / self.rs;
        let bw1 = self.rs * (1.0 + ALPHA) / 2.0;
        let df = (self.fd - 2.0 * bw1).max(0.2 * self.fd);
        let n = (2 * ((3.5 * rate / df / 2.0).ceil() as usize) + 1).clamp(9, 401);
        let mut h = vec![0f32; n];
        let mut sum = 0.0;
        let fc = (self.fd / 2.0) / rate;
        for (i, hv) in h.iter_mut().enumerate() {
            let t = i as f64 - (n - 1) as f64 / 2.0;
            let w = 0.54 - 0.46 * (2.0 * PI * i as f64 / (n - 1) as f64).cos();
            let s = if t.abs() < 1e-9 {
                2.0 * fc
            } else {
                (2.0 * PI * fc * t).sin() / (PI * t)
            };
            *hv = (s * w) as f32;
            sum += s * w;
        }
        for v in h.iter_mut() {
            *v = (*v as f64 / sum) as f32;
        }
        if dec == 1 {
            h = vec![1.0];
        }
        self.lpf = Fir::new(h, dec);
        let m = 2 * ((6.0 * self.sps).ceil() as usize) + 1;
        let mut g = vec![0f32; m];
        let mut e = 0.0;
        for (i, gv) in g.iter_mut().enumerate() {
            let t = (i as f64 - (m - 1) as f64 / 2.0) / self.sps;
            *gv = rrc_tap(t, ALPHA) as f32;
            e += *gv as f64;
        }
        for v in g.iter_mut() {
            *v = (*v as f64 / e) as f32;
        }
        self.rrc = Fir::new(g, 1);
        self.hist.fill(Complex32::new(0.0, 0.0));
        self.h_n = 0;
        self.tau = 8.0;
        self.sps_est = self.sps;
        self.theta = 0.0;
        self.omega = 0.0;
        self.amp = 0.0;
        self.prev_i = 0.0;
        self.prev_q = 0.0;
        self.n_sym = 0;
        self.lock_avg = 0.0;
        self.var_avg = 1.0;
        self.m2 = 1.0;
        self.m4 = 2.0;
        self.loop_gains(0.02);
        self.kp = 0.02 * self.sps;
        self.ki = 2e-5 * self.sps;
        self.coarse_done = false;
        self.acq_buf.clear();
        self.acq_blocks = 0;
        self.psd = vec![0.0; ACQ_N];
        self.ln_z.clear();
        self.ln_tries = 0;
        self.hold_sym = 0;
        self.line_hold = false;
        self.narrowed = false;
        self.set_step();
        self.reset_chain();
    }

    fn reset_chain(&mut self) {
        self.diff_prev_a = 0;
        self.diff_prev_b = 0;
        self.mk_ring = if self.inter {
            vec![0; 80 * 48]
        } else {
            Vec::new()
        };
        self.mk_n = 0;
        self.mk_last = 0;
        self.mk_lock = false;
        self.mk_pos = 0;
        self.mk_bad = 0;
        self.mk_pair = 0;
        self.deint = Vec::new();
        self.de_j = 0;
        self.de_half = 0;
        self.pairs.clear();
        self.pairs_since = 0;
        self.search_lock = false;
        self.raw_t = None;
        self.nrzm_prev = 0;
        self.vit.reset();
        self.sr = 0;
        self.in_frame = false;
        self.frame_lock = false;
        self.frame_bits = 0;
        self.misses = 0;
        self.since_frame = 0;
        for d in &mut self.demux {
            d.reset();
        }
    }

    // ---- coarse carrier: the raised-cosine shape fitted to the averaged spectrum
    fn coarse_sample(&mut self, y: Complex32) {
        self.acq_buf.push(y);
        if self.acq_buf.len() < ACQ_N {
            return;
        }
        let mut b: Vec<rustfft::num_complex::Complex<f32>> = self
            .acq_buf
            .drain(..)
            .enumerate()
            .map(|(i, v)| {
                let w = (0.5 - 0.5 * (2.0 * PI * i as f64 / ACQ_N as f64).cos()) as f32;
                rustfft::num_complex::Complex::new(v.re * w, v.im * w)
            })
            .collect();
        FftPlanner::<f32>::new()
            .plan_fft_forward(ACQ_N)
            .process(&mut b);
        for (p, v) in self.psd.iter_mut().zip(&b) {
            let x = v.norm_sqr();
            if x.is_finite() {
                *p += x;
            }
        }
        self.acq_blocks += 1;
        if self.acq_blocks < ACQ_BLOCKS {
            return;
        }
        self.acq_blocks = 0;
        let bin = self.fd / ACQ_N as f64;
        let (f1, f2) = (self.rs * (1.0 - ALPHA) / 2.0, self.rs * (1.0 + ALPHA) / 2.0);
        let max_shift = ((15000.0 / bin).min((self.fd / 2.0 - f2) / bin) as i64).max(1);
        let mut c = vec![0f64; (2 * max_shift + 1) as usize];
        let half = ACQ_N as i64 / 2;
        for s in -max_shift..=max_shift {
            let mut acc = 0.0;
            for k in -half..half {
                let f = ((k - s) as f64 * bin).abs();
                if f >= f2 {
                    continue;
                }
                let tpl = if f <= f1 {
                    1.0
                } else {
                    0.5 * (1.0 + (PI * (f - f1) / (self.rs * ALPHA)).cos())
                };
                acc += tpl * self.psd[(k + ACQ_N as i64) as usize % ACQ_N] as f64;
            }
            c[(s + max_shift) as usize] = acc;
        }
        let mut bi = 0;
        for i in 1..c.len() {
            if c[i] > c[bi] {
                bi = i;
            }
        }
        let mut frac = 0.0;
        if bi > 0 && bi + 1 < c.len() {
            let (a, b, d) = (c[bi - 1], c[bi], c[bi + 1]);
            let den = a - 2.0 * b + d;
            if den < 0.0 {
                frac = 0.5 * (a - d) / den;
            }
        }
        let est = (bi as f64 - max_shift as f64 + frac) * bin;
        self.psd.fill(0.0);
        if est.is_finite() {
            self.coarse_hz += est;
        }
        self.set_step();
        self.coarse_done = true;
        self.theta = 0.0;
        self.omega = 0.0;
        self.n_sym = 0;
        self.loop_gains(0.02);
    }

    // ---- OQPSK: carrier, clock and timing from the two lines of the squared matched-filter output
    fn line_sample(&mut self, z: Complex32) {
        if self.ln_z.is_empty() {
            self.ln_start = self.h_n - 1;
        }
        self.ln_z.push(z);
        if self.ln_z.len() < LINE_N {
            return;
        }
        let zs = std::mem::take(&mut self.ln_z);
        let mut b: Vec<rustfft::num_complex::Complex<f32>> = zs
            .iter()
            .enumerate()
            .map(|(i, &v)| {
                let q = v * v;
                let w = (0.5 - 0.5 * (2.0 * PI * i as f64 / LINE_N as f64).cos()) as f32;
                rustfft::num_complex::Complex::new(q.re * w, q.im * w)
            })
            .collect();
        FftPlanner::<f32>::new()
            .plan_fft_forward(LINE_N)
            .process(&mut b);
        let bin = self.fd / LINE_N as f64;
        let n = LINE_N as i64;
        let p = |k: i64| -> f64 {
            let v = b[k.rem_euclid(n) as usize];
            v.re as f64 * v.re as f64 + v.im as f64 * v.im as f64
        };
        let s0 = (self.rs / bin).round() as i64;
        let j = ((2e-3 * self.rs / bin).ceil() as i64).max(1);
        let max_c = ((2.0 * 15000.0 / bin)
            .min((self.fd / 2.0 - self.rs - 2.0 * j as f64 * bin) / bin - s0 as f64))
            as i64;
        if max_c < 0 {
            self.ln_tries += 1;
            return;
        }
        let mut mean = 0.0;
        for k in -max_c - s0 - j..=max_c + s0 + j {
            mean += p(k);
        }
        mean /= (2 * (max_c + s0 + j) + 1) as f64;
        let (mut best, mut bp, mut bm) = (-1.0, 0i64, 0i64);
        for c in -max_c..=max_c {
            let (mut pp, mut pm, mut kp_, mut km_) = (-1.0, -1.0, 0, 0);
            for jj in -j..=j {
                let a = p(c + s0 + jj);
                let bb = p(c - s0 - jj);
                if a > pp {
                    pp = a;
                    kp_ = c + s0 + jj;
                }
                if bb > pm {
                    pm = bb;
                    km_ = c - s0 - jj;
                }
            }
            if pp + pm > best {
                best = pp + pm;
                bp = kp_;
                bm = km_;
            }
        }
        let found = mean > 0.0 && mean.is_finite() && p(bp) > 12.0 * mean && p(bm) > 12.0 * mean;
        if !found {
            self.ln_tries += 1;
            if self.ln_tries >= 2 {
                self.acq_buf.clear();
                self.acq_blocks = 0;
                self.psd.fill(0.0);
            }
            return;
        }
        let refine = |k: i64| {
            let (a, b2, d) = (p(k - 1).sqrt(), p(k).sqrt(), p(k + 1).sqrt());
            let den = a - 2.0 * b2 + d;
            k as f64 + if den < 0.0 { 0.5 * (a - d) / den } else { 0.0 }
        };
        let fp = refine(bp) * bin;
        let fm = refine(bm) * bin;
        let df = (fp + fm) / 4.0;
        let rs_est = (fp - fm) / 2.0;
        let (mut ap, mut am) = (Complex64::new(0.0, 0.0), Complex64::new(0.0, 0.0));
        {
            let sp = Complex64::from_polar(1.0, -2.0 * PI * fp / self.fd);
            let sm = Complex64::from_polar(1.0, -2.0 * PI * fm / self.fd);
            let (mut rp, mut rm) = (Complex64::new(1.0, 0.0), Complex64::new(1.0, 0.0));
            for (i, &z) in zs.iter().enumerate() {
                let q = z * z;
                let qd = Complex64::new(q.re as f64, q.im as f64);
                ap += qd * rp;
                am += qd * rm;
                rp *= sp;
                rm *= sm;
                if i & 1023 == 1023 {
                    rp /= rp.norm();
                    rm /= rm.norm();
                }
            }
        }
        let t_ = (self.fd / rs_est).clamp(self.sps * 0.995, self.sps * 1.005);
        if !t_.is_finite() || !df.is_finite() {
            return;
        }
        let t0 = -(ap * am.conj()).arg() / (4.0 * PI) * t_;
        self.coarse_hz += df;
        self.set_step();
        self.sps_est = t_;
        let now = self.h_n as f64 + 4.0;
        let mut t = self.ln_start as f64 + t0;
        t += ((now - t) / (t_ / 2.0)).ceil() * (t_ / 2.0);
        self.tau = t;
        self.prev_i = 0.0;
        self.prev_q = 0.0;
        self.coarse_done = true;
        self.theta = 0.0;
        self.omega = 0.0;
        self.n_sym = 0;
        self.loop_gains(LINE_BN);
        self.kp = 0.02 * self.sps * LINE_KP;
        self.ki = 2e-5 * self.sps * LINE_KP * LINE_KP;
        self.narrowed = true;
        self.hold_sym = (0.05 * self.rs) as i64;
        self.line_hz = self.coarse_hz;
        self.line_hold = true;
    }

    fn decimated(&mut self, y: Complex32) {
        if !self.coarse_done && (!self.oqpsk || self.ln_tries >= 2) {
            self.coarse_sample(y);
            return;
        }
        let Some(z) = self.rrc.push(y) else { return };
        self.hist[(self.h_n as usize) & (HIST - 1)] = z;
        self.h_n += 1;
        if !self.coarse_done {
            self.line_sample(z);
            return;
        }
        if self.amp <= 0.0 {
            self.amp = 1e-9;
        }
        let mut guard = 0;
        while self.tau + self.sps_est / 2.0 + 3.0 < self.h_n as f64 && guard < 16 {
            guard += 1;
            if self.tau - self.sps_est - 2.0 < (self.h_n - HIST as i64) as f64
                || !self.tau.is_finite()
            {
                self.tau = self.h_n as f64 - self.sps_est;
                continue;
            }
            self.symbol();
        }
    }

    fn interp(&self, t: f64) -> Complex32 {
        let i = t.floor() as i64;
        let mu = (t - i as f64) as f32;
        let at = |k: i64| self.hist[(k as usize) & (HIST - 1)];
        let (xm, x0, x1, x2) = (at(i - 1), at(i), at(i + 1), at(i + 2));
        let cm = -mu * (mu - 1.0) * (mu - 2.0) / 6.0;
        let c0 = (mu + 1.0) * (mu - 1.0) * (mu - 2.0) / 2.0;
        let c1 = -(mu + 1.0) * mu * (mu - 2.0) / 2.0;
        let c2 = (mu + 1.0) * mu * (mu - 1.0) / 6.0;
        xm * cm + x0 * c0 + x1 * c1 + x2 * c2
    }

    fn symbol(&mut self) {
        let t_ = self.sps_est;
        let rotm = |ph: f64| Complex32::new(ph.cos() as f32, -(ph.sin() as f32));
        let a = self.interp(self.tau) * rotm(self.theta);
        let m = self.interp(self.tau - t_ / 2.0) * rotm(self.theta - self.omega / 2.0);
        let (i, q, e_t) = if self.oqpsk {
            let q1 = self.interp(self.tau + t_ / 2.0) * rotm(self.theta + self.omega / 2.0);
            let (i, q) = (a.re, q1.im);
            (i, q, (self.prev_i - i) * m.re + (self.prev_q - q) * a.im)
        } else {
            let (i, q) = (a.re, a.im);
            (i, q, (self.prev_i - i) * m.re + (self.prev_q - q) * m.im)
        };
        self.prev_i = i;
        self.prev_q = q;
        let mag = 0.5 * (i.abs() + q.abs());
        if self.n_sym == 0 {
            self.amp = mag.max(1e-9);
        }
        if mag.is_finite() {
            self.amp += 0.002 * (mag - self.amp);
        }
        if !self.amp.is_finite() || self.amp < 1e-9 {
            self.amp = 1e-9;
        }
        let (i_n, q_n) = (i / self.amp, q / self.amp);
        let mut e_c = (sgn(i_n) * q_n - sgn(q_n) * i_n).clamp(-1.0, 1.0);
        if !e_c.is_finite() {
            e_c = 0.0;
        }
        self.theta += self.omega + self.alpha * e_c as f64;
        self.omega = (self.omega + self.beta * e_c as f64).clamp(-0.25, 0.25);
        if self.omega.abs() > HAND_OVER {
            self.coarse_hz += self.omega * self.rs / (2.0 * PI);
            if self.line_hold && self.n_sym > (self.rs * LINE_HOLD_SEC) as i64 {
                self.line_hold = false;
            }
            if self.line_hold {
                self.coarse_hz = self
                    .coarse_hz
                    .clamp(self.line_hz - LINE_HOLD, self.line_hz + LINE_HOLD);
            }
            self.set_step();
            self.omega = 0.0;
        }
        if self.theta > PI {
            self.theta -= 2.0 * PI;
        } else if self.theta < -PI {
            self.theta += 2.0 * PI;
        }
        if !self.theta.is_finite() {
            self.theta = 0.0;
        }
        let mut e_tn = (e_t / (self.amp * self.amp)).clamp(-1.0, 1.0);
        if !e_tn.is_finite() {
            e_tn = 0.0;
        }
        if self.hold_sym > 0 {
            self.hold_sym -= 1;
        } else {
            self.tau += self.kp * e_tn as f64;
            self.sps_est += self.ki * e_tn as f64;
        }
        self.tau += t_;
        self.sps_est = self.sps_est.clamp(self.sps * 0.995, self.sps * 1.005);
        self.n_sym += 1;
        if self.n_sym == (self.rs * 0.5) as i64 && !self.narrowed {
            self.loop_gains(0.004);
            self.kp *= 0.25;
            self.ki *= 0.0625;
        }
        let r2 = i_n * i_n + q_n * q_n;
        if r2 > 1e-6 && r2.is_finite() {
            let re4 =
                (i_n * i_n - q_n * q_n) * (i_n * i_n - q_n * q_n) - 4.0 * i_n * i_n * q_n * q_n;
            self.lock_avg += 0.002 * (-re4 / (r2 * r2) - self.lock_avg);
            let dv = (i_n.abs() - 1.0).powi(2) + (q_n.abs() - 1.0).powi(2);
            self.var_avg += 0.002 * (0.5 * dv - self.var_avg);
            let (i2, q2) = (i_n as f64 * i_n as f64, q_n as f64 * q_n as f64);
            self.m2 += 0.002 * (0.5 * (i2 + q2) - self.m2);
            self.m4 += 0.002 * (0.5 * (i2 * i2 + q2 * q2) - self.m4);
        }
        self.soft_pair(sat8(i_n * 40.0), sat8(q_n * 40.0));
    }

    // ---- bit chain
    fn soft_pair(&mut self, a: i8, b: i8) {
        if self.inter {
            self.marker_bit(a);
            self.marker_bit(b);
            return;
        }
        self.after_deint(a, b);
    }

    fn after_deint(&mut self, a: i8, b: i8) {
        if self.search_lock {
            let (mut x, mut y) = (a, b);
            if self.slip {
                x = self.held_b;
                y = a;
                self.held_b = b;
            }
            self.locked_pair(x, y);
            return;
        }
        self.pairs.push(a);
        self.pairs.push(b);
        self.pairs_since += 1;
        let need = FRAME_SYMS * 2 + 64;
        if self.pairs.len() / 2 > 2 * need {
            let cut = self.pairs.len() - need * 2;
            self.pairs.drain(..cut);
        }
        if self.pairs_since >= 4096 && self.pairs.len() / 2 >= FRAME_SYMS + 64 {
            self.pairs_since = 0;
            self.ambiguity_search();
        }
    }

    fn locked_pair(&mut self, x: i8, y: i8) {
        if let Some(r) = self.raw_t {
            let (oa, ob) = xform(r, x as i32, y as i32);
            self.vit_push(oa, ob);
            return;
        }
        let (mut x, mut y) = (x as i32, y as i32);
        if self.diff {
            let ox = diff_soft(x, self.diff_prev_a);
            let oy = -diff_soft(y, self.diff_prev_b);
            self.diff_prev_a = x;
            self.diff_prev_b = y;
            x = ox;
            y = oy;
        }
        let (oa, ob) = xform(self.xt, x, y);
        self.vit_push(oa, ob);
    }

    fn marker_bit(&mut self, v: i8) {
        let l = self.mk_ring.len() as i64;
        if l == 0 {
            return;
        }
        self.mk_ring[(self.mk_n % l) as usize] = v;
        self.mk_n += 1;
        if !self.mk_lock {
            if self.mk_n & 1 == 0 && self.mk_n - self.mk_last >= 1600 && self.mk_n >= l {
                self.mk_last = self.mk_n;
                self.marker_search();
            }
            return;
        }
        if self.mk_pair == 0 {
            self.mk_pair_buf = v;
            self.mk_pair = 1;
            return;
        }
        self.mk_pair = 0;
        let (oa, ob) = xform(self.mk_t, self.mk_pair_buf as i32, v as i32);
        self.marker_data(oa.clamp(-127, 127) as i8);
        self.marker_data(ob.clamp(-127, 127) as i8);
    }

    fn marker_data(&mut self, v: i8) {
        if self.mk_pos < 8 {
            if (v > 0) != ((MARKER >> (7 - self.mk_pos)) & 1 != 0) {
                self.mk_err += 1;
            }
            self.mk_pos += 1;
            if self.mk_pos == 8 {
                self.mk_bad = if self.mk_err >= 3 {
                    self.mk_bad + 1
                } else {
                    self.mk_bad.saturating_sub(1)
                };
                self.mk_err = 0;
                if self.mk_bad > 10 {
                    self.mk_lock = false;
                    self.mk_bad = 0;
                }
            }
            return;
        }
        self.deint_push(v);
        self.mk_pos += 1;
        if self.mk_pos == MARKER_STRIDE {
            self.mk_pos = 0;
        }
    }

    fn marker_search(&mut self) {
        let l = self.mk_ring.len() as i64;
        let start = self.mk_n - l;
        let mut hb = vec![0u8; l as usize];
        let (mut best_score, mut best_w, mut best_t, mut best_off, mut best_p) =
            (-1i32, -1i32, 0usize, 0usize, 0i64);
        for pr in 0..2i64 {
            for t in 0..8 {
                let mut i = 0i64;
                while i + 2 < l {
                    let (oa, ob) = xform(
                        t,
                        self.mk_ring[((start + pr + i) % l) as usize] as i32,
                        self.mk_ring[((start + pr + i + 1) % l) as usize] as i32,
                    );
                    hb[i as usize] = (oa > 0) as u8;
                    hb[i as usize + 1] = (ob > 0) as u8;
                    i += 2;
                }
                for off in (0..MARKER_STRIDE).step_by(2) {
                    let (mut score, mut wt) = (0i32, 0i32);
                    let mut q = off as i64;
                    while q + 8 <= l - 2 {
                        let mut e = 0;
                        for k in 0..8 {
                            e += (hb[(q + k) as usize] != (MARKER >> (7 - k)) & 1) as i32;
                        }
                        score += (e <= 1) as i32;
                        wt += (2 - e).max(0);
                        q += MARKER_STRIDE as i64;
                    }
                    if wt > best_w {
                        best_w = wt;
                        best_score = score;
                        best_t = t;
                        best_off = off;
                        best_p = pr;
                    }
                }
            }
        }
        let periods = ((l - 2) / MARKER_STRIDE as i64) as i32;
        if best_score * 4 < periods * 3 {
            return;
        }
        self.mk_lock = true;
        self.mk_t = best_t;
        self.mk_bad = 0;
        self.mk_err = 0;
        if best_p != 0 {
            self.mk_pair_buf = self.mk_ring[((self.mk_n - 1) % l) as usize];
            self.mk_pair = 1;
        } else {
            self.mk_pair = 0;
        }
        self.mk_pos =
            ((l - 2 * best_p - best_off as i64).rem_euclid(MARKER_STRIDE as i64)) as usize;
        self.deint = vec![0; INTER_BRANCHES * INTER_BRANCHES * INTER_DELAY];
        self.de_j = 0;
        self.de_half = 0;
        self.skip_to_marker = true;
    }

    fn deint_push(&mut self, v: i8) {
        if self.skip_to_marker {
            if self.mk_pos == 8 {
                self.skip_to_marker = false;
            } else {
                return;
            }
        }
        let s = self.deint.len() as i64;
        if s == 0 {
            return;
        }
        let per = (INTER_BRANCHES * INTER_DELAY) as i64;
        self.deint[(self.de_j % s) as usize] = v;
        let b = self.de_j % INTER_BRANCHES as i64;
        let src = self.de_j - (INTER_BRANCHES as i64 - 1 - b) * per;
        let out = if src >= 0 {
            self.deint[(src % s) as usize]
        } else {
            0
        };
        self.de_j += 1;
        if self.de_half == 0 {
            self.de_first = out;
            self.de_half = 1;
        } else {
            self.de_half = 0;
            let f = self.de_first;
            self.after_deint(f, out);
        }
    }

    fn ambiguity_search(&mut self) {
        let pat = ccsds::encoded_asm();
        let mask = (1u64 << 52) - 1;
        let np = self.pairs.len() / 2;
        let mut pp = vec![0i32; np * 2];
        let mut dd = vec![0i32; np * 2];
        let mut e_at = vec![99u8; np];
        let pairing = |pairs: &[i8], pp: &mut [i32], sl: usize| -> usize {
            let n = np - sl;
            for i in 0..n {
                pp[i * 2] = pairs[i * 2 + sl] as i32;
                pp[i * 2 + 1] = pairs[i * 2 + 1 + sl] as i32;
            }
            n
        };
        let (mut best_score, mut best_sl, mut best_t, mut best_at) =
            (u32::MAX, None, 0usize, 0usize);
        let sls = if self.oqpsk && !self.inter { 2 } else { 1 };
        for sl in 0..sls {
            let n = pairing(&self.pairs, &mut pp, sl);
            for i in 0..n {
                if !self.diff {
                    dd[i * 2] = pp[i * 2];
                    dd[i * 2 + 1] = pp[i * 2 + 1];
                    continue;
                }
                let (pa, pb) = if i > 0 {
                    (pp[i * 2 - 2], pp[i * 2 - 1])
                } else {
                    (0, 0)
                };
                dd[i * 2] = diff_soft(pp[i * 2], pa);
                dd[i * 2 + 1] = -diff_soft(pp[i * 2 + 1], pb);
            }
            for t in 0..8 {
                let mut w = 0u64;
                for i in 0..n {
                    let (oa, ob) = xform(t, dd[i * 2], dd[i * 2 + 1]);
                    w = w << 2 | ((oa > 0) as u64) << 1 | (ob > 0) as u64;
                    if i < 31 {
                        e_at[i] = 99;
                        continue;
                    }
                    let e = ((w ^ pat) & mask).count_ones();
                    e_at[i] = e.min(99) as u8;
                    if e > ASM_ERR || i < FRAME_SYMS + 31 {
                        continue;
                    }
                    let e0 = e_at[i - FRAME_SYMS] as u32;
                    if e0 > ASM_ERR {
                        continue;
                    }
                    let score = e + e0;
                    if score < best_score
                        || (score == best_score && best_sl == Some(sl) && t == best_t)
                    {
                        best_score = score;
                        best_sl = Some(sl);
                        best_t = t;
                        best_at = i;
                    }
                }
            }
        }
        let Some(sl) = best_sl else { return };
        if sl == 1 && self.diff && self.var_avg > 0.16 {
            self.tau += self.sps_est / 2.0;
            self.theta += PI / 2.0;
            if self.theta > PI {
                self.theta -= 2.0 * PI;
            }
            self.pairs.clear();
            self.pairs_since = 0;
            return;
        }
        let n = pairing(&self.pairs, &mut pp, sl);
        self.search_lock = true;
        self.xt = best_t;
        self.slip = sl == 1;
        self.raw_t = if self.diff && sl == 0 {
            raw_transform(best_t)
        } else {
            None
        };
        self.nrzm_prev = 0;
        self.last_asm = self.now();
        self.bad_run = 0;
        self.vit.reset();
        self.sr = 0;
        self.in_frame = false;
        self.frame_lock = false;
        let from = best_at.saturating_sub(31 + FRAME_SYMS + 40).max(1);
        self.diff_prev_a = pp[from * 2 - 2];
        self.diff_prev_b = pp[from * 2 - 1];
        for i in from..n {
            self.locked_pair(pp[i * 2] as i8, pp[i * 2 + 1] as i8);
        }
        self.held_b = *self.pairs.last().unwrap_or(&0);
        self.pairs.clear();
    }

    fn vit_push(&mut self, a: i32, b: i32) {
        self.vit.push(a, b);
        let out = std::mem::take(self.vit.out());
        for &bit in &out {
            self.frame_bit(bit);
        }
        let mut out = out;
        out.clear();
        *self.vit.out() = out;
    }

    fn frame_bit(&mut self, mut bit: u8) {
        if self.raw_t.is_some() {
            let o = bit ^ self.nrzm_prev;
            self.nrzm_prev = bit;
            bit = o;
        }
        self.sr = self.sr << 1 | bit as u32;
        self.since_frame += 1;
        if self.in_frame {
            let v = bit ^ self.inv as u8;
            let by = &mut self.frame[self.frame_bits >> 3];
            *by = *by << 1 | v;
            self.frame_bits += 1;
            if self.frame_bits == 1020 * 8 {
                self.in_frame = false;
                self.got_frame();
                self.since_frame = 0;
            }
            return;
        }
        let e = (self.sr ^ ccsds::ASM).count_ones();
        let ei = (!self.sr ^ ccsds::ASM).count_ones();
        if self.frame_lock {
            if self.since_frame < 32 {
                return;
            }
            if e.min(ei) <= 10 {
                self.misses = 0;
            } else {
                self.misses += 1;
            }
            if self.misses > 4 {
                self.frame_lock = false;
                self.search_lock = false;
                self.pairs.clear();
                self.pairs_since = 0;
            } else {
                if e.min(ei) <= 10 {
                    self.inv = ei < e;
                }
                self.start_frame();
                self.last_asm = self.now();
                return;
            }
        }
        if e <= 3 || ei <= 3 {
            self.inv = ei < e;
            self.start_frame();
            self.frame_lock = true;
            self.misses = 0;
            self.last_asm = self.now();
        }
    }

    fn start_frame(&mut self) {
        self.in_frame = true;
        self.frame_bits = 0;
        self.frame.fill(0);
    }

    fn got_frame(&mut self) {
        let mut v = vec![0u8; VCDU_BYTES];
        let Some(e) = ccsds::decode_frame(&self.frame, 4, false, &mut v) else {
            self.frames_bad += 1;
            self.bad_run += 1;
            if self.bad_run >= 3 {
                self.search_lock = false;
                self.frame_lock = false;
                self.pairs.clear();
                self.pairs_since = 0;
            }
            return;
        };
        self.bad_run = 0;
        self.line_hold = false;
        if !self.narrowed && self.n_sym > (self.rs * 0.5) as i64 {
            self.narrowed = true;
            self.loop_gains(NARROW_BN);
            self.kp *= NARROW_KP;
            self.ki *= NARROW_KP * NARROW_KP;
        }
        self.frames_ok += 1;
        self.rs_corrected += e as u64;
        self.last_good = self.now();
        let Some(vc) = parse_vcdu(&v) else { return };
        self.scid = Some(vc.scid);
        let mut pk = Vec::new();
        self.demux[vc.vcid].push(vc.counter, 1 << 24, vc.fhp, vc.data, &mut pk);
        for p in pk {
            self.packets += 1;
            if (FIRST_APID..FIRST_APID + NUM_CHANNELS as u16).contains(&p.apid) {
                let Some(s) = decode_image_packet(&p.data) else {
                    continue;
                };
                self.last_q = s.q;
                let c = (p.apid - FIRST_APID) as usize;
                let k = s.mcu / MCU_PER_PACKET;
                let row = self.rows.place(c, p.seq as i32, k as i32, s.ms);
                if row >= MAX_ROWS {
                    continue;
                }
                self.ch_packets[c] += 1;
                for y in 0..8 {
                    if let Some(ln) = self.pic.line_mut(row * 8 + y) {
                        let at = c * IMAGE_WIDTH + k * 112;
                        ln[at..at + 112].copy_from_slice(&s.px[y]);
                    }
                }
            }
        }
    }

    fn supervise(&mut self) {
        let now = self.now();
        if self.search_lock && now - self.last_good.max(self.last_asm) > 3.0 {
            self.search_lock = false;
            self.frame_lock = false;
            self.pairs.clear();
        }
        let since = now - self.last_good.max(self.mod_start);
        if self.coarse_done
            && !self.search_lock
            && since > if self.inter { 40.0 } else { 8.0 }
            && now - self.lock_lost > 2.0
        {
            self.lock_lost = now;
            if self.mod_setting == 0 {
                let m = match self.md {
                    1 => 2,
                    2 => 3,
                    _ => 1,
                };
                self.set_mod(m);
            }
            self.coarse_hz = 0.0;
            self.init_demod();
            self.mod_start = now;
        }
    }

    fn has(&self, c: usize) -> bool {
        self.ch_packets[c] > 0
    }

    /// The channels behind red, green and blue of a view (meteor_comp.cpp).
    pub fn view_channels(&self, view: &str) -> [usize; 3] {
        match view {
            "124" => [0, 1, 3],
            "vegetation" => [1, 0, 0],
            "avhrr221" => [1, 1, 0],
            "123" => [0, 1, 2],
            "125" => [0, 1, 4],
            v if v.len() == 1 => {
                let c = v.parse::<usize>().unwrap_or(1).clamp(1, 6) - 1;
                [c, c, c]
            }
            _ => {
                if self.has(0) && self.has(1) && self.has(2) {
                    [0, 1, 2]
                } else if self.has(0) && self.has(1) && self.has(4) {
                    [0, 1, 4]
                } else if self.has(0) && self.has(1) && self.has(3) {
                    [0, 1, 3]
                } else {
                    (0..6)
                        .find(|&c| self.has(c))
                        .map(|c| [c, c, c])
                        .unwrap_or([0, 1, 2])
                }
            }
        }
    }

    pub fn image(&self) -> ImageOut {
        let ch = self.view_channels(&self.view);
        let mut im = if ch[0] == ch[1] && ch[1] == ch[2] {
            self.pic
                .channel_image(ch[0], &format!("channel {}", ch[0] + 1))
        } else {
            self.pic.composite(
                ch,
                [false; 3],
                &format!("colour {}{}{}", ch[0] + 1, ch[1] + 1, ch[2] + 1),
                "colour",
            )
        };
        im.key = "lrpt".into();
        im.partial = self.now() - self.last_good < 3.0;
        im
    }

    fn report(&mut self, out: &mut RxOutput) {
        self.supervise();
        self.level_db = if self.n_power > 0 {
            (10.0 * (self.power / self.n_power as f64).max(1e-20).log10()) as f32
        } else {
            -200.0
        };
        self.power = 0.0;
        self.n_power = 0;
        if self.pic.dirty {
            self.pic.dirty = false;
            if self.pic.height() > 0 {
                out.images.push(self.image());
            }
        }
    }

    pub fn flush(&mut self, out: &mut RxOutput) {
        self.pic.dirty = false;
        if self.pic.height() > 0 {
            out.images.push(self.image());
        }
    }

    fn snr_db(&self) -> f32 {
        let a4 = (1.5 * self.m2 * self.m2 - 0.5 * self.m4).max(0.0);
        let a2 = a4.sqrt();
        let s2 = (self.m2 - a2).max(1e-6);
        if a2 > 0.0 {
            (10.0 * (a2 / s2).log10()).min(40.0) as f32
        } else {
            -10.0
        }
    }
}

fn mod_name(m: u8) -> &'static str {
    match m {
        1 => "OQPSK 72k",
        2 => "QPSK 72k",
        3 => "OQPSK 80k",
        _ => "automatic",
    }
}

const MOD_CHOICES: [&str; 4] = ["automatic", "oqpsk72", "qpsk72", "oqpsk80"];

impl Receiver for LrptReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let rate = self.rate;
        for &x in iq {
            let x = finite(x);
            self.power += (x.re as f64).powi(2) + (x.im as f64).powi(2);
            self.n_power += 1;
            let v = Complex64::new(x.re as f64, x.im as f64) * self.rot;
            self.rot *= self.step;
            if self.n_in & 1023 == 0 {
                let n = self.rot.norm();
                self.rot = if n > 0.0 && n.is_finite() {
                    self.rot / n
                } else {
                    Complex64::new(1.0, 0.0)
                };
            }
            self.n_in += 1;
            if let Some(y) = self.lpf.push(Complex32::new(v.re as f32, v.im as f32)) {
                self.decimated(y);
            }
            if self.n_in >= self.next_report {
                self.next_report = self.n_in + (PUB_SEC * rate) as i64;
                self.report(out);
            }
        }
    }
    fn status(&self) -> RxStatus {
        let good = self.now() - self.last_good < 2.0;
        let state = if good {
            format!(
                "{}, {} lines, {} frames",
                mod_name(self.md),
                self.pic.height(),
                self.frames_ok
            )
        } else if self.frame_lock {
            format!("{}, frame sync, RS failing", mod_name(self.md))
        } else if self.coarse_done && self.lock_avg > 0.5 {
            format!("{}, symbols, no frame sync", mod_name(self.md))
        } else {
            format!("searching ({})", mod_name(self.md))
        };
        RxStatus {
            locked: good,
            level_db: self.level_db,
            snr_db: Some(self.snr_db()),
            text: format!(
                "{state}; carrier {:+.0} Hz, RS corrected {}, quality {}",
                self.coarse_hz + self.omega * self.rs / (2.0 * PI),
                self.rs_corrected,
                self.last_q
            ),
            decodes: self.frames_ok,
        }
    }
    fn reset(&mut self) {
        let (m, v) = (self.mod_setting, self.view.clone());
        let pic = std::mem::replace(
            &mut self.pic,
            Picture::new("lrpt", "MSU-MR", IMAGE_WIDTH, NUM_CHANNELS, MAX_ROWS * 8),
        );
        let chp = self.ch_packets;
        let rows = self.rows.clone();
        *self = LrptReceiver::new(self.rate);
        self.set_modulation(m);
        self.view = v;
        // the picture stays through a reset (as in the C++): only "clear" empties it
        self.pic = pic;
        self.ch_packets = chp;
        self.rows = rows;
    }
    fn params(&self) -> Vec<Param> {
        vec![
            Param::choice(
                "modulation",
                "Modulation",
                MOD_CHOICES[self.mod_setting as usize],
                &MOD_CHOICES,
            ),
            Param::choice("view", "View", &self.view, &VIEWS),
            Param::bool("clear", "New picture", false),
        ]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "modulation" => {
                let m = MOD_CHOICES
                    .iter()
                    .position(|&c| c == value)
                    .ok_or_else(|| Error::Format(format!("\"{value}\": not one of the choices")))?;
                self.set_modulation(m as u8);
                Ok(())
            }
            "view" => {
                if !VIEWS.contains(&value) {
                    return Err(Error::Format(format!(
                        "\"{value}\": not one of the choices"
                    )));
                }
                self.view = value.into();
                self.pic.dirty = true;
                Ok(())
            }
            "clear" => {
                if parse_bool(value)? {
                    self.pic.clear();
                    self.ch_packets = [0; NUM_CHANNELS];
                    self.rows = StripRows::default();
                }
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }
}
