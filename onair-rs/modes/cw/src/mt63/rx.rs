// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! MT63 receiver (port of core/src/mt63/mt63_rx.cpp) on 8 kHz complex audio (USB, dial at 0 Hz).
//!
//! A 2048-point spectrum finds a flat block of the width of one of the three modes. The synchroniser takes the last
//! 16 symbols through the modem's own front end (the block mixed to 0 Hz, down to 2 x the bandwidth), cuts 512-sample
//! frames with the pulse as window and looks for the symbol timing and the comb of 64 carriers for which the phase
//! steps of consecutive symbols are real (differential BPSK). The frequency error comes from the residual rotation;
//! three comb positions run side by side until the Walsh-Hadamard decoder gives clean codewords on one. Both
//! interleaves are decoded all the time; the cleaner one is shown. Timing and frequency loops follow the signal.

use super::proto::{self, CARR_SEP, CARRIERS, Deinterleaver, FFT, SYM_SEP};
use crate::common::FftPlan;
use onair_core::Complex32;
use std::f64::consts::PI;

pub const FS: f64 = 8000.0;
const N: usize = 2048;
const HOP: usize = 1024;
const BIN_HZ: f64 = FS / N as f64;
const LO_HZ: f64 = 100.0;
const HI_HZ: f64 = 3900.0;
const LO_BIN: usize = (LO_HZ / BIN_HZ) as usize + 1;
const HI_BIN: usize = (HI_HZ / BIN_HZ) as usize;
const RING: usize = 1 << 16;
const SYNC_SYMS: usize = 16;
const TIMING_PHASES: usize = 8;
const BIN_SEARCH: i64 = 12;
const BNOM: i64 = FFT as i64 - 128;
const EL: i64 = 24;
const CHAR_CONF: f32 = 5.0;
const LOCK_CONF: f32 = 6.5;
const DROP_CONF: f32 = 3.8;

fn kaiser_lowpass(n: usize, fc: f64, beta: f64) -> Vec<f32> {
    fn i0(x: f64) -> f64 {
        let mut s = 1.0;
        let mut t = 1.0;
        for k in 1..40 {
            t *= (x / (2.0 * k as f64)).powi(2);
            s += t;
        }
        s
    }
    let m = (n - 1) as f64 / 2.0;
    let i0b = i0(beta);
    let mut h: Vec<f64> = (0..n)
        .map(|i| {
            let x = i as f64 - m;
            let sinc = if x == 0.0 {
                2.0 * fc
            } else {
                (2.0 * PI * fc * x).sin() / (PI * x)
            };
            let r = x / m;
            sinc * i0(beta * (1.0 - r * r).max(0.0).sqrt()) / i0b
        })
        .collect();
    let sum: f64 = h.iter().sum();
    h.iter_mut().for_each(|v| *v /= sum);
    h.into_iter().map(|v| v as f32).collect()
}

/// Complex samples through a real low-pass and down by an integer.
#[derive(Clone, Default)]
struct Decim {
    dec: usize,
    n: usize,
    pos: usize,
    phase: usize,
    taps: Vec<f32>,
    hist: Vec<Complex32>,
}

impl Decim {
    fn new(d: usize, cutoff: f64, ntaps: usize) -> Decim {
        Decim {
            dec: d,
            n: ntaps,
            pos: 0,
            phase: 0,
            taps: kaiser_lowpass(ntaps, cutoff, 6.0),
            hist: vec![Complex32::default(); 2 * ntaps],
        }
    }
    fn push(&mut self, x: Complex32) -> Option<Complex32> {
        self.hist[self.pos] = x;
        self.hist[self.pos + self.n] = x;
        self.pos += 1;
        if self.pos >= self.n {
            self.pos = 0;
        }
        self.phase += 1;
        if self.phase < self.dec {
            return None;
        }
        self.phase = 0;
        let w = &self.hist[self.pos..self.pos + self.n];
        Some(w.iter().zip(&self.taps).map(|(a, b)| *a * *b).sum())
    }
}

#[derive(Clone)]
struct Comb {
    b0: i64,
    prev: [[Complex32; CARRIERS]; 3],
    rot: [Complex32; CARRIERS],
    ds: Deinterleaver,
    dl: Deinterleaver,
    qs: f32,
    ql: f32,
}

impl Comb {
    fn new(b: i64) -> Comb {
        let b0 = b.rem_euclid(FFT as i64);
        let mut rot = [Complex32::default(); CARRIERS];
        for (i, r) in rot.iter_mut().enumerate() {
            let k = (b0 as usize + CARR_SEP * i) & (FFT - 1);
            *r = Complex32::from_polar(
                1.0,
                (-2.0 * PI * k as f64 * SYM_SEP as f64 / FFT as f64) as f32,
            );
        }
        Comb {
            b0,
            prev: [[Complex32::default(); CARRIERS]; 3],
            rot,
            ds: Deinterleaver::new(false),
            dl: Deinterleaver::new(true),
            qs: 0.0,
            ql: 0.0,
        }
    }
    fn bin(&self, i: usize) -> usize {
        (self.b0 as usize + CARR_SEP * i) & (FFT - 1)
    }
}

#[derive(Clone, Copy, Default)]
struct Cand {
    bw: u32,
    fc: f64,
    contrast: f64,
}

#[derive(Clone, Copy, Default)]
struct Sync {
    ok: bool,
    b: i64,
    tau: i64,
    q: f64,
    delta: f64,
}

pub struct Mt63Rx {
    pub bw_req: u32,
    /// 0 automatic, 1 short, 2 long
    pub intl_req: u8,
    ring: Vec<Complex32>,
    n8: i64,
    fft_in: Vec<Complex32>,
    fft: FftPlan,
    fft512: FftPlan,
    win: Vec<f32>,
    win512: Vec<f32>,
    avg_p: Vec<f32>,
    since_search: u32,
    cooldown: f64,
    pub locked: bool,
    pub verified: bool,
    pub bw: u32,
    dec: usize,
    pub sel_intl: u8,
    sym_since_lock: u32,
    low_count: u32,
    pub fc_mix: f64,
    fc_lock: f64,
    theta: f64,
    t_sym: f64,
    dec8: Decim,
    yr: Vec<Complex32>,
    yr_base: i64,
    next_start: i64,
    combs: Vec<Comb>,
    tau_acc: f32,
    pub snr: f32,
    pub quality: f32,
    last_s: (u8, f32),
    last_l: (u8, f32),
    pub syncs: u32,
    pub bad: u64,
    /// characters decoded
    pub chars: Vec<u8>,
    /// what happened (lock, loss)
    pub events: Vec<String>,
}

impl Default for Mt63Rx {
    fn default() -> Self {
        Self::new()
    }
}

impl Mt63Rx {
    pub fn new() -> Mt63Rx {
        Mt63Rx {
            bw_req: 0,
            intl_req: 0,
            ring: vec![Complex32::default(); RING],
            n8: 0,
            fft_in: Vec::with_capacity(N),
            fft: FftPlan::new(N),
            fft512: FftPlan::new(FFT),
            win: crate::common::hann(N),
            win512: (0..FFT).map(|i| proto::pulse(i as f64) as f32).collect(),
            avg_p: vec![0.0; N / 2],
            since_search: 0,
            cooldown: 0.0,
            locked: false,
            verified: false,
            bw: 0,
            dec: 4,
            sel_intl: 0,
            sym_since_lock: 0,
            low_count: 0,
            fc_mix: 0.0,
            fc_lock: 0.0,
            theta: 0.0,
            t_sym: 0.1,
            dec8: Decim::default(),
            yr: Vec::new(),
            yr_base: 0,
            next_start: 0,
            combs: Vec::new(),
            tau_acc: 0.0,
            snr: 0.0,
            quality: 0.0,
            last_s: (0, 0.0),
            last_l: (0, 0.0),
            syncs: 0,
            bad: 0,
            chars: Vec::new(),
            events: Vec::new(),
        }
    }

    /// The centre of the signal in the audio (Hz above the dial).
    pub fn centre_hz(&self) -> f64 {
        match self.combs.first() {
            Some(c) if self.locked => {
                self.fc_mix + (c.b0 - BNOM) as f64 * (2.0 * self.bw as f64 / FFT as f64)
            }
            _ => 0.0,
        }
    }
    pub fn cfo_hz(&self) -> f64 {
        self.fc_mix - self.fc_lock
    }

    fn spectrum_frame(&mut self) {
        let mut b: Vec<Complex32> = (0..N).map(|i| self.fft_in[i] * self.win[i]).collect();
        self.fft.run(&mut b);
        let s = 4.0 / (N as f32 * N as f32);
        for k in 0..N / 2 {
            let p = b[k].norm_sqr() * s;
            self.avg_p[k] += 0.12 * (p - self.avg_p[k]);
        }
        self.since_search += 1;
    }

    fn search(&self) -> Cand {
        let mut best = Cand::default();
        let mut ps = vec![0f64; N / 2 + 1];
        for k in 0..N / 2 {
            ps[k + 1] = ps[k] + self.avg_p[k] as f64;
        }
        let mean = |f0: f64, f1: f64| -> Option<f64> {
            let a = (f0 / BIN_HZ).round() as i64;
            let b = (f1 / BIN_HZ).round() as i64;
            if a < LO_BIN as i64 || b > HI_BIN as i64 || b <= a {
                return None;
            }
            Some((ps[b as usize + 1] - ps[a as usize]) / (b - a + 1) as f64)
        };
        let mut srt: Vec<f32> = self.avg_p[LO_BIN..HI_BIN].to_vec();
        let m = srt.len() / 2;
        srt.select_nth_unstable_by(m, |a, b| a.total_cmp(b));
        let med = srt[m] as f64;
        for bwi in [500u32, 1000, 2000] {
            if self.bw_req != 0 && self.bw_req != bwi {
                continue;
            }
            let bwf = bwi as f64;
            let mut fc = LO_HZ + bwf * 0.47;
            while fc <= HI_HZ - bwf * 0.47 {
                let cur = fc;
                fc += BIN_HZ;
                let Some(sin) = mean(cur - 0.45 * bwf, cur + 0.45 * bwf) else {
                    continue;
                };
                if sin < 1.6 * med {
                    continue;
                }
                let sl = mean(cur - 0.8 * bwf, cur - 0.56 * bwf);
                let sr = mean(cur + 0.56 * bwf, cur + 0.8 * bwf);
                let sout = match (sl, sr) {
                    (Some(l), Some(r)) => 0.5 * (l + r),
                    (Some(l), None) => l,
                    (None, Some(r)) => r,
                    _ => continue,
                };
                let mut qmax = 0f64;
                let mut qmin = 1e30f64;
                for j in 0..4 {
                    let q = mean(
                        cur - 0.45 * bwf + j as f64 * 0.225 * bwf,
                        cur - 0.45 * bwf + (j + 1) as f64 * 0.225 * bwf,
                    )
                    .unwrap_or(0.0);
                    qmax = qmax.max(q);
                    qmin = qmin.min(q);
                }
                if qmin < 0.3 * qmax {
                    continue;
                }
                let c = sin / (sout + 1e-30);
                if c > best.contrast {
                    best = Cand {
                        bw: bwi,
                        fc: cur,
                        contrast: c,
                    };
                }
            }
        }
        best
    }

    fn frame_at(
        &mut self,
        which: Option<&[Complex32]>,
        base: i64,
        start: i64,
        x: &mut [Complex32],
    ) {
        let y = which.unwrap_or(&self.yr);
        let s = (start - base) as usize;
        for i in 0..FFT {
            x[i] = y[s + i] * self.win512[i];
        }
        self.fft512.run(x);
    }

    /// The last samples of the ring through the mixer and the decimator.
    fn rebuild(&self, bwi: u32, fcm: f64, n_r: usize) -> (i64, Vec<Complex32>) {
        let d = (8000 / (2 * bwi)) as i64;
        let mut s = self.n8 - n_r as i64 * d;
        s -= s.rem_euclid(d);
        let s = s.max(self.n8 - RING as i64 + 1).max(0);
        let s = s + (d - s.rem_euclid(d)) % d;
        let mut dd = Decim::new(
            d as usize,
            0.37 * 2.0 * bwi as f64 / FS,
            32 * d as usize + 1,
        );
        let w = 2.0 * PI * fcm / FS;
        let mut out = Vec::with_capacity(n_r + 1);
        for n in s..self.n8 {
            let v = self.ring[(n as usize) & (RING - 1)];
            let ph = -(w * n as f64).rem_euclid(2.0 * PI);
            if let Some(o) = dd.push(v * Complex32::from_polar(1.0, ph as f32)) {
                out.push(o);
            }
        }
        (s / d, out)
    }

    fn analyse(&mut self, bwi: u32, fcm: f64, b_lo: i64, b_hi: i64) -> Sync {
        let mut res = Sync::default();
        let need = SYM_SEP * (SYNC_SYMS + 1) + FFT + 40;
        let (j0, y) = self.rebuild(bwi, fcm, need);
        if y.len() + 8 < need {
            return res;
        }
        let nb = (b_hi - b_lo + 1) as usize;
        let mut m = vec![0f64; TIMING_PHASES * nb];
        let mut a = vec![0f64; TIMING_PHASES * nb];
        let mut sv = vec![Complex32::default(); TIMING_PHASES * nb];
        let mut x = vec![vec![Complex32::default(); FFT]; SYNC_SYMS];
        for ti in 0..TIMING_PHASES {
            let t0 = 40 + (ti * (SYM_SEP / TIMING_PHASES)) as i64;
            for k in 0..SYNC_SYMS {
                let mut buf = std::mem::take(&mut x[k]);
                self.frame_at(Some(&y), j0, j0 + t0 + (SYM_SEP * k) as i64, &mut buf);
                x[k] = buf;
            }
            for bi in 0..nb {
                let b0 = b_lo + bi as i64;
                let mut aa = 0f64;
                let mut s = Complex32::default();
                for k in 1..SYNC_SYMS {
                    for i in 0..CARRIERS {
                        let kb = ((b0 + (CARR_SEP * i) as i64) as usize) & (FFT - 1);
                        let rot = Complex32::from_polar(
                            1.0,
                            (-2.0 * PI * kb as f64 * SYM_SEP as f64 / FFT as f64) as f32,
                        );
                        let r = x[k][kb] * x[k - 1][kb].conj() * rot;
                        aa += r.norm() as f64;
                        s += r * r / (r.norm() + 1e-20);
                    }
                }
                m[ti * nb + bi] = s.norm() as f64;
                a[ti * nb + bi] = aa;
                sv[ti * nb + bi] = s;
            }
        }
        let mut bi = 0;
        for i in 1..m.len() {
            if m[i] > m[bi] {
                bi = i;
            }
        }
        res.b = b_lo + (bi % nb) as i64;
        res.tau = ((bi / nb) * (SYM_SEP / TIMING_PHASES)) as i64 + 40;
        res.q = m[bi] / (a[bi] + 1e-30);
        res.delta = 0.5 * (sv[bi].im as f64).atan2(sv[bi].re as f64)
            / (2.0 * PI * (SYM_SEP as f64 / (2.0 * bwi as f64)));
        res.ok = res.q.is_finite();
        res
    }

    fn try_sync(&mut self, c: Cand) -> bool {
        let bwi = c.bw;
        let mut fcm = c.fc;
        let s1 = self.analyse(bwi, fcm, BNOM - BIN_SEARCH, BNOM + BIN_SEARCH);
        if !s1.ok || s1.q < 0.22 {
            return false;
        }
        let mut s2 = s1;
        for _ in 0..3 {
            fcm += s2.delta;
            s2 = self.analyse(bwi, fcm, s2.b - 2, s2.b + 2);
            if !s2.ok {
                return false;
            }
            if s2.delta.abs() < 0.1 * 2.0 * bwi as f64 / FFT as f64 {
                break;
            }
        }
        if s2.q < 0.22 {
            return false;
        }
        self.bw = bwi;
        self.dec = (8000 / (2 * bwi)) as usize;
        self.t_sym = proto::symbol_sec(bwi);
        self.fc_mix = fcm + s2.delta;
        self.fc_lock = self.fc_mix;
        let (j0, yr) = self.rebuild(bwi, self.fc_mix, SYM_SEP * (SYNC_SYMS + 1) + FFT + 40);
        self.yr = yr;
        self.yr_base = j0;
        let d = self.dec as i64;
        self.dec8 = Decim::new(self.dec, 0.37 * 2.0 * bwi as f64 / FS, 32 * self.dec + 1);
        // the decimator's history as if it had run: the last samples again (silently)
        let from = self.n8 - (32 * d + 1 + d);
        let s0 = (from - from.rem_euclid(d)).max(0);
        for n in s0..self.n8 {
            let ph = -(2.0 * PI * self.fc_mix / FS * n as f64).rem_euclid(2.0 * PI);
            let _ = self
                .dec8
                .push(self.ring[(n as usize) & (RING - 1)] * Complex32::from_polar(1.0, ph as f32));
        }
        // the decimator's phase must match the samples to come (n8 is a multiple of d at the rebuilt end)
        self.theta = (2.0 * PI * self.fc_mix / FS * self.n8 as f64).rem_euclid(2.0 * PI);
        let e = self.yr_base + self.yr.len() as i64;
        let ph = self.yr_base + s2.tau;
        let sep = SYM_SEP as i64;
        let mut st = ph + sep * ((e - FFT as i64 - EL - ph) / sep);
        while st + FFT as i64 + EL <= e {
            st += sep;
        }
        self.next_start = st;
        self.combs = [0i64, 4, -4]
            .iter()
            .map(|off| Comb::new(s2.b + off))
            .collect();
        for ci in 0..self.combs.len() {
            self.prime_prev(ci);
        }
        self.locked = true;
        self.verified = false;
        self.sym_since_lock = 0;
        self.low_count = 0;
        self.tau_acc = 0.0;
        self.sel_intl = 0;
        self.snr = 0.0;
        self.syncs += 1;
        true
    }

    fn prime_prev(&mut self, ci: usize) {
        let mut x = vec![Complex32::default(); FFT];
        for (o, off) in [-EL, 0, EL].iter().enumerate() {
            let start = self.next_start - SYM_SEP as i64 + off;
            self.frame_at(None, self.yr_base, start, &mut x);
            for i in 0..CARRIERS {
                self.combs[ci].prev[o][i] = x[self.combs[ci].bin(i)];
            }
        }
    }

    fn unlock(&mut self, why: &str) {
        if self.locked {
            self.events.push(format!("MT63-{}: {why}", self.bw));
        }
        self.locked = false;
        self.verified = false;
        self.combs.clear();
        self.yr = Vec::new();
        self.cooldown = 2.0;
        self.since_search = 0;
    }

    fn symbol(&mut self) {
        let mut x = vec![Complex32::default(); FFT];
        let mut e = [0f64; 3];
        let mut s = Complex32::default();
        let (mut re_sq, mut im_sq) = (0f64, 0f64);
        for (o, off) in [-EL, 0, EL].iter().enumerate() {
            let start = self.next_start + off;
            self.frame_at(None, self.yr_base, start, &mut x);
            for c in 0..self.combs.len() {
                if c > 0 && o != 1 {
                    continue;
                }
                let cb = &mut self.combs[c];
                let mut z = [Complex32::default(); CARRIERS];
                for i in 0..CARRIERS {
                    z[i] = x[cb.bin(i)];
                }
                let mut u = [0f32; CARRIERS];
                for i in 0..CARRIERS {
                    let p = cb.prev[o][i];
                    let r = z[i] * p.conj() * cb.rot[i];
                    let den = 0.5 * (z[i].norm_sqr() + p.norm_sqr()) + 1e-20;
                    u[i] = -(r.re / den).clamp(-1.0, 1.0);
                    if c == 0 {
                        e[o] += r.re.abs() as f64;
                        if o == 1 {
                            s += r * r / (r.norm() + 1e-20);
                            re_sq += (r.re as f64).powi(2);
                            im_sq += (r.im as f64).powi(2);
                        }
                    }
                }
                cb.prev[o] = z;
                if o == 1 {
                    if let Some((code, conf)) = cb.ds.push(&u) {
                        cb.qs += 0.12 * (conf.min(15.0) - cb.qs);
                        if c == 0 {
                            self.last_s = (code, conf);
                        }
                    }
                    if let Some((code, conf)) = cb.dl.push(&u) {
                        cb.ql += 0.12 * (conf.min(15.0) - cb.ql);
                        if c == 0 {
                            self.last_l = (code, conf);
                        }
                    }
                }
            }
        }
        self.next_start += SYM_SEP as i64;
        self.sym_since_lock += 1;
        let d = ((e[2] - e[0]) / (e[0] + e[2] + 1e-20)) as f32;
        self.tau_acc += if d.is_finite() { d } else { 0.0 };
        if self.tau_acc > 0.12 {
            self.next_start += 1;
            self.tau_acc = 0.0;
        } else if self.tau_acc < -0.12 {
            self.next_start -= 1;
            self.tau_acc = 0.0;
        }
        let phi = 0.5 * (s.im as f64).atan2(s.re as f64);
        let df = (phi / (2.0 * PI * self.t_sym)).clamp(-2.0, 2.0);
        if df.is_finite() {
            self.fc_mix += 0.15 * df;
        }
        let snr = (10.0 * ((re_sq - im_sq).max(1e-3) / (im_sq + 1e-20)).log10()) as f32;
        if snr.is_finite() {
            self.snr += 0.1 * (snr.clamp(-10.0, 30.0) - self.snr);
        }
        if !self.verified {
            let mut best_c = 0;
            let mut bq = 0f32;
            for (c, cb) in self.combs.iter().enumerate() {
                let q = cb.qs.max(cb.ql);
                if q > bq {
                    bq = q;
                    best_c = c;
                }
            }
            if bq > LOCK_CONF {
                self.combs.swap(0, best_c);
                self.combs.truncate(1);
                self.verified = true;
                self.events
                    .push(format!("MT63-{}: locked, Walsh quality {bq:.1}", self.bw));
            } else if self.sym_since_lock > 110 {
                self.unlock("no clean codewords, trying again");
            }
            return;
        }
        let cb = &self.combs[0];
        let (qs, ql) = (cb.qs, cb.ql);
        let mut sel = self.sel_intl;
        if self.intl_req != 0 {
            sel = self.intl_req;
        } else if sel == 0 {
            sel = if ql > qs { 2 } else { 1 };
        } else if sel == 1 && ql > qs * 1.25 {
            sel = 2;
        } else if sel == 2 && qs > ql * 1.25 {
            sel = 1;
        }
        self.sel_intl = sel;
        let q = if sel == 2 { ql } else { qs };
        self.quality = q;
        let last = if sel == 2 { self.last_l } else { self.last_s };
        if q < DROP_CONF {
            self.low_count += 1;
            if self.low_count > 60 {
                self.unlock("signal lost");
                return;
            }
        } else {
            self.low_count = 0;
        }
        // the Walsh peak ratio is the code's check: a character goes out only over it
        if last.1 > CHAR_CONF {
            if last.0 != 0 {
                self.chars.push(last.0);
            }
        } else {
            self.bad += 1;
        }
    }

    /// 8 kHz samples (the caller cuts the stream into fixed pieces).
    pub fn process(&mut self, x: &[Complex32]) {
        for &v in x {
            self.ring[(self.n8 as usize) & (RING - 1)] = v;
            self.fft_in.push(v);
            if self.fft_in.len() >= N {
                self.spectrum_frame();
                self.fft_in.drain(..HOP);
            }
            self.n8 += 1;
            if !self.locked {
                continue;
            }
            let m = v * Complex32::from_polar(1.0, -self.theta as f32);
            self.theta += 2.0 * PI * self.fc_mix / FS;
            if self.theta > 2.0 * PI {
                self.theta -= 2.0 * PI;
            }
            if let Some(o) = self.dec8.push(m) {
                self.yr.push(o);
            }
        }
        while self.locked
            && self.next_start + (FFT as i64) + EL < self.yr_base + self.yr.len() as i64
        {
            self.symbol();
        }
        if self.locked && self.yr.len() > 16384 {
            let keep = self.next_start - 2 * SYM_SEP as i64 - EL - 4 - self.yr_base;
            if keep > 0 {
                self.yr.drain(..keep as usize);
                self.yr_base += keep;
            }
        }
        if !self.locked {
            if self.cooldown > 0.0 {
                self.cooldown -= x.len() as f64 / FS;
            } else if self.since_search >= 8 && self.n8 > (RING / 2) as i64 {
                self.since_search = 0;
                let c = self.search();
                if c.bw != 0 && c.contrast > 2.0 {
                    self.try_sync(c);
                }
            }
        }
    }
}
