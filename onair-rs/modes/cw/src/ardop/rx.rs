// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ARDOP frame receiver (port of core/src/ardop/ardop_rx.cpp), monitor only, on 8 kHz complex audio (USB at positive
//! frequencies). A 1200 .. 1800 Hz band-pass keeps the 200 Hz channel every frame header uses. Every millisecond the
//! last 20 ms are measured at the two leader tones (1475 and 1525 Hz, at seven trial tuning errors -45 .. +45 Hz): a
//! leader is a run of two-tone energy ending in the dip of the sync symbol, which places the first frame type symbol.
//! The tuning error is refined from the leader and the timing from the ten type symbols (4FSK at 50 baud); the type is
//! the table entry nearest in soft distance, and its hard symbols must agree with the type and its parity. Frames with
//! a body (ID, connect request, ping, their acknowledges, 4FSK data at 50 and 100 baud) are read to the end and checked
//! (Reed-Solomon, CRC-16, repetition); PSK, QAM and 600 baud frames are listed by their header only.

use super::proto::{self, FrameDef, Kind};
use onair_core::Complex32;
use rustfft::num_complex::Complex64;
use std::f64::consts::PI;

pub const FS: f64 = 8000.0;
const WIN: usize = 160;
const HOP_N: i64 = 8;
const RING_N: usize = 1 << 16;
const MASK: i64 = RING_N as i64 - 1;
const NUM_HYP: usize = 7;
const HYP_STEP: f64 = 15.0;
const BP_TAPS: usize = 191;
const HIST: usize = 128;
const HEADER_SYMS: usize = 10;
const HEADER_SAMPLES: i64 = (HEADER_SYMS * WIN) as i64;
const LEAD1: f64 = 1475.0;
const LEAD2: f64 = 1525.0;
const MAX_DIST: f64 = 0.45;

/// One frame read.
#[derive(Debug, Clone, Default)]
pub struct FrameLog {
    pub code: u8,
    pub sid: u8,
    pub def: FrameDef,
    pub body_read: bool,
    pub body_ok: bool,
    pub rs_fixed: usize,
    pub from: String,
    pub to: String,
    pub locator: String,
    pub leader_ms: Option<i32>,
    pub snr_db: Option<i32>,
    pub quality: Option<i32>,
    pub payload: Vec<u8>,
    pub offset_hz: f64,
    pub tone_snr_db: f64,
    pub time_sec: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum St {
    Search,
    Dip,
    HeaderWait,
    BodyWait,
}

fn kaiser_lowpass(n: usize, fc: f64, beta: f64) -> Vec<f64> {
    fn i0(x: f64) -> f64 {
        let (mut s, mut t) = (1.0, 1.0);
        for k in 1..40 {
            t *= (x / (2.0 * k as f64)).powi(2);
            s += t;
        }
        s
    }
    let m = (n - 1) as f64 / 2.0;
    let i0b = i0(beta);
    let h: Vec<f64> = (0..n)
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
    let s: f64 = h.iter().sum();
    h.into_iter().map(|v| v / s).collect()
}

pub struct ArdopRx {
    bp: Vec<Complex32>,
    bp_hist: Vec<Complex32>,
    bp_pos: usize,
    ring: Vec<Complex32>,
    na: i64,
    sumsq: f64,
    tone_t: Vec<Complex32>,
    f2: [[f32; HIST]; NUM_HYP],
    hop_count: i64,
    st: St,
    d_star: usize,
    trig_na: i64,
    dip_peak_at: i64,
    dip_peak: f32,
    s: i64,
    skip_until: i64,
    end_need: i64,
    d_hz: f64,
    ref_pow: f64,
    low_run: u32,
    body_len: usize,
    sym_len: usize,
    cur: FrameLog,
    pub frames: Vec<FrameLog>,
    pub leaders: u64,
    pub headers_ok: u64,
    pub headers_bad: u64,
}

impl Default for ArdopRx {
    fn default() -> Self {
        Self::new()
    }
}

impl ArdopRx {
    pub fn new() -> ArdopRx {
        let lp = kaiser_lowpass(BP_TAPS, 300.0 / FS, 6.0);
        let w0 = 2.0 * PI * 1500.0 / FS;
        let c = (BP_TAPS - 1) as f64 * 0.5;
        // complex band-pass: the positive side only, 1200 .. 1800 Hz
        let bp = (0..BP_TAPS)
            .map(|k| Complex32::from_polar(lp[k] as f32, (w0 * (k as f64 - c)) as f32))
            .collect();
        let mut tone_t = vec![Complex32::default(); NUM_HYP * 2 * WIN];
        for h in 0..NUM_HYP {
            let d = (h as f64 - (NUM_HYP / 2) as f64) * HYP_STEP;
            for t in 0..2 {
                let f = if t == 1 { LEAD2 } else { LEAD1 } + d;
                for n in 0..WIN {
                    tone_t[(h * 2 + t) * WIN + n] =
                        Complex32::from_polar(1.0, (-2.0 * PI * f * n as f64 / FS) as f32);
                }
            }
        }
        ArdopRx {
            bp,
            bp_hist: vec![Complex32::default(); 2 * BP_TAPS],
            bp_pos: 0,
            ring: vec![Complex32::default(); RING_N],
            na: 0,
            sumsq: 0.0,
            tone_t,
            f2: [[0.0; HIST]; NUM_HYP],
            hop_count: 0,
            st: St::Search,
            d_star: 3,
            trig_na: 0,
            dip_peak_at: 0,
            dip_peak: 0.0,
            s: 0,
            skip_until: 0,
            end_need: 0,
            d_hz: 0.0,
            ref_pow: 0.0,
            low_run: 0,
            body_len: 0,
            sym_len: WIN,
            cur: FrameLog::default(),
            frames: Vec::new(),
            leaders: 0,
            headers_ok: 0,
            headers_bad: 0,
        }
    }

    pub fn busy(&self) -> bool {
        self.st != St::Search
    }

    fn tone_mag(&self, start: i64, len: usize, f: f64) -> f64 {
        let w = Complex64::from_polar(1.0, -2.0 * PI * f / FS);
        let mut ph = Complex64::new(1.0, 0.0);
        let mut acc = Complex64::default();
        for n in 0..len {
            let v = self.ring[((start + n as i64) & MASK) as usize];
            acc += Complex64::new(v.re as f64, v.im as f64) * ph;
            ph *= w;
            if n & 63 == 63 {
                ph /= ph.norm();
            }
        }
        acc.norm()
    }

    fn tones(&self, base: f64, step: f64, start: i64, len: usize) -> [f64; 4] {
        std::array::from_fn(|k| self.tone_mag(start, len, base + step * k as f64 + self.d_hz))
    }

    /// 8 kHz complex samples.
    pub fn process(&mut self, x: &[Complex32]) {
        for &v in x {
            self.bp_hist[self.bp_pos] = v;
            self.bp_hist[self.bp_pos + BP_TAPS] = v;
            self.bp_pos += 1;
            if self.bp_pos >= BP_TAPS {
                self.bp_pos = 0;
            }
            let w = &self.bp_hist[self.bp_pos..self.bp_pos + BP_TAPS];
            let mut y = Complex32::default();
            for k in 0..BP_TAPS {
                y += self.bp[k] * w[BP_TAPS - 1 - k];
            }
            let old = self.ring[((self.na - WIN as i64) & MASK) as usize];
            self.ring[(self.na & MASK) as usize] = y;
            self.na += 1;
            self.sumsq += y.norm_sqr() as f64
                - if self.na > WIN as i64 {
                    old.norm_sqr() as f64
                } else {
                    0.0
                };
            if self.na % 8192 == 0 {
                // the running sum drifts with rounding: recompute it now and then
                self.sumsq = (0..WIN as i64)
                    .map(|k| self.ring[((self.na - 1 - k) & MASK) as usize].norm_sqr() as f64)
                    .sum();
            }
            if self.na >= WIN as i64 && self.na % HOP_N == 0 {
                self.hop();
            }
        }
    }

    fn clear_hist(&mut self) {
        self.hop_count = 0;
        self.f2 = [[0.0; HIST]; NUM_HYP];
    }

    fn hop(&mut self) {
        if self.na < self.skip_until {
            return;
        }
        match self.st {
            St::HeaderWait => {
                if self.na >= self.s + HEADER_SAMPLES + 24 {
                    self.header();
                }
                return;
            }
            St::BodyWait => {
                self.low_run = if self.sumsq < 0.2 * self.ref_pow * WIN as f64 {
                    self.low_run + 1
                } else {
                    0
                };
                if self.na >= self.end_need || self.low_run >= 40 {
                    self.body(self.na < self.end_need);
                }
                return;
            }
            _ => {}
        }
        let w0 = self.na - WIN as i64;
        let hi = (self.hop_count as usize) % HIST;
        let sq = self.sumsq.max(0.0);
        let mut cur2 = [0f32; NUM_HYP];
        for h in 0..NUM_HYP {
            let mut e = 0.0;
            for t in 0..2 {
                let tt = &self.tone_t[(h * 2 + t) * WIN..(h * 2 + t + 1) * WIN];
                let mut acc = Complex32::default();
                for n in 0..WIN {
                    acc += self.ring[((w0 + n as i64) & MASK) as usize] * tt[n];
                }
                e += acc.norm_sqr() as f64 / WIN as f64;
            }
            cur2[h] = if sq > 1e-9 {
                (e / sq).min(1.5) as f32
            } else {
                0.0
            };
            self.f2[h][hi] = cur2[h];
        }
        self.hop_count += 1;
        if self.st == St::Search {
            if self.hop_count < 70 {
                return;
            }
            let mut best_h = None;
            let mut best_sum = 0.0;
            for h in 0..NUM_HYP {
                let mut c = 0;
                let mut sum = 0.0;
                for k in 8..=55 {
                    let v = self.f2[h][((self.hop_count - 1 - k) as usize) % HIST];
                    if v >= 0.5 {
                        c += 1;
                    }
                    sum += v.min(1.0) as f64;
                }
                if c >= 25 && sum > best_sum {
                    best_sum = sum;
                    best_h = Some(h);
                }
            }
            let Some(bh) = best_h else { return };
            let prev = self.f2[bh][((self.hop_count - 2) as usize) % HIST];
            if !(cur2[bh] < 0.3 && prev >= 0.3) {
                return;
            }
            self.st = St::Dip;
            self.d_star = bh;
            self.trig_na = self.na;
            self.dip_peak = 0.0;
            self.dip_peak_at = 0;
            self.leaders += 1;
        }
        if self.st == St::Dip {
            let v = cur2[self.d_star];
            if self.na >= self.trig_na + 96 && v > self.dip_peak {
                self.dip_peak = v;
                self.dip_peak_at = self.na;
            }
            if self.na < self.trig_na + 208 {
                return;
            }
            if self.dip_peak < 0.5 {
                self.st = St::Search;
                self.clear_hist();
                return;
            }
            self.s = self.dip_peak_at;
            self.d_hz = (self.d_star as f64 - (NUM_HYP / 2) as f64) * HYP_STEP;
            self.st = St::HeaderWait;
        }
    }

    fn give_up(&mut self) {
        self.headers_bad += 1;
        self.st = St::Search;
        self.skip_until = self.na + WIN as i64 * 4;
        self.clear_hist();
    }

    fn header(&mut self) {
        // 1. the tuning error from the continuous part of the leader
        let f = self.s - WIN as i64;
        let base_d = self.d_hz;
        let mut e_at = Vec::new();
        let (mut best_e, mut best_d) = (-1.0, base_d);
        for g in 0..25 {
            let d = base_d - 15.0 + 1.25 * g as f64;
            let e1 = self.tone_mag(f - 480, 464, LEAD1 + d);
            let e2 = self.tone_mag(f - 480, 464, LEAD2 + d);
            let e = e1 * e1 + e2 * e2;
            e_at.push(e);
            if e > best_e {
                best_e = e;
                best_d = d;
            }
        }
        let k = ((best_d - (base_d - 15.0)) / 1.25).round() as usize;
        if k > 0 && k + 1 < e_at.len() {
            let (a, b, c) = (e_at[k - 1], e_at[k], e_at[k + 1]);
            let den = a - 2.0 * b + c;
            if den < 0.0 {
                best_d += 1.25 * 0.5 * (a - c) / den;
            }
        }
        self.d_hz = best_d;
        // 2. the symbol timing from the ten type symbols
        let metric = |me: &Self, sh: i64| -> f64 {
            (0..HEADER_SYMS)
                .map(|k| {
                    let m = me.tones(1425.0, 50.0, me.s + sh + (k * WIN) as i64, WIN);
                    let sum: f64 = m.iter().map(|v| v * v).sum();
                    let mx = m.iter().map(|v| v * v).fold(0.0, f64::max);
                    if sum > 0.0 { mx / sum } else { 0.0 }
                })
                .sum()
        };
        let (mut best_sh, mut best_m) = (0i64, -1.0);
        for sh in (-24..=24).step_by(3) {
            let v = metric(self, sh);
            if v > best_m + 1e-9 {
                best_m = v;
                best_sh = sh;
            }
        }
        let c0 = best_sh;
        for sh in c0 - 3..=c0 + 3 {
            if sh != c0 {
                let v = metric(self, sh);
                if v > best_m + 1e-9 {
                    best_m = v;
                    best_sh = sh;
                }
            }
        }
        self.s += best_sh;
        let m: Vec<[f64; 4]> = (0..HEADER_SYMS)
            .map(|k| self.tones(1425.0, 50.0, self.s + (k * WIN) as i64, WIN))
            .collect();
        let (mut snr_num, mut snr_den) = (0.0, 0.0);
        for mk in &m {
            let e: Vec<f64> = mk.iter().map(|v| v * v).collect();
            let mx = e.iter().cloned().fold(0.0, f64::max);
            let oth: f64 = e.iter().sum();
            snr_num += mx;
            snr_den += (oth - mx) / 3.0;
        }
        let hard = |k: usize| -> u8 {
            (0..4).fold(0usize, |s, j| if m[k][j] > m[k][s] { j } else { s }) as u8
        };
        let dist = |k: usize, sym: u8| -> f64 {
            let sum: f64 = m[k].iter().sum();
            if sum > 0.0 {
                1.0 - m[k][sym as usize] / sum
            } else {
                1.0
            }
        };
        let mut best_code = None;
        let mut best_dist = 9.0;
        for c in 0..=255u8 {
            if proto::frame_def(c).is_none() {
                continue;
            }
            let par = proto::type_parity(c);
            let mut d = dist(4, par) + dist(9, par);
            for k in 0..4 {
                d += dist(k, (c >> (6 - 2 * k)) & 3);
            }
            d /= 6.0;
            if d < best_dist {
                best_dist = d;
                best_code = Some(c);
            }
        }
        let Some(code) = best_code.filter(|_| best_dist <= MAX_DIST) else {
            self.give_up();
            return;
        };
        // the check: the hard symbols are the type and its parity
        let par = proto::type_parity(code);
        let hard_ok = (0..4).all(|k| hard(k) == (code >> (6 - 2 * k)) & 3)
            && hard(4) == par
            && hard(9) == par;
        if !hard_ok {
            self.give_up();
            return;
        }
        let b1 = (5..9).fold(0u8, |b, k| (b << 2) | hard(k));
        let def = proto::frame_def(code).unwrap_or_default();
        self.cur = FrameLog {
            code,
            sid: code ^ b1,
            def: def.clone(),
            offset_hz: self.d_hz,
            tone_snr_db: if snr_den > 0.0 {
                (10.0 * (snr_num / snr_den).log10()).clamp(-20.0, 60.0)
            } else {
                40.0
            },
            time_sec: (self.s - 160) as f64 / FS,
            ..Default::default()
        };
        if matches!(def.kind, Kind::Ack | Kind::Nak) {
            self.cur.quality = Some(proto::ack_quality(code) as i32);
        }
        match proto::body_length(code) {
            None => {
                // PSK, QAM, 600 baud: the header only; quiet for the frame's length
                let bps = match def.modulation {
                    "4PSK" => 2.0,
                    "8PSK" => 3.0,
                    "16QAM" => 4.0,
                    _ => 2.0,
                };
                let bytes = (1 + def.data_bytes + 2 + def.rs_bytes) as f64;
                let secs = if def.baud > 0 {
                    bytes * 8.0 / bps / def.baud as f64 + 0.1
                } else {
                    0.5
                };
                self.finish(self.s + HEADER_SAMPLES + (secs * FS) as i64);
            }
            Some(0) => self.finish(self.s + HEADER_SAMPLES),
            Some(n) => {
                self.body_len = n;
                self.sym_len = if def.kind == Kind::Data && def.baud == 100 {
                    80
                } else {
                    WIN
                };
                self.end_need = self.s + HEADER_SAMPLES + (n * 4 * self.sym_len) as i64 + 8;
                self.ref_pow = (self.sumsq / WIN as f64).max(1e-12);
                self.low_run = 0;
                self.st = St::BodyWait;
            }
        }
    }

    fn body(&mut self, cut: bool) {
        if cut {
            self.cur.body_read = true;
            self.finish(self.na);
            return;
        }
        let (base, step) = if self.sym_len == 80 {
            (1350.0, 100.0)
        } else {
            (1425.0, 50.0)
        };
        let mut pos = self.s + HEADER_SAMPLES;
        let mut by = vec![0u8; self.body_len];
        for b in by.iter_mut() {
            let mut v = 0u8;
            for _ in 0..4 {
                let m = self.tones(base, step, pos, self.sym_len);
                let s = (0..4).fold(0usize, |s, j| if m[j] > m[s] { j } else { s });
                v = (v << 2) | s as u8;
                pos += self.sym_len as i64;
            }
            *b = v;
        }
        self.cur.body_read = true;
        if let Some(p) = proto::parse_body(self.cur.code, &by) {
            self.cur.body_ok = true;
            self.cur.rs_fixed = p.rs_fixed;
            self.cur.from = p.from;
            self.cur.to = p.to;
            self.cur.locator = p.locator;
            self.cur.leader_ms = p.leader_ms;
            self.cur.snr_db = p.snr_db;
            if p.quality.is_some() {
                self.cur.quality = p.quality;
            }
            self.cur.payload = p.payload;
        }
        self.finish(pos + WIN as i64);
    }

    fn finish(&mut self, resume: i64) {
        self.headers_ok += 1;
        self.frames.push(std::mem::take(&mut self.cur));
        self.st = St::Search;
        self.skip_until = resume;
        self.clear_hist();
    }
}
