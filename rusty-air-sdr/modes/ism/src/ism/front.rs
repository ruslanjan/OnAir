// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ISM sensors: the burst detector and the OOK / FSK pulse front end. Port of the analysis part of core/src/ism/ism_rx.cpp.
//!
//! A burst is found by short FFT frames (128 us) whose bins rise 13 dB over a per-bin floor; when the band is quiet again for
//! 25 ms its samples (with 1 ms before and 0.5 ms after) are cut from a ring and analysed at once: up to three signals in it are
//! found from the bins that rose, each is mixed down, filtered to +-110 kHz and decimated to about 500 kHz. FSK is tried first
//! (the carrier stays up and the discriminator takes two values); otherwise the envelope is sliced as OOK. The pulse lengths go to
//! the protocol layer (`proto::decode`). The C++ runs the analysis on a worker thread; here it runs inside `process`, synchronously,
//! with a bounded ring, so the output does not depend on the block size.

use super::proto::{Reading, decode};
use super::slice::Train;
use rusty_air_sdr_core::Complex32;
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::Arc;

const FRAME_SEC: f64 = 128e-6;
const HANG_SEC: f64 = 0.025;
const PRE_SEC: f64 = 0.001;
const POST_SEC: f64 = 0.0005;
const GROUP_HZ: f64 = 120e3;
const APART_HZ: f64 = 150e3;
const CUT_HZ: f64 = 110e3;
const DEMOD_RATE: f64 = 500e3;
const SPLIT_SEC: f64 = 200e-6;

/// A train that the front end hands on, with what it measured.
#[derive(Clone, Debug)]
pub struct Found {
    pub train: Train,
    /// What the protocols read from it (empty: an unknown train).
    pub readings: Vec<Reading>,
    /// Offset of the signal from the centre of the samples, Hz.
    pub offset_hz: f64,
    pub rssi_db: f32,
    pub snr_db: f32,
    pub dev_hz: f32,
    /// Start of the burst, seconds of input.
    pub sec: f64,
}

pub struct FrontEnd {
    rate: f64,
    thr_lin: f32,
    pub narrow_retry: bool,
    n: usize,
    dec: usize,
    rd: f64,
    fft: Arc<dyn Fft<f32>>,
    scratch: Vec<rustfft::num_complex::Complex<f32>>,
    win: Vec<f32>,
    floor_p: Vec<f32>,
    excess: Vec<f32>,
    fbuf: Vec<Complex32>,
    work: Vec<Complex32>,
    pbuf: Vec<f32>,
    fpos: usize,
    frames: u64,
    taps: Vec<f32>,
    ring: Vec<Complex32>,
    ring_mask: usize,
    total: u64,
    in_burst: bool,
    b_start: u64,
    b_last: u64,
    idle: usize,
    hang_frames: usize,
    max_burst: u64,
    pub bursts: u64,
}

impl FrontEnd {
    pub fn new(rate: f64, thr_db: f32) -> FrontEnd {
        let rate = if rate.is_finite() && rate >= 50e3 {
            rate
        } else {
            2e6
        };
        let mut n = 64usize;
        while n < 4096 && (n as f64) < rate * FRAME_SEC {
            n *= 2;
        }
        let fft = FftPlanner::<f32>::new().plan_fft_forward(n);
        let scratch = vec![Default::default(); fft.get_inplace_scratch_len()];
        let win = (0..n)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / n as f64).cos()) as f32)
            .collect();
        let dec = ((rate / DEMOD_RATE).round() as usize).max(1);
        let rd = rate / dec as f64;
        let nt = ((3.3 * rate / 80e3).ceil() as usize) | 1;
        let fc = (CUT_HZ / rate).min(0.5);
        let mut taps: Vec<f32> = (0..nt)
            .map(|i| {
                let m = i as f64 - (nt - 1) as f64 / 2.0;
                let h = if m == 0.0 {
                    2.0 * fc
                } else {
                    (2.0 * PI * fc * m).sin() / (PI * m)
                };
                let w = if nt > 1 {
                    0.54 - 0.46 * (2.0 * PI * i as f64 / (nt - 1) as f64).cos()
                } else {
                    1.0
                };
                (h * w) as f32
            })
            .collect();
        let s: f32 = taps.iter().sum();
        if s.abs() > 1e-9 {
            for t in taps.iter_mut() {
                *t /= s;
            }
        }
        let mut rn = 1usize;
        while (rn as f64) < rate * 1.2 && rn < (1 << 22) {
            rn <<= 1;
        }
        FrontEnd {
            rate,
            thr_lin: 10f32.powf(thr_db / 10.0),
            narrow_retry: true,
            n,
            dec,
            rd,
            fft,
            scratch,
            win,
            floor_p: vec![0.0; n],
            excess: vec![0.0; n],
            fbuf: vec![Complex32::default(); n],
            work: vec![Complex32::default(); n],
            pbuf: vec![0.0; n],
            fpos: 0,
            frames: 0,
            taps,
            ring: vec![Complex32::default(); rn],
            ring_mask: rn - 1,
            total: 0,
            in_burst: false,
            b_start: 0,
            b_last: 0,
            idle: 0,
            hang_frames: ((HANG_SEC * rate / n as f64) as usize).max(4),
            max_burst: (rn as f64 * 0.75) as u64,
            bursts: 0,
        }
    }

    pub fn rate(&self) -> f64 {
        self.rate
    }

    /// Seconds of input so far.
    pub fn time_sec(&self) -> f64 {
        self.total as f64 / self.rate
    }

    /// The noise floor in dB of full scale per bin (the median-ish level the detector learned).
    pub fn noise_db(&self) -> f32 {
        let n = self.n;
        let nf: f64 = self.floor_p[2..n - 1]
            .iter()
            .map(|&v| v as f64)
            .sum::<f64>()
            / (n - 3) as f64;
        (10.0 * (nf.max(1e-30) / (n as f64 * n as f64 * 0.375)).log10()) as f32
    }

    pub fn feed(&mut self, x: &[Complex32], out: &mut Vec<Found>) {
        for &v0 in x {
            let v = if v0.re.is_finite() && v0.im.is_finite() {
                v0
            } else {
                Complex32::default()
            };
            self.ring[(self.total as usize) & self.ring_mask] = v;
            self.total += 1;
            self.fbuf[self.fpos] = v;
            self.fpos += 1;
            if self.fpos == self.n {
                self.fpos = 0;
                self.frame(self.total, out);
            }
        }
    }

    fn bin_hz(&self, k: usize) -> f64 {
        let n = self.n as i64;
        let kk = if (k as i64) < n / 2 {
            k as i64
        } else {
            k as i64 - n
        };
        kk as f64 * self.rate / self.n as f64
    }

    fn frame(&mut self, end: u64, out: &mut Vec<Found>) {
        let n = self.n;
        for i in 0..n {
            self.work[i] = self.fbuf[i] * self.win[i];
        }
        self.fft
            .process_with_scratch(&mut self.work, &mut self.scratch);
        let mut tot = 0.0f64;
        for k in 0..n {
            self.pbuf[k] = self.work[k].norm_sqr();
            tot += self.pbuf[k] as f64;
        }
        if !tot.is_finite() {
            return;
        }
        let learn = self.frames < 30;
        let thr = self.thr_lin;
        let mut act = 0;
        for k in 0..n {
            let p = self.pbuf[k];
            let f = &mut self.floor_p[k];
            if self.frames == 0 {
                *f = p;
            } else if learn {
                *f = 0.8 * *f + 0.2 * p;
            }
            // bin 0 only is left out (the C++ also left out bins 1 and N-1: its radio sat 250 kHz off the dial; here the channel is
            // centred on the dial, where a sensor on its nominal frequency is)
            let over = !learn && *f > 0.0 && p > *f * thr && k != 0;
            if over {
                act += 1;
                self.excess[k] += p - *f;
            }
            if !learn {
                let a = if self.in_burst {
                    0.00005
                } else if p < *f * thr {
                    0.01
                } else {
                    0.00005
                };
                *f += a * (p - *f);
            }
            if f.is_nan() || *f < 1e-30 {
                *f = 1e-30;
            }
        }
        self.frames += 1;
        if act > 0 {
            if !self.in_burst {
                self.in_burst = true;
                self.b_start = end.saturating_sub(n as u64);
                for k in 0..n {
                    let p = self.pbuf[k];
                    self.excess[k] = if p > self.floor_p[k] * thr {
                        p - self.floor_p[k]
                    } else {
                        0.0
                    };
                }
            }
            self.b_last = end;
            self.idle = 0;
            if self.b_last - self.b_start > self.max_burst {
                // a carrier that came up: take it into the floor, drop the burst
                for k in 0..n {
                    if self.pbuf[k] > self.floor_p[k] * thr {
                        self.floor_p[k] = self.pbuf[k];
                    }
                }
                self.in_burst = false;
                self.excess.fill(0.0);
            }
        } else if self.in_burst {
            self.idle += 1;
            if self.idle >= self.hang_frames {
                self.in_burst = false;
                self.burst(out);
                self.excess.fill(0.0);
            }
        } else {
            self.excess.fill(0.0);
        }
    }

    fn burst(&mut self, out: &mut Vec<Found>) {
        let pre = (PRE_SEC * self.rate) as u64;
        let post = (POST_SEC * self.rate) as u64;
        let mut s0 = self.b_start.saturating_sub(pre);
        let s1 = self.total.min(self.b_last + post);
        let rl = self.ring.len() as u64;
        if self.total > rl && s0 < self.total - rl {
            s0 = self.total - rl;
        }
        if s1 <= s0 + 64 {
            return;
        }
        let x: Vec<Complex32> = (s0..s1)
            .map(|i| self.ring[(i as usize) & self.ring_mask])
            .collect();
        self.bursts += 1;
        let excess = self.excess.clone();
        self.analyse(&x, &excess, s0, out);
    }

    /// The signals of one burst (up to three, at least 150 kHz apart), each demodulated.
    pub fn analyse(&self, x: &[Complex32], excess: &[f32], s0: u64, out: &mut Vec<Found>) {
        let n = self.n;
        let mut e = excess.to_vec();
        let bw = self.rate / n as f64;
        let grp = ((GROUP_HZ / bw).ceil() as i64).max(1);
        let clr = (APART_HZ / bw).ceil() as i64;
        let mut found: Vec<f64> = Vec::new();
        let mut first = 0.0f32;
        for sig in 0..3 {
            let mut kb: Option<usize> = None;
            for k in 0..n {
                if e[k] > 0.0 && kb.is_none_or(|b| e[k] > e[b]) {
                    kb = Some(k);
                }
            }
            let Some(kb) = kb else { break };
            if sig == 0 {
                first = e[kb];
            } else if e[kb] < 0.02 * first {
                break;
            }
            let fpk = self.bin_hz(kb);
            let (mut sw, mut sf) = (0.0f64, 0.0f64);
            for d in -grp..=grp {
                let k = (kb as i64 + d).rem_euclid(n as i64) as usize;
                if e[k] <= 0.0 {
                    continue;
                }
                sw += e[k] as f64;
                sf += e[k] as f64 * (fpk + d as f64 * bw);
            }
            let fc = if sw > 0.0 { sf / sw } else { fpk };
            let apart = found.iter().all(|f| (f - fc).abs() >= APART_HZ);
            for d in -clr..=clr {
                e[(kb as i64 + d).rem_euclid(n as i64) as usize] = 0.0;
            }
            if apart {
                found.push(fc);
            }
        }
        for fc in found {
            self.demod(x, fc, s0, out);
        }
    }

    fn demod(&self, x: &[Complex32], fc: f64, s0: u64, out: &mut Vec<Found>) {
        let l = x.len();
        let nt = self.taps.len();
        if l < nt + 16 {
            return;
        }
        let w = -2.0 * PI * fc / self.rate;
        // the phase of sample s0 + i, kept exact over long inputs
        let ph0 = (w * s0 as f64).rem_euclid(2.0 * PI);
        let m: Vec<Complex32> = x
            .iter()
            .enumerate()
            .map(|(i, &v)| {
                let a = ph0 + w * i as f64;
                v * Complex32::new(a.cos() as f32, a.sin() as f32)
            })
            .collect();
        let mm = (l - nt) / self.dec;
        let mut y = vec![Complex32::default(); mm];
        for (k, yk) in y.iter_mut().enumerate() {
            let p = &m[k * self.dec..k * self.dec + nt];
            let (mut re, mut im) = (0.0f32, 0.0f32);
            for (t, q) in self.taps.iter().zip(p) {
                re += t * q.re;
                im += t * q.im;
            }
            *yk = Complex32::new(re, im);
        }
        Demod::new(self, y, fc, s0).run(out);
    }
}

mod demod;
mod fsk;
use demod::*;
pub use fsk::*;
