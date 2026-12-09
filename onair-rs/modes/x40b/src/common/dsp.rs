// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Signal processing blocks: the FFT, the decimator, the carrier gate, the Welch spectrum and the ASK slicer.

use super::*;

/// Power in dB, floored at -140 dB.
pub fn to_db(p: f32) -> f32 {
    10.0 * p.max(1e-14).log10()
}

/// In-place radix-2 FFT of a power-of-two length (forward, unnormalised).
pub fn fftx(a: &mut [C32]) {
    let n = a.len();
    if n < 2 || !n.is_power_of_two() {
        return;
    }
    let mut j = 0usize;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j ^= bit;
        if i < j {
            a.swap(i, j);
        }
    }
    let mut len = 2;
    while len <= n {
        let ang = -2.0 * PI / len as f64;
        let wl = C32::new(ang.cos() as f32, ang.sin() as f32);
        let mut i = 0;
        while i < n {
            let mut w = C32::new(1.0, 0.0);
            for k in 0..len / 2 {
                let u = a[i + k];
                let v = a[i + k + len / 2] * w;
                a[i + k] = u + v;
                a[i + k + len / 2] = u - v;
                w *= wl;
            }
            i += len;
        }
        len <<= 1;
    }
}

/// Windowed-sinc (Blackman) low-pass with decimation by an integer factor, complex in and out.
#[derive(Clone, Default)]
pub struct Decimator {
    pub(super) h: Vec<f32>,
    pub(super) hist: Vec<C32>,
    pub(super) d: usize,
    pub(super) pos: usize,
    pub(super) phase: usize,
    pub(super) fs: f64,
}

impl Decimator {
    /// `cutoff`: the pass edge in Hz; the output rate is fs / d. False when fs / d < 2 * cutoff.
    pub fn configure(&mut self, fs: f64, d: usize, cutoff: f64) -> bool {
        self.d = d.max(1);
        self.fs = fs;
        if !(fs > 0.0) || fs / (self.d as f64) < 2.0 * cutoff * 0.999 {
            return false;
        }
        let half = fs / self.d as f64 * 0.5;
        let taps = ((4.0 * fs / (half - cutoff + 1.0).max(50.0)) as usize).max(31) | 1;
        let n = taps.min(2047) | 1;
        let fc = (cutoff + (half - cutoff) * 0.5) / fs;
        let mut h = vec![0f32; n];
        let mut s = 0.0f64;
        for (i, hv) in h.iter_mut().enumerate() {
            let m = i as f64 - (n - 1) as f64 / 2.0;
            let sinc = if m == 0.0 {
                2.0 * fc
            } else {
                (2.0 * PI * fc * m).sin() / (PI * m)
            };
            let w = 0.42 - 0.5 * (2.0 * PI * i as f64 / (n - 1) as f64).cos()
                + 0.08 * (4.0 * PI * i as f64 / (n - 1) as f64).cos();
            *hv = (sinc * w) as f32;
            s += *hv as f64;
        }
        for v in h.iter_mut() {
            *v /= s as f32;
        }
        // reversed so that the newest sample meets h[n-1] as in the C++ ring walk
        self.h = h;
        self.hist = vec![C32::new(0.0, 0.0); 2 * n];
        self.pos = 0;
        self.phase = 0;
        true
    }
    pub fn reset(&mut self) {
        self.hist.iter_mut().for_each(|v| *v = C32::new(0.0, 0.0));
        self.pos = 0;
        self.phase = 0;
    }
    pub fn out_rate(&self) -> f64 {
        self.fs / self.d.max(1) as f64
    }
    #[inline]
    pub fn push(&mut self, x: C32) -> Option<C32> {
        let l = self.h.len();
        if l == 0 {
            return None;
        }
        self.hist[self.pos] = x;
        self.hist[self.pos + l] = x;
        self.pos += 1;
        if self.pos == l {
            self.pos = 0;
        }
        self.phase += 1;
        if self.phase < self.d {
            return None;
        }
        self.phase = 0;
        let b = &self.hist[self.pos..self.pos + l];
        let (mut re, mut im) = (0f32, 0f32);
        for (v, h) in b.iter().zip(self.h.iter()) {
            re += v.re * h;
            im += v.im * h;
        }
        Some(C32::new(re, im))
    }
}

/// Is there a carrier? One narrow line holding a share of the channel power that noise alone cannot give
/// (one windowed FFT of 0.2 - 0.4 s; the line is the strongest 5 bins).
#[derive(Clone, Default)]
pub struct CarrierGate {
    pub(super) n: usize,
    pub(super) thr: f64,
    pub(super) w: Vec<f32>,
    pub(super) buf: Vec<C32>,
    pub(super) present: bool,
    pub(super) fraction: f32,
}

impl CarrierGate {
    pub fn configure(&mut self, rate: f64, min_fraction: f64) {
        self.n = 256;
        while (self.n * 2) as f64 <= rate * 0.4 && self.n < 32768 {
            self.n *= 2;
        }
        self.thr = min_fraction;
        let n = self.n;
        self.w = (0..n)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / n as f64).cos()) as f32)
            .collect();
        self.reset();
    }
    pub fn reset(&mut self) {
        self.buf.clear();
        self.present = false;
        self.fraction = 0.0;
    }
    pub fn push(&mut self, a: C32) {
        if self.n == 0 {
            return;
        }
        self.buf.push(a);
        if self.buf.len() >= self.n {
            self.look();
        }
    }
    pub fn present(&self) -> bool {
        self.present
    }
    pub(super) fn look(&mut self) {
        let n = self.n;
        let mut f: Vec<C32> = self.buf.iter().zip(&self.w).map(|(a, w)| a * w).collect();
        self.buf.clear();
        fftx(&mut f);
        let p: Vec<f64> = f.iter().map(|v| v.norm_sqr() as f64).collect();
        let tot: f64 = p.iter().sum();
        let mut best = 0f64;
        for k in 0..n {
            let mut q = 0.0;
            for d in -2i64..=2 {
                q += p[((k as i64 + d + n as i64) % n as i64) as usize];
            }
            best = best.max(q);
        }
        self.fraction = if tot > 0.0 { (best / tot) as f32 } else { 0.0 };
        self.present = self.fraction as f64 > self.thr;
    }
}

/// Welch power spectrum of a real signal; band(f0, f1) is the mean squared amplitude between f0 and f1.
#[derive(Clone, Default)]
pub struct RealWelch {
    pub(super) rate: f64,
    pub(super) norm: f64,
    pub(super) n: usize,
    pub(super) cnt: usize,
    pub(super) w: Vec<f32>,
    pub(super) acc: Vec<f64>,
    pub(super) buf: Vec<C32>,
}

impl RealWelch {
    pub fn configure(&mut self, rate: f64, n: usize) {
        self.rate = rate;
        self.n = n.max(2);
        let n = self.n;
        self.w = (0..n)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos()) as f32)
            .collect();
        let s2: f64 = self.w.iter().map(|w| (*w as f64) * (*w as f64)).sum();
        self.norm = 1.0 / (n as f64 * s2);
        self.acc = vec![0.0; n / 2 + 1];
        self.cnt = 0;
        self.buf = vec![C32::default(); n];
    }
    pub fn bins(&self) -> usize {
        self.n / 2 + 1
    }
    pub fn bin_hz(&self) -> f64 {
        self.rate / self.n as f64
    }
    pub fn clear(&mut self) {
        self.acc.iter_mut().for_each(|v| *v = 0.0);
        self.cnt = 0;
    }
    pub fn add(&mut self, x: &[f32]) {
        let n = self.n;
        if x.len() < n {
            return;
        }
        for i in 0..n {
            self.buf[i] = C32::new(x[i] * self.w[i], 0.0);
        }
        fftx(&mut self.buf);
        for k in 0..=n / 2 {
            let m = if k == 0 || k == n / 2 { 1.0 } else { 2.0 };
            self.acc[k] += self.buf[k].norm_sqr() as f64 * self.norm * m;
        }
        self.cnt += 1;
    }
    pub fn band(&self, f0: f64, f1: f64) -> f64 {
        if self.cnt == 0 {
            return 0.0;
        }
        let a = ((f0 / self.bin_hz()).floor().max(0.0)) as usize;
        let b = ((f1 / self.bin_hz()).ceil() as i64).min((self.n / 2) as i64);
        if b < a as i64 {
            return 0.0;
        }
        let s: f64 = self.acc[a..=b as usize].iter().sum();
        s / self.cnt as f64
    }
}

/// Envelope slicer for on-off keyed signals: a hysteresis comparator between decaying high and low trackers;
/// `push` returns Some((time of the change in seconds, level before)) at a change.
#[derive(Clone, Default)]
pub struct AskSlicer {
    pub(super) rate: f64,
    pub(super) track_sec: f64,
    pub(super) hyst: f32,
    pub(super) sigmas: f32,
    pub(super) n: u64,
    pub(super) cross_up: f64,
    pub(super) cross_down: f64,
    pub(super) y: f32,
    pub(super) hi: f32,
    pub(super) lo: f32,
    pub(super) mean: f32,
    pub(super) swing: f32,
    pub(super) noise: f32,
    pub(super) prev_e: f32,
    pub(super) init: bool,
    pub(super) state: i32,
}

impl AskSlicer {
    pub fn configure(&mut self, rate: f64, track_sec: f64, hyst: f64, min_sigmas: f64) {
        self.rate = rate;
        self.track_sec = track_sec;
        self.hyst = hyst as f32;
        self.sigmas = min_sigmas as f32;
        self.reset();
    }
    pub fn reset(&mut self) {
        self.cross_up = 0.0;
        self.cross_down = 0.0;
        self.n = 0;
        self.y = 0.0;
        self.hi = 0.0;
        self.lo = 0.0;
        self.mean = 0.0;
        self.swing = 0.0;
        self.noise = 0.0;
        self.prev_e = 0.0;
        self.init = false;
        self.state = 0;
    }
    pub fn carrier(&self) -> f32 {
        self.mean
    }
    pub fn seen(&self) -> bool {
        self.init
    }
    pub fn swing(&self) -> f32 {
        self.swing
    }
    pub fn push(&mut self, e: f32) -> Option<(f64, i32)> {
        self.n += 1;
        let t = self.n as f64 / self.rate;
        let y_prev = self.y;
        self.y += 0.5 * (e - self.y);
        self.mean += 0.0005 * (e - self.mean);
        if !self.init {
            self.init = true;
            self.hi = e;
            self.lo = e;
            self.y = e;
            self.mean = e;
            self.prev_e = e;
            return None;
        }
        if t < 0.02 {
            self.hi = self.y;
            self.lo = self.y;
            self.mean = self.y;
            self.prev_e = e;
            return None;
        }
        let d = 1.0 / (self.track_sec * self.rate) as f32;
        if self.y > self.hi {
            self.hi = self.y;
        } else {
            self.hi -= d * (self.hi - self.y);
        }
        if self.y < self.lo {
            self.lo = self.y;
        } else {
            self.lo += d * (self.y - self.lo);
        }
        let span = self.hi - self.lo;
        let mid = 0.5 * (self.hi + self.lo);
        let dd = e - self.prev_e;
        self.prev_e = e;
        if dd.abs() < 0.25 * span + 1e-9 {
            self.noise += 0.001 * (dd * dd - self.noise);
        }
        let sigma = (self.noise.max(1e-20) * 0.5).sqrt();
        if span < self.sigmas * sigma + 1e-6 * self.mean.max(1e-6) {
            self.state = 0;
            return None;
        }
        let mut ns = self.state;
        if self.y > mid + self.hyst * span {
            ns = 1;
        } else if self.y < mid - self.hyst * span {
            ns = 0;
        }
        if (y_prev >= mid) != (self.y >= mid) {
            let dy = self.y - y_prev;
            let tc = if dy.abs() > 1e-12 {
                t - (1.0 - ((mid - y_prev) / dy) as f64) / self.rate
            } else {
                t
            };
            if self.y >= mid {
                self.cross_up = tc;
            } else {
                self.cross_down = tc;
            }
        }
        if ns != self.state {
            let mut tc = if ns != 0 {
                self.cross_up
            } else {
                self.cross_down
            };
            if tc <= 0.0 || t - tc > 6.0 / self.rate {
                tc = t;
            }
            let before = self.state;
            self.state = ns;
            self.swing = 0.99 * self.swing + 0.01 * span;
            return Some((tc, before));
        }
        None
    }
}
