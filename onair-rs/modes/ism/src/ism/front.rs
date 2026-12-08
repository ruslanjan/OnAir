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
use onair_core::Complex32;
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

/// The analysis of one signal of one burst at the decimated rate.
struct Demod<'a> {
    fe: &'a FrontEnd,
    y: Vec<Complex32>,
    m: usize,
    rd: f64,
    w2: usize,
    skip: usize,
    head: usize,
    tail: usize,
    noise_p: f64,
    us: f64,
    fc: f64,
    sec: f64,
    mag_w: Vec<f32>,
    mag_n: Vec<f32>,
}

/// Pulses from an on / off state between `first` and `last`.
fn train_of(st: &[u8], first: usize, last: usize, us: f64, fsk: bool) -> Train {
    let mut t = Train { fsk, p: Vec::new() };
    let mut j = first;
    while j <= last {
        let a = j;
        while j <= last && st[j] != 0 {
            j += 1;
        }
        let pl = j - a;
        let a = j;
        while j <= last && st[j] == 0 {
            j += 1;
        }
        let g = if j > last {
            1e6
        } else {
            ((j - a) as f64 * us) as f32
        };
        t.push((pl as f64 * us) as f32, g);
    }
    t
}

impl<'a> Demod<'a> {
    fn new(fe: &'a FrontEnd, y: Vec<Complex32>, fc: f64, s0: u64) -> Demod<'a> {
        let m = y.len();
        let rd = fe.rd;
        let w1 = ((rd * 20e-6).round() as usize).max(2);
        let w2 = ((rd * 8e-6).round() as usize).max(1);
        // the wide envelope: |y| over 8 us; the narrow one: a 20 us complex average, then its magnitude over 8 us
        let mut mag_w = vec![0f32; m];
        let mut mag_n = vec![0f32; m];
        {
            let (mut car, mut cai) = (0f64, 0f64);
            let mut a = vec![0f32; m];
            let mut b = vec![0f32; m];
            for k in 0..m {
                car += y[k].re as f64;
                cai += y[k].im as f64;
                if k >= w1 {
                    car -= y[k - w1].re as f64;
                    cai -= y[k - w1].im as f64;
                }
                a[k] = ((car * car + cai * cai).sqrt() / (k + 1).min(w1) as f64) as f32;
                b[k] = y[k].norm();
            }
            let (mut acc_a, mut acc_b) = (0f64, 0f64);
            for k in 0..m {
                acc_a += a[k] as f64;
                acc_b += b[k] as f64;
                if k >= w2 {
                    acc_a -= a[k - w2] as f64;
                    acc_b -= b[k - w2] as f64;
                }
                let nn = (k + 1).min(w2) as f64;
                mag_n[k] = (acc_a / nn) as f32;
                mag_w[k] = (acc_b / nn) as f32;
            }
        }
        let head = (m / 4).min((0.8 * PRE_SEC * rd) as usize);
        let tail = (m / 4).min((0.8 * POST_SEC * rd) as usize);
        let skip = 12 + w1;
        let mut noise_p = 1e-20;
        if head > skip {
            let hp: f64 = y[skip..head].iter().map(|v| v.norm_sqr() as f64).sum();
            noise_p = (hp / (head - skip) as f64).max(1e-20);
        }
        Demod {
            fe,
            y,
            m,
            rd,
            w2,
            skip,
            head,
            tail,
            noise_p,
            us: 1e6 / rd,
            fc,
            sec: s0 as f64 / fe.rate,
            mag_w,
            mag_n,
        }
    }

    /// On / off: levels from the noise before (and after) the burst and the middle of the samples clearly above it, a 2-sample
    /// debounce.
    fn slice(&self, mag: &[f32]) -> Option<Vec<u8>> {
        let m = self.m;
        let stats = |a: usize, b: usize| {
            let (mut s1, mut s2) = (0f64, 0f64);
            for &v in &mag[a..b] {
                s1 += v as f64;
                s2 += v as f64 * v as f64;
            }
            let mean = s1 / (b - a) as f64;
            (mean, (s2 / (b - a) as f64 - mean * mean).max(0.0).sqrt())
        };
        let (mut lo, mut sd) = stats(self.skip, self.head);
        if self.tail > 16 {
            let (l2, s2) = stats(m - self.tail, m);
            if l2 < lo {
                lo = l2;
                sd = s2;
            }
        }
        let mut sm: Vec<f32> = mag
            .iter()
            .copied()
            .filter(|&v| v as f64 > lo + 6.0 * sd + 1e-12)
            .collect();
        if sm.len() < 20 {
            return None;
        }
        let mid = sm.len() / 2;
        let (_, hi, _) = sm.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
        let hi = *hi as f64;
        if hi.is_nan() || hi <= lo * 1.6 {
            return None;
        }
        let on = (lo + 0.55 * (hi - lo)) as f32;
        let off = (lo + 0.45 * (hi - lo)) as f32;
        let mut st = vec![0u8; m];
        let (mut s, mut cand, mut run) = (0u8, 0u8, 0usize);
        for k in 0..m {
            let want = if s != 0 {
                u8::from(mag[k] >= off)
            } else {
                u8::from(mag[k] > on)
            };
            if want != s {
                if want == cand {
                    run += 1;
                } else {
                    cand = want;
                    run = 1;
                }
                if run >= 2 {
                    s = want;
                    for b in 0..run {
                        st[k - b] = s;
                    }
                    run = 0;
                    continue;
                }
            } else {
                run = 0;
            }
            st[k] = s;
        }
        Some(st)
    }

    /// (samples on, first, last, mean power while on)
    fn span(&self, st: &[u8]) -> (usize, usize, usize, f64) {
        let (mut n, mut first, mut last, mut p) = (0usize, self.m, 0usize, 0f64);
        for k in 0..self.m {
            if st[k] != 0 {
                first = first.min(k);
                last = k;
                n += 1;
                p += self.y[k].norm_sqr() as f64;
            }
        }
        if n > 0 {
            p /= n as f64;
        }
        (n, first, last, p)
    }

    fn db(p: f64) -> f32 {
        (10.0 * p.max(1e-20).log10()) as f32
    }

    fn emit(
        &self,
        t: Train,
        readings: Vec<Reading>,
        off: f64,
        p_on: f64,
        dev: f32,
        out: &mut Vec<Found>,
    ) {
        if t.p.len() < 3 {
            return;
        }
        out.push(Found {
            train: t,
            readings,
            offset_hz: off,
            rssi_db: Self::db(p_on),
            snr_db: Self::db(p_on / self.noise_p),
            dev_hz: dev,
            sec: self.sec,
        });
    }

    fn run(&self, out: &mut Vec<Found>) {
        if self.head < self.skip + 16 {
            return;
        }
        if self.fsk_path(0.9, false, out) {
            return;
        }
        let retry = self.fe.narrow_retry;
        let Some(st) = self.slice(&self.mag_n) else {
            if !self.narrow_try(out) && retry {
                self.fsk_path(0.5, true, out);
            }
            return;
        };
        let (n_on, first, last, p_on) = self.span(&st);
        if n_on < 10 {
            if !self.narrow_try(out) && retry {
                self.fsk_path(0.5, true, out);
            }
            return;
        }
        let mut t = train_of(&st, first, last, self.us, false);
        fold(&mut t, self.rd);
        let rs = decode(&t);
        if rs.is_empty() {
            // a fast ASK (EnOcean: 8 us chips) is smeared by the narrow envelope: slice the channel envelope itself and keep that
            // train only when a protocol reads it
            let mut mag_f = vec![0f32; self.m];
            mag_f[0] = self.y[0].norm();
            for k in 1..self.m {
                mag_f[k] = 0.5 * (self.y[k].norm() + self.y[k - 1].norm());
            }
            if let Some(st2) = self.slice(&mag_f) {
                let (n2, f2, l2, _) = self.span(&st2);
                if n2 >= 10 {
                    let mut t2 = train_of(&st2, f2, l2, self.us, false);
                    fold(&mut t2, self.rd);
                    let r2 = decode(&t2);
                    if !r2.is_empty() {
                        self.emit(t2, r2, self.fc, p_on, 0.0, out);
                        return;
                    }
                }
            }
            if self.narrow_try(out) || (retry && self.fsk_path(0.5, true, out)) {
                return;
            }
        }
        self.emit(t, rs, self.fc, p_on, 0.0, out);
    }

    /// A burst that the standard envelope did not give to any protocol is sliced again with narrower ones (40 / 80 / 160 us
    /// boxcars of the carrier); the protocols' own checks accept or refuse the result.
    fn narrow_try(&self, out: &mut Vec<Found>) -> bool {
        if !self.fe.narrow_retry {
            return false;
        }
        let m = self.m;
        let y = &self.y;
        let (mut ar, mut ai) = (0f64, 0f64);
        for k in 1..m {
            let a = y[k] * y[k - 1].conj();
            ar += a.re as f64;
            ai += a.im as f64;
        }
        let fe = ai.atan2(ar) * self.rd / (2.0 * PI);
        let z: Vec<(f64, f64)> = (0..m)
            .map(|k| {
                let a = -2.0 * PI * fe / self.rd * k as f64;
                let (c, s) = (a.cos(), a.sin());
                let (re, im) = (y[k].re as f64, y[k].im as f64);
                (re * c - im * s, re * s + im * c)
            })
            .collect();
        for us_n in [40.0, 80.0, 160.0] {
            let w1n = ((self.rd * us_n * 1e-6).round() as usize).max(2);
            let mut a = vec![0f32; m];
            let (mut cr, mut ci) = (0f64, 0f64);
            for k in 0..m {
                cr += z[k].0;
                ci += z[k].1;
                if k >= w1n {
                    cr -= z[k - w1n].0;
                    ci -= z[k - w1n].1;
                }
                a[k] = ((cr * cr + ci * ci).sqrt() / (k + 1).min(w1n) as f64) as f32;
            }
            let mut mg = vec![0f32; m];
            let mut acc = 0f64;
            for k in 0..m {
                acc += a[k] as f64;
                if k >= self.w2 {
                    acc -= a[k - self.w2] as f64;
                }
                mg[k] = (acc / (k + 1).min(self.w2) as f64) as f32;
            }
            let Some(s2) = self.slice(&mg) else { continue };
            let (n2, f2, l2, p2) = self.span(&s2);
            if n2 < 10 {
                continue;
            }
            let mut t2 = train_of(&s2, f2, l2, self.us, false);
            fold(&mut t2, self.rd);
            let r2 = decode(&t2);
            if r2.is_empty() {
                continue;
            }
            self.emit(t2, r2, self.fc + fe, p2, 0.0, out);
            return true;
        }
        false
    }

    /// FSK: the carrier stays up and the frequency takes two values. `min_frac`: the share of the burst the envelope must hold up
    /// (0.5 on the second try, with the dropouts of a weak carrier bridged, handing on only what a protocol reads).
    fn fsk_path(&self, min_frac: f64, need_decode: bool, out: &mut Vec<Found>) -> bool {
        let m = self.m;
        let y = &self.y;
        let Some(mut st) = self.slice(&self.mag_w) else {
            return false;
        };
        let (n_on, first, last, p_on) = self.span(&st);
        if n_on < 10 || (n_on as f64) / ((last - first + 1) as f64) < min_frac {
            return false;
        }
        if min_frac < 0.9 {
            st[first..=last].fill(1); // the dropouts of a weak carrier are not gaps
        }
        let mut f0 = vec![0f32; m];
        for k in 1..m {
            f0[k] = (y[k] * y[k - 1].conj()).arg();
        }
        {
            // median of three: the discriminator's clicks at low C/N are single samples
            let g = f0.clone();
            for k in 1..m.saturating_sub(1) {
                f0[k] = g[k - 1].min(g[k]).max(g[k - 1].max(g[k]).min(g[k + 1]));
            }
        }
        let mut fr = vec![0f32; m];
        let mut mid = 0f32;
        let mut dev_hz = 0f32;
        let mut fw = 3usize;
        let mut chip_len = 0usize;
        let mut fsk = false;
        for pass in 0..2 {
            let mut acc = 0f64;
            for k in 0..m {
                acc += f0[k] as f64;
                if k >= fw {
                    acc -= f0[k - fw] as f64;
                }
                fr[k] = (acc / fw as f64) as f32;
            }
            let v: Vec<f32> = (first + fw..=last)
                .filter(|&k| k < m && st[k] != 0)
                .map(|k| fr[k])
                .collect();
            if v.len() <= 20 {
                break;
            }
            let mut sv = v.clone();
            sv.sort_by(|a, b| a.total_cmp(b));
            let (mut c1, mut c2) = (sv[sv.len() / 10], sv[sv.len() * 9 / 10]);
            for _ in 0..12 {
                let md = 0.5 * (c1 + c2);
                let (mut a, mut b, mut na, mut nb) = (0f64, 0f64, 0usize, 0usize);
                for &q in &v {
                    if q < md {
                        a += q as f64;
                        na += 1;
                    } else {
                        b += q as f64;
                        nb += 1;
                    }
                }
                if na > 0 {
                    c1 = (a / na as f64) as f32;
                }
                if nb > 0 {
                    c2 = (b / nb as f64) as f32;
                }
            }
            mid = 0.5 * (c1 + c2);
            dev_hz = ((c2 - c1) as f64 * self.rd / (4.0 * PI)) as f32;
            fsk = dev_hz > 4e3;
            if !fsk || pass == 1 {
                break;
            }
            let mut runs = Vec::new();
            let mut a = first;
            for k in first + 1..=last {
                if (fr[k] > mid) != (fr[k - 1] > mid) {
                    runs.push(k - a);
                    a = k;
                }
            }
            if runs.len() < 8 {
                break;
            }
            runs.sort_unstable();
            let med = runs[runs.len() / 2];
            let big: Vec<usize> = runs.iter().copied().filter(|&r| r * 10 >= med).collect();
            let chip = if big.is_empty() {
                3
            } else {
                big[big.len() / 4]
            };
            chip_len = chip;
            let nfw = (chip / 3).clamp(1, 64);
            if nfw == fw {
                break;
            }
            fw = nfw;
        }
        if !fsk {
            return false;
        }
        let dl = fw / 2;
        let mark = |j: usize| fr[(j + dl).min(m - 1)] > mid;
        let mut mk2: Option<Vec<u8>> = None;
        let split = (SPLIT_SEC * self.rd) as usize;
        let mut any = false;
        let mut k = first;
        while k <= last {
            let mut e = k;
            let mut off_run = 0;
            while e <= last {
                if st[e] == 0 {
                    off_run += 1;
                    if off_run > split {
                        break;
                    }
                } else {
                    off_run = 0;
                }
                e += 1;
            }
            let end = e - off_run;
            let mut t = Train {
                fsk: true,
                p: Vec::new(),
            };
            push_runs(&mut t, k, end, self.us, mark);
            fold(&mut t, self.rd);
            let mut rs = decode(&t);
            if self.fe.narrow_retry && chip_len >= 4 && rs.is_empty() {
                let marks = mk2.get_or_insert_with(|| self.tone_marks(mid, dev_hz, chip_len));
                let mut u = Train {
                    fsk: true,
                    p: Vec::new(),
                };
                push_runs(&mut u, k, end, self.us, |j| marks[j] != 0);
                fold(&mut u, self.rd);
                let ru = decode(&u);
                if !ru.is_empty() {
                    t = u;
                    rs = ru;
                }
            }
            if !need_decode || !rs.is_empty() {
                if t.p.len() >= 3 {
                    any = true;
                }
                self.emit(t, rs, self.fc, p_on, dev_hz, out);
            }
            k = e;
            while k <= last && st[k] == 0 {
                k += 1;
            }
        }
        if need_decode { any } else { true }
    }

    /// The chips judged by the energy at the upper tone against the lower one over half a chip (noncoherent matched detection).
    fn tone_marks(&self, mid: f32, dev_hz: f32, chip_len: usize) -> Vec<u8> {
        let m = self.m;
        let sep = dev_hz as f64 * 4.0 * PI / self.rd;
        let wh = mid as f64 + 0.5 * sep;
        let wl = mid as f64 - 0.5 * sep;
        let w = (chip_len / 2).max(2);
        let mut ph = vec![(0f64, 0f64); m + 1];
        let mut pl = vec![(0f64, 0f64); m + 1];
        for k in 0..m {
            let (re, im) = (self.y[k].re as f64, self.y[k].im as f64);
            let (ch, sh) = ((-wh * k as f64).cos(), (-wh * k as f64).sin());
            let (cl, sl) = ((-wl * k as f64).cos(), (-wl * k as f64).sin());
            ph[k + 1] = (ph[k].0 + re * ch - im * sh, ph[k].1 + re * sh + im * ch);
            pl[k + 1] = (pl[k].0 + re * cl - im * sl, pl[k].1 + re * sl + im * cl);
        }
        (0..m)
            .map(|j| {
                let a = j.saturating_sub(w / 2);
                let b = (a + w).min(m);
                let eh = (ph[b].0 - ph[a].0).powi(2) + (ph[b].1 - ph[a].1).powi(2);
                let el = (pl[b].0 - pl[a].0).powi(2) + (pl[b].1 - pl[a].1).powi(2);
                u8::from(eh > el)
            })
            .collect()
    }
}

/// Mark and space runs between `k` and `end` (the train starts at the first mark).
fn push_runs(t: &mut Train, k: usize, end: usize, us: f64, mark: impl Fn(usize) -> bool) {
    let mut j = k;
    while j < end && !mark(j) {
        j += 1;
    }
    while j < end {
        let a = j;
        while j < end && mark(j) {
            j += 1;
        }
        let pl = j - a;
        let a = j;
        while j < end && !mark(j) {
            j += 1;
        }
        t.push((pl as f64 * us) as f32, ((j - a) as f64 * us) as f32);
    }
}

/// Noise splits a pulse or a gap with a sliver of the other state. The shortest real element is found from the train itself (the
/// quarter point of the lengths, slivers under a tenth of the median left out), and anything under a third of it is merged into
/// its neighbours.
pub fn fold(t: &mut Train, rd: f64) {
    if t.p.len() < 4 {
        return;
    }
    let mut d: Vec<f32> = Vec::with_capacity(t.p.len() * 2);
    for q in &t.p {
        d.push(q.pulse_us);
        d.push(q.gap_us);
    }
    let Some(last) = d.pop() else { return };
    let mut s = d.clone();
    s.sort_by(|a, b| a.total_cmp(b));
    let med = s[s.len() / 2];
    let big: Vec<f32> = s.iter().copied().filter(|&v| v >= 0.1 * med).collect();
    if big.is_empty() {
        return;
    }
    let thr = ((2.5e6 / rd) as f32).max(big[big.len() / 4] / 3.0);
    // the C++ erase loop as one pass: an element under thr is merged with the next into the one before
    let mut o: Vec<f32> = Vec::with_capacity(d.len());
    let mut i = 0;
    while i < d.len() {
        if !o.is_empty() && i + 1 < d.len() && d[i] < thr {
            let x = d[i] + d[i + 1];
            if let Some(p) = o.last_mut() {
                *p += x;
            }
            i += 2;
        } else {
            o.push(d[i]);
            i += 1;
        }
    }
    let mut d = o;
    if d.len() >= 2 && d[0] < thr {
        d.drain(..2);
    }
    d.push(last);
    let mut p = Vec::with_capacity(d.len() / 2);
    for c in d.chunks_exact(2) {
        p.push(super::slice::Pulse {
            pulse_us: c[0],
            gap_us: c[1],
        });
    }
    t.p = p;
}
