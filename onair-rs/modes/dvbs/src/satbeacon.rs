// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The "TV sat beacon decoder" mode: the narrow carrier of a geostationary satellite (a Ku or Ka band beacon through
//! an LNB), found anywhere in the capture and followed in frequency and level (C/N0, offset, drift), the other narrow
//! lines listed; a phase-modulated beacon is demodulated: the telemetry subcarrier is found, the BPSK chips recovered at
//! the measured chip rate, bi-phase or NRZ told apart, frames found by their IRIG 106 / CCSDS sync word and cut at the
//! length learned from the repetition. Frames whose checksum (last byte = sum of the others) holds are decoded.
//! Port of `core/src/satbeacon` (see the README for what is left out).

use crate::receiver::level_db;
use crate::signal::Noise;
use onair_core::{
    Complex32, Decode, Error, Generator, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use rustfft::{Fft, FftPlanner};
use std::collections::VecDeque;
use std::f64::consts::{PI, TAU};
use std::sync::Arc;

pub const SATBEACON: ModeId = ModeId("satbeacon");
pub const RATE: f64 = 2e6;
const LF_N: usize = 65536;
const LF_AVG: usize = 30;
const PM_N: usize = 8192;
const MAX_LINES: usize = 6;
const MAX_FRAME_BITS: usize = 65536;

/// The sync words looked for.
pub const SYNC_WORDS: [(&str, u32, u32); 4] = [
    ("FAF320 (IRIG 106)", 24, 0xFAF320),
    ("FE6B2840 (IRIG 106)", 32, 0xFE6B2840),
    ("EB90 (IRIG 106)", 16, 0xEB90),
    ("1ACFFC1D (CCSDS)", 32, 0x1ACFFC1D),
];

/// A narrow line of the spectrum.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Line {
    /// Offset from the centre.
    pub hz: f64,
    /// Amplitude of a tone of this level, dBFS.
    pub level_db: f64,
    pub cn0_dbhz: f64,
}

fn hann(n: usize) -> Vec<f32> {
    (0..n)
        .map(|i| (0.5 - 0.5 * (TAU * i as f64 / n as f64).cos()) as f32)
        .collect()
}

/// Averaged spectrum of the capture and the narrow lines in it.
struct LineFinder {
    fs: f64,
    fft: Arc<dyn Fft<f32>>,
    win: Vec<f32>,
    buf: Vec<Complex32>,
    psd: Vec<f64>,
    n_avg: usize,
    lines: Vec<Line>,
    n0: f64,
}

impl LineFinder {
    fn new(fs: f64) -> Self {
        LineFinder {
            fs,
            fft: FftPlanner::new().plan_fft_forward(LF_N),
            win: hann(LF_N),
            buf: Vec::with_capacity(LF_N),
            psd: vec![0.0; LF_N],
            n_avg: 0,
            lines: Vec::new(),
            n0: 0.0,
        }
    }

    /// True when a new list of lines is ready.
    fn push(&mut self, x: &[Complex32]) -> bool {
        let mut ready = false;
        for &v in x {
            self.buf.push(v);
            if self.buf.len() == LF_N {
                let mut b: Vec<Complex32> = self
                    .buf
                    .iter()
                    .zip(&self.win)
                    .map(|(v, w)| v * *w)
                    .collect();
                self.fft.process(&mut b);
                for (p, v) in self.psd.iter_mut().zip(&b) {
                    *p += v.norm_sqr() as f64;
                }
                self.buf.clear();
                self.n_avg += 1;
                // the first list early (a quarter of a second), then one a second
                if self.n_avg == LF_AVG || (self.lines.is_empty() && self.n_avg == 8) {
                    self.analyse();
                    self.psd.iter_mut().for_each(|p| *p = 0.0);
                    self.n_avg = 0;
                    ready = true;
                }
            }
        }
        ready
    }

    fn analyse(&mut self) {
        let n = LF_N;
        let p: Vec<f64> = self.psd.iter().map(|v| v / self.n_avg as f64).collect();
        let mut s = p.clone();
        s.sort_by(|a, b| a.total_cmp(b));
        let median = s[n / 2].max(1e-30);
        let sw: f64 = self.win.iter().map(|&w| w as f64).sum();
        let sw2: f64 = self.win.iter().map(|&w| (w * w) as f64).sum();
        // the mean of an averaged noise bin is close to its median for 30 averages
        self.n0 = median / (sw2 * self.fs);
        let bin = self.fs / n as f64;
        let mut cand: Vec<(f64, usize)> = Vec::new();
        for k in 2..n - 2 {
            let v = p[k];
            if v > median * 30.0 && v >= p[k - 1] && v > p[k + 1] && v >= p[k - 2] && v > p[k + 2] {
                cand.push((v, k));
            }
        }
        cand.sort_by(|a, b| b.0.total_cmp(&a.0));
        self.lines.clear();
        for (v, k) in cand {
            // parabolic interpolation on the log
            let (a, b, c) = (p[k - 1].max(1e-30).ln(), v.ln(), p[k + 1].max(1e-30).ln());
            let d = (a - c) / (2.0 * (a - 2.0 * b + c)).min(-1e-12);
            let d = if d.is_finite() {
                d.clamp(-0.5, 0.5)
            } else {
                0.0
            };
            let kk = k as f64 + d;
            let f = if kk >= n as f64 / 2.0 {
                kk - n as f64
            } else {
                kk
            } * bin;
            if self.lines.iter().any(|l| (l.hz - f).abs() < 2000.0) {
                continue;
            }
            // the peak with the Hann scalloping corrected
            let pk = (b - 0.25 * (a - c) * d).exp() * (1.0 / (PI * d).sinc_or_one()).powi(2);
            let amp2 = pk / (sw * sw);
            self.lines.push(Line {
                hz: f,
                level_db: 10.0 * amp2.max(1e-30).log10(),
                cn0_dbhz: 10.0 * (amp2 / self.n0).max(1e-30).log10(),
            });
            if self.lines.len() >= MAX_LINES {
                break;
            }
        }
    }
}

trait SincOrOne {
    fn sinc_or_one(self) -> f64;
}
impl SincOrOne for f64 {
    /// sin(x)/x of a Hann window's main lobe at x = pi d: (sin(pi d)/(pi d)) / (1 - d^2).
    fn sinc_or_one(self) -> f64 {
        let x = self;
        let d = x / PI;
        if d.abs() < 1e-6 {
            1.0
        } else {
            (x.sin() / x) / (1.0 - d * d)
        }
    }
}

fn lowpass(n: usize, fc: f64) -> Vec<f32> {
    let m = (n - 1) as f64 / 2.0;
    let mut h: Vec<f64> = (0..n)
        .map(|i| {
            let t = i as f64 - m;
            let s = if t == 0.0 {
                2.0 * fc
            } else {
                (TAU * fc * t).sin() / (PI * t)
            };
            s * (0.54 - 0.46 * (TAU * i as f64 / (n - 1) as f64).cos())
        })
        .collect();
    let sum: f64 = h.iter().sum();
    h.iter_mut().for_each(|v| *v /= sum);
    h.into_iter().map(|v| v as f32).collect()
}

/// The strongest bin of a power spectrum between two frequencies (Hz), with its power over the median.
fn peak_between(p: &[f64], fs: f64, lo: f64, hi: f64) -> Option<(f64, f64)> {
    let n = p.len();
    let bin = fs / n as f64;
    let (a, b) = ((lo / bin) as usize, ((hi / bin) as usize).min(n / 2 - 2));
    if a + 2 >= b {
        return None;
    }
    let mut s: Vec<f64> = p[a..b].to_vec();
    s.sort_by(|x, y| x.total_cmp(y));
    let med = s[s.len() / 2].max(1e-30);
    let k = (a..b).max_by(|&i, &j| p[i].total_cmp(&p[j]))?;
    let (l, c, r) = (p[k - 1], p[k], p[k + 1]);
    let d = 0.5 * (l - r) / (l - 2.0 * c + r).min(-1e-30);
    let d = if d.is_finite() {
        d.clamp(-0.5, 0.5)
    } else {
        0.0
    };
    Some(((k as f64 + d) * bin, c / med))
}

/// One frame cut from the bits.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BeaconFrame {
    pub bytes: Vec<u8>,
    /// The last byte is the sum of the others.
    pub checksum_ok: bool,
    pub sync: &'static str,
}

/// Bits in, frames out: sync words, the frame length from the repetition, the frames.
#[derive(Default)]
struct Framer {
    bits: VecDeque<u8>,
    base: u64,
    reg: u64,
    syncs: VecDeque<(u64, usize, bool)>,
    frame_bits: usize,
    sync_idx: Option<usize>,
    inverted: bool,
    next_start: Option<u64>,
    frames: Vec<BeaconFrame>,
}

impl Framer {
    fn push(&mut self, b: u8) {
        let pos = self.base + self.bits.len() as u64;
        self.bits.push_back(b);
        self.reg = (self.reg << 1) | b as u64;
        for (i, &(_, n, w)) in SYNC_WORDS.iter().enumerate() {
            let mask = (1u64 << n) - 1;
            let v = (self.reg & mask) as u32;
            let tol = if n >= 24 { 1 } else { 0 };
            for inv in [false, true] {
                let x = if inv { !v & mask as u32 } else { v };
                if (x ^ w).count_ones() <= tol && pos + 1 >= n as u64 {
                    let start = pos + 1 - n as u64;
                    if self.syncs.back().is_none_or(|s| s.0 != start) {
                        self.syncs.push_back((start, i, inv));
                        if self.syncs.len() > 32 {
                            self.syncs.pop_front();
                        }
                        // a sync word of the frames being cut, near where the next frame should start: follow it
                        match self.next_start {
                            Some(ns)
                                if self.sync_idx == Some(i)
                                    && inv == self.inverted
                                    && start.abs_diff(ns) <= 2 =>
                            {
                                self.next_start = Some(start);
                            }
                            _ => self.learn(),
                        }
                    }
                }
            }
        }
        // cut frames
        if let Some(s) = self.next_start {
            let l = self.frame_bits as u64;
            if l > 0 && pos + 1 >= s + l {
                if s >= self.base {
                    self.cut(s);
                }
                self.next_start = Some(s + l);
            }
        }
        while self.bits.len() > 2 * MAX_FRAME_BITS + 64 {
            self.bits.pop_front();
            self.base += 1;
        }
    }

    fn learn(&mut self) {
        // the frame length: the most common distance between sync words of the same kind
        let v: Vec<(u64, usize, bool)> = self.syncs.iter().copied().collect();
        let mut best: Option<(usize, usize, usize)> = None;
        for w in v.windows(2) {
            if w[0].1 != w[1].1 {
                continue;
            }
            let d = (w[1].0 - w[0].0) as usize;
            if !(64..=MAX_FRAME_BITS).contains(&d) || !d.is_multiple_of(8) {
                continue;
            }
            let n = v
                .windows(2)
                .filter(|x| x[0].1 == x[1].1 && (x[1].0 - x[0].0) as usize == d)
                .count();
            if best.is_none_or(|b| n > b.1) {
                best = Some((d, n, w[1].1));
            }
        }
        let Some((d, n, i)) = best else { return };
        // a long sync word is rarely matched by chance: one repetition is enough
        if n < 2 && SYNC_WORDS[i].1 < 24 {
            return;
        }
        let last = *self.syncs.back().unwrap_or(&(0, 0, false));
        if self.frame_bits != d || self.next_start.is_none() || self.sync_idx != Some(i) {
            self.frame_bits = d;
            self.sync_idx = Some(i);
            self.inverted = last.2;
            if last.1 == i {
                self.next_start = Some(last.0);
            }
        }
    }

    fn cut(&mut self, s: u64) {
        let l = self.frame_bits;
        let o = (s - self.base) as usize;
        if o + l > self.bits.len() {
            return;
        }
        let mut bytes = vec![0u8; l / 8];
        for (k, byte) in bytes.iter_mut().enumerate() {
            let mut v = 0u8;
            for j in 0..8 {
                v = (v << 1) | (self.bits[o + 8 * k + j] ^ self.inverted as u8);
            }
            *byte = v;
        }
        let n = bytes.len();
        let sum = bytes[..n - 1].iter().fold(0u8, |a, &b| a.wrapping_add(b));
        let sync = self.sync_idx.map_or("", |i| SYNC_WORDS[i].0);
        if self.frames.len() < 64 {
            self.frames.push(BeaconFrame {
                checksum_ok: sum == bytes[n - 1],
                bytes,
                sync,
            });
        }
    }
}

/// The receiver chain.
pub struct Beacon {
    fs: f64,
    lf: LineFinder,
    dec: usize,
    wrate: f64,
    taps: Vec<f32>,
    hist: Vec<Complex32>,
    phase_cnt: usize,
    // carrier
    pick_hz: Option<f64>,
    carrier: Option<f64>,
    nco: f64,
    nco_step: f64,
    pll_ph: f64,
    pll_w: f64,
    kp: f64,
    ki: f64,
    avg: Complex32,
    avg_abs: f32,
    nwork: u64,
    freq_hist: VecDeque<(f64, f64)>,
    pub lines: Vec<Line>,
    pub n0: f64,
    // PM and subcarrier
    pm_buf: Vec<f32>,
    pm_acc: Vec<f64>,
    pm_count: usize,
    pm_fft: Arc<dyn Fft<f32>>,
    pm_win: Vec<f32>,
    pub sub_hz: Option<f64>,
    sub_ph: f64,
    sub_w: f64,
    sub_taps: Vec<f32>,
    sub_hist: Vec<Complex32>,
    costas_ph: f64,
    costas_w: f64,
    // chip clock
    chip_buf: Vec<f32>,
    chip_buf2: Vec<f32>,
    chip_rate0: f64,
    lp_buf: VecDeque<f32>,
    lp_sum: f64,
    chip_acc2: Vec<f64>,
    diff_hist: VecDeque<f32>,
    chip_acc: Vec<f64>,
    chip_count: usize,
    pub chip_rate: Option<f64>,
    clk: f64,
    prev_s: f32,
    acc: f64,
    acc_n: u32,
    chips: VecDeque<f32>,
    chip_n: u64,
    pair_score: [f64; 2],
    pub biphase: Option<bool>,
    pair_phase: usize,
    framer: Framer,
    out: Vec<BeaconFrame>,
    pub frames_ok: u64,
    pub frames_bad: u64,
    pub counter_byte: Option<usize>,
    last_frame: Option<Vec<u8>>,
    ctr_votes: Vec<u32>,
}

impl Beacon {
    pub fn new(fs: f64) -> Self {
        let dec = ((fs / 200e3).floor() as usize).max(1);
        let wrate = fs / dec as f64;
        let wn = TAU * 15.0 / wrate;
        Beacon {
            fs,
            lf: LineFinder::new(fs),
            dec,
            wrate,
            taps: lowpass(dec * 8 + 1, 0.44 / dec as f64),
            hist: Vec::new(),
            phase_cnt: 0,
            pick_hz: None,
            carrier: None,
            nco: 0.0,
            nco_step: 0.0,
            pll_ph: 0.0,
            pll_w: 0.0,
            kp: 2.0 * 0.707 * wn,
            ki: wn * wn,
            avg: Complex32::new(0.0, 0.0),
            avg_abs: 0.0,
            nwork: 0,
            freq_hist: VecDeque::new(),
            lines: Vec::new(),
            n0: 0.0,
            pm_buf: Vec::new(),
            pm_acc: vec![0.0; PM_N],
            pm_count: 0,
            pm_fft: FftPlanner::new().plan_fft_forward(PM_N),
            pm_win: hann(PM_N),
            sub_hz: None,
            sub_ph: 0.0,
            sub_w: 0.0,
            sub_taps: Vec::new(),
            sub_hist: Vec::new(),
            costas_ph: 0.0,
            costas_w: 0.0,
            chip_buf: Vec::new(),
            chip_buf2: Vec::new(),
            chip_rate0: 0.0,
            lp_buf: VecDeque::new(),
            lp_sum: 0.0,
            chip_acc2: vec![0.0; PM_N],
            diff_hist: VecDeque::new(),
            chip_acc: vec![0.0; PM_N],
            chip_count: 0,
            chip_rate: None,
            clk: 0.0,
            prev_s: 0.0,
            acc: 0.0,
            acc_n: 0,
            chips: VecDeque::new(),
            chip_n: 0,
            pair_score: [0.0; 2],
            biphase: None,
            pair_phase: 0,
            framer: Framer::default(),
            out: Vec::new(),
            frames_ok: 0,
            frames_bad: 0,
            counter_byte: None,
            last_frame: None,
            ctr_votes: Vec::new(),
        }
    }

    /// Follow the line nearest this offset (`None`: the strongest).
    pub fn pick(&mut self, hz: Option<f64>) {
        self.pick_hz = hz;
        self.carrier = None;
    }

    /// The carrier offset now (Hz from the centre).
    pub fn carrier_hz(&self) -> Option<f64> {
        self.carrier.map(|c| c + self.pll_w * self.wrate / TAU)
    }

    pub fn locked(&self) -> bool {
        self.carrier.is_some()
            && self.nwork > (self.wrate * 0.2) as u64
            && self.avg.norm() > 0.4 * self.avg_abs
    }

    /// Residual carrier level, dBFS.
    pub fn level_db(&self) -> f64 {
        20.0 * (self.avg.norm() as f64).max(1e-9).log10()
    }

    /// C/N0 of the carrier (dB-Hz) from the line list.
    pub fn cn0(&self) -> Option<f64> {
        let c = self.carrier_hz()?;
        self.lines
            .iter()
            .find(|l| (l.hz - c).abs() < 500.0)
            .map(|l| l.cn0_dbhz)
    }

    /// Drift, Hz per minute, from a line fitted to the carrier frequency over the last two minutes.
    pub fn drift_hz_min(&self) -> Option<f64> {
        let h = &self.freq_hist;
        if h.len() < 8 || h.back()?.0 - h.front()?.0 < 2.0 {
            return None;
        }
        let n = h.len() as f64;
        let (mt, mf) = (
            h.iter().map(|x| x.0).sum::<f64>() / n,
            h.iter().map(|x| x.1).sum::<f64>() / n,
        );
        let (mut sxy, mut sxx) = (0.0, 0.0);
        for &(t, f) in h {
            sxy += (t - mt) * (f - mf);
            sxx += (t - mt) * (t - mt);
        }
        (sxx > 0.0).then(|| 60.0 * sxy / sxx)
    }

    /// Frames cut since the last call.
    pub fn take_frames(&mut self) -> Vec<BeaconFrame> {
        std::mem::take(&mut self.out)
    }

    pub fn frame_bits(&self) -> usize {
        self.framer.frame_bits
    }

    fn start_carrier(&mut self, hz: f64) {
        self.carrier = Some(hz);
        self.nco_step = -TAU * hz / self.fs;
        self.pll_ph = 0.0;
        self.pll_w = 0.0;
        self.avg = Complex32::new(0.0, 0.0);
        self.avg_abs = 0.0;
        self.nwork = 0;
        self.freq_hist.clear();
        self.sub_hz = None;
        self.chip_rate = None;
        self.biphase = None;
        self.framer = Framer::default();
        self.pm_buf.clear();
        self.pm_count = 0;
        self.pm_acc.iter_mut().for_each(|v| *v = 0.0);
    }

    pub fn process(&mut self, x: &[Complex32]) {
        if self.lf.push(x) {
            self.lines = self.lf.lines.clone();
            self.n0 = self.lf.n0;
            let want = match self.pick_hz {
                Some(p) => self
                    .lines
                    .iter()
                    .min_by(|a, b| (a.hz - p).abs().total_cmp(&(b.hz - p).abs()))
                    .map(|l| l.hz),
                None => self.lines.first().map(|l| l.hz),
            };
            if let Some(w) = want {
                let far = self.carrier_hz().is_none_or(|c| (c - w).abs() > 300.0);
                if far && (self.carrier.is_none() || !self.locked()) {
                    self.start_carrier(w);
                }
            }
        }
        if self.carrier.is_none() {
            return;
        }
        let n = self.taps.len();
        for &v in x {
            let r = Complex32::new(self.nco.cos() as f32, self.nco.sin() as f32);
            self.nco = (self.nco + self.nco_step) % TAU;
            self.hist.push(v * r);
            self.phase_cnt += 1;
            if self.phase_cnt == self.dec {
                self.phase_cnt = 0;
                if self.hist.len() >= n {
                    let s = &self.hist[self.hist.len() - n..];
                    let mut y = Complex32::new(0.0, 0.0);
                    for (a, &h) in s.iter().zip(&self.taps) {
                        y += a * h;
                    }
                    self.work(y);
                }
                if self.hist.len() > 4 * n {
                    let d = self.hist.len() - n;
                    self.hist.drain(..d);
                }
            }
        }
    }

    fn work(&mut self, y: Complex32) {
        self.nwork += 1;
        let z = y * Complex32::from_polar(1.0, -self.pll_ph as f32);
        let e = z.im.atan2(z.re) as f64;
        self.pll_w = (self.pll_w + self.ki * e).clamp(-0.05, 0.05);
        self.pll_ph = (self.pll_ph + self.pll_w + self.kp * e) % TAU;
        let a = 1.0 / (0.05 * self.wrate) as f32;
        self.avg += (z - self.avg) * a;
        self.avg_abs += (z.norm() - self.avg_abs) * a;
        let t = self.nwork as f64 / self.wrate;
        if self.nwork.is_multiple_of((self.wrate as u64 / 4).max(1))
            && self.locked()
            && let Some(c) = self.carrier_hz()
        {
            self.freq_hist.push_back((t, c));
            while self.freq_hist.front().is_some_and(|f| t - f.0 > 120.0) {
                self.freq_hist.pop_front();
            }
        }
        if !self.locked() {
            return;
        }
        let p = e as f32;
        match self.sub_hz {
            None => self.find_sub(p),
            Some(_) => self.feed_sub(p),
        }
    }

    /// The subcarrier from the spectrum of the squared PM signal (BPSK squared is a line at twice the subcarrier).
    fn find_sub(&mut self, p: f32) {
        self.pm_buf.push(p * p);
        if self.pm_buf.len() < PM_N {
            return;
        }
        let m = self.pm_buf.iter().sum::<f32>() / PM_N as f32;
        let mut b: Vec<Complex32> = self
            .pm_buf
            .iter()
            .zip(&self.pm_win)
            .map(|(v, w)| Complex32::new((v - m) * w, 0.0))
            .collect();
        self.pm_buf.clear();
        self.pm_fft.process(&mut b);
        for (a, v) in self.pm_acc.iter_mut().zip(&b) {
            *a += v.norm_sqr() as f64;
        }
        self.pm_count += 1;
        if self.pm_count < 6 {
            return;
        }
        if let Some((f2, snr)) =
            peak_between(&self.pm_acc, self.wrate, 10e3, 0.98 * self.wrate / 2.0)
            && snr > 30.0
        {
            let f = f2 / 2.0;
            self.sub_hz = Some(f);
            self.sub_w = TAU * f / self.wrate;
            self.sub_taps = lowpass(63, (0.45 * f / self.wrate).min(0.2));
            self.costas_ph = 0.0;
            self.costas_w = 0.0;
            self.chip_buf.clear();
            self.chip_buf2.clear();
            self.diff_hist.clear();
            self.lp_buf.clear();
            self.lp_sum = 0.0;
            self.chip_count = 0;
            self.chip_acc.iter_mut().for_each(|v| *v = 0.0);
            self.chip_acc2.iter_mut().for_each(|v| *v = 0.0);
        }
        self.pm_count = 0;
        self.pm_acc.iter_mut().for_each(|v| *v = 0.0);
    }

    fn feed_sub(&mut self, p: f32) {
        self.sub_ph = (self.sub_ph + self.sub_w) % TAU;
        self.sub_hist.push(Complex32::from_polar(
            p,
            -(self.sub_ph + self.costas_ph) as f32,
        ));
        let n = self.sub_taps.len();
        if self.sub_hist.len() < n {
            return;
        }
        let s = &self.sub_hist[self.sub_hist.len() - n..];
        let mut z = Complex32::new(0.0, 0.0);
        for (a, &h) in s.iter().zip(&self.sub_taps) {
            z += a * h;
        }
        if self.sub_hist.len() > 8 * n {
            let d = self.sub_hist.len() - n;
            self.sub_hist.drain(..d);
        }
        // Costas loop, 30 Hz
        let wn = TAU * 30.0 / self.wrate;
        let e = (z.re * z.im / (z.norm_sqr() + 1e-12)) as f64;
        self.costas_w = (self.costas_w + wn * wn * e).clamp(-0.01, 0.01);
        self.costas_ph = (self.costas_ph + self.costas_w + 2.0 * 0.707 * wn * e) % TAU;
        let s = z.re;
        match self.chip_rate {
            None => self.find_clock(s),
            Some(_) => self.clock(s),
        }
    }

    /// The chip rate: a line in the spectrum of the squared differences (the transitions).
    fn find_clock(&mut self, s: f32) {
        // smoothed differentiators over 4 and 16 samples (fast and slow chips): the mean of the last samples against
        // the ones before
        self.diff_hist.push_back(s);
        if self.diff_hist.len() > 32 {
            self.diff_hist.pop_front();
        }
        self.prev_s = s;
        if self.diff_hist.len() < 32 {
            return;
        }
        let h = &self.diff_hist;
        let span = |k: usize, a: usize| -> f32 { h.iter().skip(32 - a - k).take(k).sum::<f32>() };
        let d4 = span(4, 0) - span(4, 4);
        let d16 = (span(16, 0) - span(16, 16)) * 0.25;
        self.chip_buf.push(d4 * d4);
        self.chip_buf2.push(d16 * d16);
        if self.chip_buf.len() < PM_N {
            return;
        }
        for (buf, acc) in [
            (&mut self.chip_buf, &mut self.chip_acc),
            (&mut self.chip_buf2, &mut self.chip_acc2),
        ] {
            let m = buf.iter().sum::<f32>() / PM_N as f32;
            let mut b: Vec<Complex32> = buf
                .iter()
                .zip(&self.pm_win)
                .map(|(v, w)| Complex32::new((v - m) * w, 0.0))
                .collect();
            buf.clear();
            self.pm_fft.process(&mut b);
            for (a, v) in acc.iter_mut().zip(&b) {
                *a += v.norm_sqr() as f64;
            }
        }
        self.chip_count += 1;
        if self.chip_count < 8 {
            return;
        }
        let hi = self.sub_hz.unwrap_or(1e4) * 0.9;
        let a = peak_between(&self.chip_acc, self.wrate, 200.0, hi);
        let b = peak_between(&self.chip_acc2, self.wrate, 200.0, hi.min(6000.0));
        let best = match (a, b) {
            (Some(x), Some(y)) => Some(if y.1 > x.1 { y } else { x }),
            (x, y) => x.or(y),
        };
        if let Some((f, snr)) = best
            && snr > 15.0
        {
            self.chip_rate = Some(f);
            self.chip_rate0 = f;
            self.clk = 0.0;
            self.acc = 0.0;
            self.acc_n = 0;
        }
        self.lp_buf.clear();
        self.lp_sum = 0.0;
        self.chip_count = 0;
        self.chip_acc.iter_mut().for_each(|v| *v = 0.0);
        self.chip_acc2.iter_mut().for_each(|v| *v = 0.0);
    }

    /// Chip timing from the zero crossings; a chip is the mean of its middle half.
    fn clock(&mut self, s: f32) {
        let Some(rc) = self.chip_rate else { return };
        let step = rc / self.wrate;
        // a moving mean over a quarter chip keeps the noise from adding crossings
        let len = ((0.25 / step) as usize).clamp(1, 256);
        self.lp_buf.push_back(s);
        self.lp_sum += s as f64;
        while self.lp_buf.len() > len {
            self.lp_sum -= self.lp_buf.pop_front().unwrap_or(0.0) as f64;
        }
        let s = (self.lp_sum / self.lp_buf.len() as f64) as f32;
        let prev = self.prev_s;
        self.prev_s = s;
        if (prev < 0.0) != (s < 0.0) {
            // the crossing should fall on a chip boundary (clk = 0)
            let fr = (prev / (prev - s)).clamp(0.0, 1.0) as f64;
            let at = self.clk - step * (1.0 - fr);
            let err = if at > 0.5 { at - 1.0 } else { at };
            self.clk -= 0.08 * err;
            // the found rate is good to a bin; the loop may only pull it a little from there
            let r0 = self.chip_rate0;
            self.chip_rate = Some((rc * (1.0 - 0.0002 * err)).clamp(r0 * 0.995, r0 * 1.005));
        }
        if self.clk > 0.25 && self.clk < 0.75 {
            self.acc += s as f64;
            self.acc_n += 1;
        }
        self.clk += step;
        if self.clk >= 1.0 {
            self.clk -= 1.0;
            let v = if self.acc_n > 0 {
                self.acc / self.acc_n as f64
            } else {
                0.0
            } as f32;
            self.acc = 0.0;
            self.acc_n = 0;
            self.chip(v);
        }
    }

    fn chip(&mut self, v: f32) {
        self.chips.push_back(v);
        self.chip_n += 1;
        if self.chips.len() > 4096 {
            self.chips.pop_front();
        }
        // bi-phase: pairs of opposite chips at one alignment
        if self.chips.len() >= 2 {
            let a = self.chips[self.chips.len() - 2];
            let opp = ((a > 0.0) != (v > 0.0)) as u8 as f64;
            let k = (self.chip_n % 2) as usize;
            self.pair_score[k] += (opp - self.pair_score[k]) * 0.01;
        }
        if self.chip_n > 400 {
            let (b, alt) = (
                self.pair_score[0].max(self.pair_score[1]),
                self.pair_score[0].min(self.pair_score[1]),
            );
            let bi = b > 0.9 && alt < 0.8;
            if self.biphase != Some(bi) {
                self.biphase = Some(bi);
                self.framer = Framer::default();
            }
            self.pair_phase = if self.pair_score[0] >= self.pair_score[1] {
                0
            } else {
                1
            };
        }
        match self.biphase {
            Some(true) => {
                // the pair ends at a chip of parity pair_phase; bi-phase-L: 1 = high then low
                if (self.chip_n % 2) as usize == self.pair_phase && self.chips.len() >= 2 {
                    let a = self.chips[self.chips.len() - 2];
                    self.framer.push((a - v > 0.0) as u8);
                }
            }
            Some(false) => self.framer.push((v > 0.0) as u8),
            None => {}
        }
        for f in std::mem::take(&mut self.framer.frames) {
            self.frame_done(&f);
            if self.out.len() < 64 {
                self.out.push(f);
            }
        }
    }

    fn frame_done(&mut self, f: &BeaconFrame) {
        if f.checksum_ok {
            self.frames_ok += 1;
        } else {
            self.frames_bad += 1;
        }
        // the counter: a byte that goes up by one from frame to frame
        if let Some(p) = &self.last_frame
            && p.len() == f.bytes.len()
        {
            self.ctr_votes.resize(f.bytes.len(), 0);
            for (i, (a, b)) in p.iter().zip(&f.bytes).enumerate() {
                if b.wrapping_sub(*a) == 1 || (*b == 0 && *a > 0) {
                    self.ctr_votes[i] += 1;
                } else {
                    self.ctr_votes[i] = 0;
                }
            }
            self.counter_byte = self
                .ctr_votes
                .iter()
                .enumerate()
                .filter(|(_, v)| **v >= 3)
                .map(|(i, _)| i)
                .next();
        }
        self.last_frame = Some(f.bytes.clone());
    }
}

// ------------------------------------------------------------------ the engine mode
pub struct SatBeaconReceiver {
    b: Beacon,
    level: f32,
    centre: Hz,
    announced: Option<f64>,
    decodes: u64,
    since_table: f64,
    carrier_khz: f64,
    recent: VecDeque<BeaconFrame>,
}

impl Default for SatBeaconReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl SatBeaconReceiver {
    pub fn new() -> Self {
        SatBeaconReceiver {
            b: Beacon::new(RATE),
            level: -120.0,
            centre: 0.0,
            announced: None,
            decodes: 0,
            since_table: 0.0,
            carrier_khz: 0.0,
            recent: VecDeque::new(),
        }
    }

    pub fn beacon(&self) -> &Beacon {
        &self.b
    }

    fn tables(&self) -> Vec<TableOut> {
        let b = &self.b;
        let c = b.carrier_hz();
        let lines = TableOut {
            key: "lines".into(),
            title: "Narrow lines".into(),
            columns: ["Offset", "RF", "Level", "C/N0", "From the carrier"]
                .iter()
                .map(|s| s.to_string())
                .collect(),
            rows: b
                .lines
                .iter()
                .map(|l| {
                    vec![
                        format!("{:+.3} kHz", l.hz / 1e3),
                        if self.centre > 0.0 {
                            format!("{:.6} MHz", (self.centre + l.hz) / 1e6)
                        } else {
                            String::new()
                        },
                        format!("{:.1} dBFS", l.level_db),
                        format!("{:.1} dB-Hz", l.cn0_dbhz),
                        c.map_or(String::new(), |c| format!("{:+.3} kHz", (l.hz - c) / 1e3)),
                    ]
                })
                .collect(),
        };
        let mut rows = vec![vec![
            "Carrier".into(),
            c.map_or("searching".into(), |c| format!("{:+.1} Hz", c)),
        ]];
        if let Some(v) = b.cn0() {
            rows.push(vec!["C/N0".into(), format!("{v:.1} dB-Hz")]);
        }
        if let Some(d) = b.drift_hz_min() {
            rows.push(vec!["Drift".into(), format!("{d:+.1} Hz/min")]);
        }
        rows.push(vec![
            "Carrier loop".into(),
            if b.locked() {
                "locked".into()
            } else {
                "not locked".into()
            },
        ]);
        if let Some(s) = b.sub_hz {
            rows.push(vec!["Subcarrier".into(), format!("{:.1} kHz", s / 1e3)]);
        }
        if let Some(r) = b.chip_rate {
            let bi = b.biphase == Some(true);
            rows.push(vec![
                "Data".into(),
                format!(
                    "{:.1} bit/s, {}",
                    if bi { r / 2.0 } else { r },
                    if bi { "bi-phase" } else { "NRZ" }
                ),
            ]);
        }
        if b.frame_bits() > 0 {
            rows.push(vec![
                "Frames".into(),
                format!(
                    "{} bits, {} checksum ok, {} not",
                    b.frame_bits(),
                    b.frames_ok,
                    b.frames_bad
                ),
            ]);
        }
        if let Some(k) = b.counter_byte {
            rows.push(vec!["Counter".into(), format!("byte {k}")]);
        }
        let beacon = TableOut {
            key: "beacon".into(),
            title: "Beacon".into(),
            columns: vec!["".into(), "".into()],
            rows,
        };
        let frames = TableOut {
            key: "frames".into(),
            title: "Telemetry frames".into(),
            columns: vec!["Check".into(), "Bytes".into()],
            rows: self
                .recent
                .iter()
                .map(|f| {
                    vec![
                        if f.checksum_ok {
                            "ok".into()
                        } else {
                            "bad".into()
                        },
                        hex(&f.bytes),
                    ]
                })
                .collect(),
        };
        vec![lines, beacon, frames]
    }
}

fn hex(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02X}")).collect()
}

impl Receiver for SatBeaconReceiver {
    fn mode(&self) -> ModeId {
        SATBEACON
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let db = level_db(iq);
        self.level = if self.level <= -119.0 {
            db
        } else {
            self.level + 0.1 * (db - self.level)
        };
        let clean: Vec<Complex32> = iq
            .iter()
            .map(|v| {
                if v.re.is_finite() && v.im.is_finite() && v.norm_sqr() < 1e12 {
                    *v
                } else {
                    Complex32::new(0.0, 0.0)
                }
            })
            .collect();
        self.b.process(&clean);
        if self.b.locked()
            && let (Some(c), Some(cn0)) = (self.b.carrier_hz(), self.b.cn0())
            && self.announced.is_none_or(|a| (a - c).abs() > 1000.0)
        {
            self.announced = Some(c);
            self.decodes += 1;
            let mut d = Decode::new(
                SATBEACON,
                format!("Beacon carrier at {:+.3} kHz, C/N0 {cn0:.1} dB-Hz", c / 1e3),
            )
            .field("offset_hz", format!("{c:.1}"))
            .field("cn0_dbhz", format!("{cn0:.1}"));
            if self.centre > 0.0 {
                d = d.field("rf_hz", format!("{:.0}", self.centre + c));
            }
            out.decodes.push(d);
        }
        for f in self.b.take_frames() {
            if f.checksum_ok {
                self.decodes += 1;
                let ctr = self.b.counter_byte.and_then(|k| f.bytes.get(k).copied());
                let head = match ctr {
                    Some(c) => format!("Frame {c}"),
                    None => "Frame".to_string(),
                };
                let mut d = Decode::new(
                    SATBEACON,
                    format!(
                        "{head}: {}... ({} bytes, checksum ok)",
                        hex(&f.bytes[..f.bytes.len().min(16)]),
                        f.bytes.len()
                    ),
                )
                .field("sync", f.sync)
                .field("bytes", hex(&f.bytes));
                if let Some(c) = ctr {
                    d = d.field("counter", c);
                }
                out.decodes.push(d);
            }
            self.recent.push_back(f);
            if self.recent.len() > 48 {
                self.recent.pop_front();
            }
        }
        self.since_table += iq.len() as f64 / RATE;
        if self.since_table >= 1.0 {
            self.since_table = 0.0;
            out.tables.extend(self.tables());
        }
    }

    fn status(&self) -> RxStatus {
        let b = &self.b;
        let text = match (b.carrier_hz(), b.locked()) {
            (Some(c), true) => {
                let mut t = format!("carrier {:+.3} kHz", c / 1e3);
                if let Some(v) = b.cn0() {
                    t += &format!(", C/N0 {v:.1} dB-Hz");
                }
                if let Some(d) = b.drift_hz_min() {
                    t += &format!(", drift {d:+.1} Hz/min");
                }
                if b.frame_bits() > 0 {
                    t += &format!(", frames {} ok", b.frames_ok);
                }
                t
            }
            _ => "looking for a carrier".into(),
        };
        RxStatus {
            locked: b.locked(),
            level_db: self.level,
            snr_db: b.cn0().map(|v| (v - 30.0) as f32),
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        let pick = self.b.pick_hz;
        self.b = Beacon::new(RATE);
        self.b.pick(pick);
        self.announced = None;
        self.recent.clear();
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::float(
            "carrier",
            "Carrier offset, kHz (0: the strongest line)",
            self.carrier_khz,
            -1000.0,
            1000.0,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if key != "carrier" {
            return Err(Error::Unsupported(format!("no setting \"{key}\"")));
        }
        let v: f64 = value
            .trim()
            .parse()
            .map_err(|_| Error::Format(value.into()))?;
        if !v.is_finite() || v.abs() > 1000.0 {
            return Err(Error::Format(value.into()));
        }
        self.carrier_khz = v;
        self.b.pick((v != 0.0).then_some(v * 1e3));
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        self.centre = center + offset;
    }
}

// ------------------------------------------------------------------ test signal
/// Settings of the test signal (the C++ defaults).
#[derive(Clone, Copy, Debug)]
pub struct BeaconGenConfig {
    pub rate: f64,
    /// Carrier over the noise in 1 kHz, dB (>= 99: no noise).
    pub snr_db: f64,
    pub carrier_hz: f64,
    pub drift_hz_per_sec: f64,
    pub amp: f64,
    pub telemetry: bool,
    pub reference: bool,
    pub ref_offset_hz: f64,
    pub ref_db: f64,
    pub subcarrier_hz: f64,
    pub bit_rate: f64,
    pub biphase: bool,
    pub clock_ppm: f64,
    pub pm_index: f64,
    pub seed: u32,
}

impl Default for BeaconGenConfig {
    fn default() -> Self {
        BeaconGenConfig {
            rate: RATE,
            snr_db: 30.0,
            carrier_hz: 236_100.0,
            drift_hz_per_sec: -0.4,
            amp: 0.25,
            telemetry: true,
            reference: true,
            ref_offset_hz: 545_642.0,
            ref_db: -8.0,
            subcarrier_hz: 48_000.0,
            bit_rate: 4800.0,
            biphase: true,
            clock_ppm: 7.0,
            pm_index: 1.2,
            seed: 1,
        }
    }
}

fn mix64(mut x: u64) -> u64 {
    x = x.wrapping_add(0x9E3779B97F4A7C15);
    x = (x ^ (x >> 30)).wrapping_mul(0xBF58476D1CE4E5B9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94D049BB133111EB);
    x ^ (x >> 31)
}

pub const GEN_FRAME_BYTES: usize = 256;

/// Frame `n` of the test signal: FAF320, FE, a counter 0..31, fixed words, idle fill, commutated and changing words, a
/// clock (byte 15), a copy of the counter (byte 122) and the sum of the others in the last byte.
pub fn frame_bytes(seed: u32, n: u32) -> Vec<u8> {
    let mut b = vec![0u8; GEN_FRAME_BYTES];
    b[..4].copy_from_slice(&[0xFA, 0xF3, 0x20, 0xFE]);
    b[4] = (n % 32) as u8;
    b[7] = 0x1E;
    b[8] = 0xA3;
    b[9] = 0x2B;
    for i in 10..GEN_FRAME_BYTES - 1 {
        let col = mix64(((seed as u64) << 32) ^ i as u64);
        let val = mix64(((seed as u64) << 48) ^ ((n as u64) << 12) ^ i as u64);
        let pv = mix64(((seed as u64) << 48) ^ (((n % 32) as u64) << 12) ^ i as u64 ^ 0x5555);
        b[i] = match col & 15 {
            0..=5 => [0x00, 0x00, 0xFF, 0x60][((col >> 8) & 3) as usize],
            6..=7 => 0xFB,
            8..=11 => pv as u8,
            _ => val as u8,
        };
    }
    b[15] = (17 + n as u64 * 128 / 300) as u8;
    b[122] = (n % 32) as u8;
    let s = b[..GEN_FRAME_BYTES - 1]
        .iter()
        .fold(0u8, |a, &x| a.wrapping_add(x));
    b[GEN_FRAME_BYTES - 1] = s;
    b
}

pub struct BeaconGen {
    c: BeaconGenConfig,
    noise: Noise,
    sigma2: f32,
    ph1: f64,
    ph2: f64,
    phs: f64,
    n: i64,
    frame_no: u32,
    frame: Vec<u8>,
}

impl BeaconGen {
    pub fn new(c: BeaconGenConfig) -> Self {
        let sigma2 = if c.snr_db < 99.0 {
            (c.amp * c.amp * c.rate / (1000.0 * 10f64.powf(c.snr_db / 10.0))) as f32
        } else {
            0.0
        };
        BeaconGen {
            c,
            noise: Noise::new(c.seed as u64 + 77),
            sigma2,
            ph1: 0.0,
            ph2: 0.0,
            phs: 0.0,
            n: 0,
            frame_no: u32::MAX,
            frame: Vec::new(),
        }
    }

    fn bit_at(&mut self, k: i64) -> i32 {
        let k = k.max(0);
        let per = (GEN_FRAME_BYTES * 8) as i64;
        let f = (k / per) as u32;
        if f != self.frame_no {
            self.frame_no = f;
            self.frame = frame_bytes(self.c.seed, f);
        }
        let j = (k % per) as usize;
        ((self.frame[j >> 3] >> (7 - (j & 7))) & 1) as i32
    }

    fn chip_at(&mut self, k: i64) -> f64 {
        if !self.c.biphase {
            return if self.bit_at(k) == 1 { 1.0 } else { -1.0 };
        }
        let b = self.bit_at(k >> 1) == 1;
        let first = k & 1 == 0;
        if b == first { 1.0 } else { -1.0 }
    }

    fn data(&mut self, t: f64) -> f64 {
        let rc = self.c.bit_rate
            * if self.c.biphase { 2.0 } else { 1.0 }
            * (1.0 + self.c.clock_ppm * 1e-6);
        let u = t * rc;
        let k = u.floor() as i64;
        let fr = u - k as f64;
        let w = |x: f64| 0.5 - 0.5 * (PI * x).cos();
        let cur = self.chip_at(k);
        if fr < 0.1 {
            let prev = self.chip_at(k - 1);
            prev + (cur - prev) * w((fr + 0.1) / 0.2)
        } else if fr > 0.9 {
            let next = self.chip_at(k + 1);
            cur + (next - cur) * w((fr - 0.9) / 0.2)
        } else {
            cur
        }
    }
}

impl Generator for BeaconGen {
    fn mode(&self) -> ModeId {
        SATBEACON
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let r = self.c.rate;
        let a2 = self.c.amp * 10f64.powf(self.c.ref_db / 20.0);
        for o in out.iter_mut() {
            let t = self.n as f64 / r;
            self.n += 1;
            let fc = self.c.carrier_hz + self.c.drift_hz_per_sec * t;
            self.ph1 = (self.ph1 + TAU * fc / r) % TAU;
            let mut pm = 0.0;
            if self.c.telemetry {
                self.phs = (self.phs + TAU * self.c.subcarrier_hz / r) % TAU;
                pm = self.c.pm_index * self.data(t) * self.phs.sin();
            }
            let (mut re, mut im) = (
                self.c.amp * (self.ph1 + pm).cos(),
                self.c.amp * (self.ph1 + pm).sin(),
            );
            if self.c.reference {
                self.ph2 = (self.ph2 + TAU * (fc + self.c.ref_offset_hz) / r) % TAU;
                re += a2 * self.ph2.cos();
                im += a2 * self.ph2.sin();
            }
            let mut v = Complex32::new(re as f32, im as f32);
            if self.sigma2 > 0.0 {
                v += self.noise.complex(self.sigma2);
            }
            *o = v;
        }
    }
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(BeaconGen::new(BeaconGenConfig::default()))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(c: BeaconGenConfig, secs: f64) -> (SatBeaconReceiver, Vec<String>, Vec<Vec<u8>>) {
        let mut g = BeaconGen::new(c);
        let mut rx = SatBeaconReceiver::new();
        rx.set_tuning(11_705.25e6, 0.0);
        let mut out = RxOutput::default();
        let mut x = vec![Complex32::new(0.0, 0.0); 50_000];
        let mut dec = Vec::new();
        let mut frames = Vec::new();
        for _ in 0..(secs * RATE / x.len() as f64) as usize {
            g.generate(&mut x);
            out.clear();
            rx.process(&x, &mut out);
            for d in out.decodes.drain(..) {
                if let Some(b) = d.fields.iter().find(|f| f.0 == "bytes") {
                    frames.push(
                        (0..b.1.len() / 2)
                            .map(|i| u8::from_str_radix(&b.1[2 * i..2 * i + 2], 16).unwrap())
                            .collect(),
                    );
                }
                dec.push(d.summary);
            }
        }
        (rx, dec, frames)
    }

    /// Default test signal (C/N0 60 dB-Hz, carrier +236.1 kHz drifting -24 Hz/min, reference carrier, bi-phase
    /// telemetry at 4800 bit/s on 48 kHz, +7 ppm data clock): carrier, C/N0, drift and bit-exact frames.
    #[test]
    fn beacon_default_signal() {
        let (rx, dec, frames) = run(BeaconGenConfig::default(), 5.0);
        let b = rx.beacon();
        eprintln!(
            "{} sub {:?} chip {:?} pairs {:?}",
            rx.status().text,
            b.sub_hz,
            b.chip_rate,
            b.pair_score
        );
        assert!(
            dec.iter()
                .any(|d| d.starts_with("Frame ") && d.contains("checksum ok")),
            "{dec:?}"
        );
        let c = b.carrier_hz().unwrap();
        assert!((c - (236_100.0 - 0.4 * 5.0)).abs() < 20.0, "{c}");
        let cn0 = b.cn0().unwrap();
        assert!((cn0 - 60.0 + 3.4).abs() < 2.5, "{cn0}");
        assert!(b.lines.len() >= 2 && b.lines.iter().any(|l| (l.hz - c - 545_642.0).abs() < 100.0));
        assert_eq!(b.biphase, Some(true));
        assert!(frames.len() >= 4, "{}", frames.len());
        for f in &frames {
            assert!((0..20).any(|n| frame_bytes(1, n) == *f), "{f:02X?}");
        }
        assert_eq!(b.counter_byte, Some(4));
    }

    /// NRZ data at C/N0 52 dB-Hz, a -150 kHz carrier, no reference: still bit-exact frames.
    #[test]
    fn beacon_nrz_weaker() {
        let c = BeaconGenConfig {
            snr_db: 22.0,
            carrier_hz: -150_000.0,
            reference: false,
            biphase: false,
            bit_rate: 2400.0,
            clock_ppm: -40.0,
            seed: 3,
            ..Default::default()
        };
        let (rx, _, frames) = run(c, 8.0);
        let b = rx.beacon();
        eprintln!(
            "{} sub {:?} chip {:?} pairs {:?}",
            rx.status().text,
            b.sub_hz,
            b.chip_rate,
            b.pair_score
        );
        assert_eq!(rx.beacon().biphase, Some(false));
        assert!(frames.len() >= 2, "{}", frames.len());
        for f in &frames {
            assert!((0..20).any(|n| frame_bytes(3, n) == *f));
        }
    }

    /// A plain carrier: found and followed, no frames; bad input does not panic.
    #[test]
    fn beacon_carrier_only_and_bad_input() {
        let c = BeaconGenConfig {
            telemetry: false,
            reference: false,
            carrier_hz: 51_234.0,
            drift_hz_per_sec: 2.0,
            ..Default::default()
        };
        let (mut rx, dec, frames) = run(c, 2.5);
        assert!(frames.is_empty());
        assert!(
            dec.iter().any(|d| d.starts_with("Beacon carrier at +51.2")),
            "{dec:?}"
        );
        let mut out = RxOutput::default();
        rx.process(&vec![Complex32::new(f32::NAN, 1.0); 70_000], &mut out);
        rx.process(&[], &mut out);
        let mut s = 5u32;
        let junk: Vec<Complex32> = (0..200_000)
            .map(|_| {
                s ^= s << 13;
                s ^= s >> 17;
                s ^= s << 5;
                Complex32::new(
                    (s & 0xFFFF) as f32 / 32768.0 - 1.0,
                    (s >> 16) as f32 / 32768.0 - 1.0,
                )
            })
            .collect();
        let mut fresh = SatBeaconReceiver::new();
        fresh.process(&junk, &mut out);
        for k in [1usize, 37, 4096] {
            for c in junk[..20_000].chunks(k) {
                fresh.process(c, &mut out);
            }
        }
        assert!(rx.set_param("carrier", "abc").is_err());
        assert!(rx.set_param("carrier", "12.5").is_ok());
    }
}
