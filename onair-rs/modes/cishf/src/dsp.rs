// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Shared pieces of the CIS HF decoders (port of the helpers in core/src/cishf/cishf_dsp.cpp): the averaged spectrum of the
//! 12 kHz stream, the SNR of a band, PSK order from differential symbols, the decoder interface and its output sink.

use num_complex::Complex64;
use onair_core::Complex32;
use onair_mode_hfutil::common::FftC;
use std::f64::consts::PI;

/// Rate of the stream every CIS decoder reads: complex, the dial at 0 Hz, the audio frequency f at +f Hz.
pub const RATE: f64 = 12_000.0;

/// What a decoder found, for the status line, the parameter table and the decodes.
#[derive(Clone, Debug, Default)]
pub struct Status {
    /// 0 searching, 1 signal found (parameters measured), 2 frames / symbols being read.
    pub state: i32,
    /// One line: what was found.
    pub mode: String,
    /// Measured parameters, in display order.
    pub params: Vec<(String, String)>,
    /// Characters / frames / symbols read, and the ones that failed a check.
    pub good: u64,
    pub bad: u64,
    pub cfo_hz: f64,
    pub snr_db: f64,
}

/// One event of a decoder: a line, with fields.
#[derive(Clone, Debug, Default)]
pub struct Event {
    pub summary: String,
    pub fields: Vec<(String, String)>,
}

/// Where a decoder writes: running text and events.
#[derive(Default)]
pub struct Sink {
    pub text: String,
    pub events: Vec<Event>,
}

impl Sink {
    pub fn text(&mut self, s: &str) {
        self.text.push_str(s);
    }
    pub fn event(&mut self, s: impl Into<String>) {
        self.events.push(Event {
            summary: s.into(),
            fields: Vec::new(),
        });
    }
    pub fn event_with(&mut self, s: impl Into<String>, fields: Vec<(String, String)>) {
        self.events.push(Event {
            summary: s.into(),
            fields,
        });
    }
}

/// A CIS decoder or identifier on the 12 kHz stream.
pub trait Decoder: Send {
    fn reset(&mut self);
    /// Samples are finite (the receiver cleans them).
    fn push(&mut self, x: &[Complex32], sink: &mut Sink);
    fn status(&self) -> Status;
    /// Advanced settings, 0 = automatic. FSK kinds: baud and shift; the others ignore them.
    fn set_forced(&mut self, _baud: f64, _shift_hz: f64) {}
}

/// (key, value) pair helper.
pub fn kv(k: &str, v: impl Into<String>) -> (String, String) {
    (k.to_owned(), v.into())
}

/// Median of a slice (the upper middle element), 0 for an empty one.
pub fn median(v: &mut [f64]) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    let m = v.len() / 2;
    v.select_nth_unstable_by(m, |a, b| a.total_cmp(b));
    v[m]
}

/// Parabolic refinement of a peak at the middle of (l, c, r), clamped to +-0.5.
pub fn parabola(l: f64, c: f64, r: f64) -> f64 {
    let den = l - 2.0 * c + r;
    if den.abs() > 1e-30 {
        (0.5 * (l - r) / den).clamp(-0.5, 0.5)
    } else {
        0.0
    }
}

// ---------------------------------------------------------------- averaged spectrum of the 12 kHz stream
pub const PSD_N: usize = 4096;

pub struct Psd {
    fft: FftC,
    win: Vec<f32>,
    buf: Vec<Complex32>,
    tmp: Vec<Complex32>,
    avg: Vec<f32>,
    fill: usize,
    frames: u64,
    alpha: f32,
    noise: f64,
}

impl Psd {
    pub fn new(alpha: f32) -> Self {
        let n = PSD_N;
        Psd {
            fft: FftC::new(n),
            win: (0..n)
                .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos()) as f32)
                .collect(),
            buf: vec![Complex32::default(); n],
            tmp: vec![Complex32::default(); n],
            avg: vec![0.0; n],
            fill: 0,
            frames: 0,
            alpha,
            noise: 1e-20,
        }
    }
    pub fn reset(&mut self) {
        self.avg.iter_mut().for_each(|v| *v = 0.0);
        self.fill = 0;
        self.frames = 0;
        self.noise = 1e-20;
    }
    /// True when a new frame was added (every N / 2 samples).
    pub fn push(&mut self, x: &[Complex32]) -> bool {
        let n = PSD_N;
        let mut any = false;
        for &v in x {
            self.buf[self.fill] = v;
            self.fill += 1;
            if self.fill == n {
                for k in 0..n {
                    self.tmp[k] = self.buf[k] * self.win[k];
                }
                self.fft.forward(&mut self.tmp);
                let a = if self.frames < 4 {
                    1.0 / (self.frames as f32 + 1.0)
                } else {
                    self.alpha
                };
                for k in 0..n {
                    let p = self.tmp[k].norm_sqr();
                    let p = if p.is_finite() { p } else { 0.0 };
                    self.avg[k] = (1.0 - a) * self.avg[k] + a * p;
                }
                self.frames += 1;
                self.buf.copy_within(n / 2.., 0);
                self.fill = n / 2;
                let mut v: Vec<f64> = self.avg.iter().map(|&q| q as f64).collect();
                self.noise = median(&mut v).max(1e-20);
                any = true;
            }
        }
        any
    }
    pub fn frames(&self) -> u64 {
        self.frames
    }
    /// Samples still needed for the next frame: callers cut their input there so that what they do does not depend on
    /// the input block size.
    pub fn until_frame(&self) -> usize {
        PSD_N - self.fill
    }
    pub fn bin_hz(&self) -> f64 {
        RATE / PSD_N as f64
    }
    fn idx(b: i64) -> usize {
        b.rem_euclid(PSD_N as i64) as usize
    }
    pub fn at(&self, hz: f64) -> f64 {
        self.avg[Self::idx((hz / self.bin_hz()).round() as i64)] as f64
    }
    pub fn noise(&self) -> f64 {
        self.noise
    }
    /// Strongest bin in [lo, hi] Hz outside [ex_lo, ex_hi], refined by a parabola: (frequency, power).
    pub fn peak_ex(&self, lo: f64, hi: f64, ex_lo: f64, ex_hi: f64) -> (f64, f64) {
        let bh = self.bin_hz();
        let (b0, b1) = ((lo / bh).ceil() as i64, (hi / bh).floor() as i64);
        let mut best = b0;
        let mut bv = -1.0f64;
        for b in b0..=b1 {
            let f = b as f64 * bh;
            if f >= ex_lo && f <= ex_hi {
                continue;
            }
            let v = self.avg[Self::idx(b)] as f64;
            if v > bv {
                bv = v;
                best = b;
            }
        }
        let l = self.avg[Self::idx(best - 1)] as f64;
        let r = self.avg[Self::idx(best + 1)] as f64;
        ((best as f64 + parabola(l, bv, r)) * bh, bv)
    }
    pub fn peak(&self, lo: f64, hi: f64) -> (f64, f64) {
        self.peak_ex(lo, hi, 1e9, -1e9)
    }
    /// Power summed over [lo, hi] Hz.
    pub fn band(&self, lo: f64, hi: f64) -> f64 {
        let bh = self.bin_hz();
        let (b0, b1) = ((lo / bh).ceil() as i64, (hi / bh).floor() as i64);
        (b0..=b1).map(|b| self.avg[Self::idx(b)] as f64).sum()
    }
    /// The occupied band: the widest run (gaps up to gap_hz) above thr x noise, smoothed over 9 bins, in [lo, hi].
    pub fn occupied(
        &self,
        lo: f64,
        hi: f64,
        thr: f64,
        gap_hz: f64,
        min_wide_hz: f64,
    ) -> Option<(f64, f64)> {
        let nz = self.noise();
        let bh = self.bin_hz();
        let (b0, b1) = ((lo / bh).ceil() as i64, (hi / bh).floor() as i64);
        if b1 < b0 {
            return None;
        }
        let sm: Vec<f64> = (b0..=b1)
            .map(|b| {
                (-4..=4)
                    .map(|j| self.avg[Self::idx(b + j)] as f64)
                    .sum::<f64>()
                    / 9.0
            })
            .collect();
        let gap = (gap_hz / bh) as i64;
        let (mut best_s, mut best_e, mut best_w) = (-1i64, -1i64, 0.0f64);
        let (mut s, mut last) = (-1i64, -1i64);
        let len = sm.len() as i64;
        for i in 0..=len {
            let on = i < len && sm[i as usize] > thr * nz;
            if on {
                if s < 0 {
                    s = i;
                }
                last = i;
            }
            if (!on && s >= 0 && i - last > gap) || (i == len && s >= 0) {
                let w = (last - s) as f64 * bh;
                if w > best_w && w >= min_wide_hz {
                    best_w = w;
                    best_s = s;
                    best_e = last;
                }
                s = -1;
            }
        }
        if best_s < 0 {
            return None;
        }
        Some(((b0 + best_s) as f64 * bh, (b0 + best_e) as f64 * bh))
    }
}

/// The occupied-band threshold of the identifiers, x the median noise bin. The C++ used 6, which needs about 9 dB SNR in
/// 3 kHz for a signal 3 kHz wide; the 9-bin smoothing of the averaged spectrum keeps noise well under 3.
pub const OCC_THR: f64 = 3.0;

/// SNR of the band [f0, f1] over the spectrum's noise floor, dB.
pub fn snr_db_of(p: &Psd, f0: f64, f1: f64) -> f64 {
    let nz = p.noise();
    let s = p.band(f0, f1);
    let n = nz * ((f1 - f0) / p.bin_hz()).max(1.0);
    10.0 * ((s - n) / n).max(1e-6).log10()
}

// ---------------------------------------------------------------- PSK order from differential symbols
#[derive(Clone, Copy, Default)]
pub struct Moments {
    s2: Complex64,
    s4: Complex64,
    s8: Complex64,
    n: f64,
}

impl Moments {
    pub fn add(&mut self, d: Complex64) {
        let m = d.norm();
        if m.is_nan() || m <= 1e-30 || !m.is_finite() {
            return;
        }
        let u = d / m;
        let u2 = u * u;
        let u4 = u2 * u2;
        self.s2 += u2;
        self.s4 += u4;
        self.s8 += u4 * u4;
        self.n += 1.0;
    }
    pub fn decay(&mut self, k: f64) {
        self.s2 *= k;
        self.s4 *= k;
        self.s8 *= k;
        self.n *= k;
    }
    pub fn m2(&self) -> f64 {
        if self.n > 0.0 {
            self.s2.norm() / self.n
        } else {
            0.0
        }
    }
    pub fn m4(&self) -> f64 {
        if self.n > 0.0 {
            self.s4.norm() / self.n
        } else {
            0.0
        }
    }
    pub fn m8(&self) -> f64 {
        if self.n > 0.0 {
            self.s8.norm() / self.n
        } else {
            0.0
        }
    }
    pub fn order(&self) -> i32 {
        order_of(self.m2(), self.m4(), self.m8())
    }
}

pub fn order_of(m2: f64, m4: f64, m8: f64) -> i32 {
    if m2 > 0.55 {
        2
    } else if m4 > 0.5 {
        4
    } else if m8 > 0.35 {
        8
    } else {
        0
    }
}

pub fn psk_name(q: i32) -> &'static str {
    match q {
        2 => "BPSK",
        4 => "QPSK",
        8 => "8-PSK",
        _ => "unknown",
    }
}

/// Root-raised-cosine taps (unit energy), `sps` samples a symbol over `span` symbols.
pub fn rrc(alpha: f64, sps: usize, span: usize) -> Vec<f64> {
    let nt = span * sps + 1;
    let mut h = Vec::with_capacity(nt);
    for i in 0..nt {
        let t = (i as f64 - (nt / 2) as f64) / sps as f64;
        let v = if t.abs() < 1e-9 {
            1.0 - alpha + 4.0 * alpha / PI
        } else if ((4.0 * alpha * t).abs() - 1.0).abs() < 1e-9 {
            alpha / 2f64.sqrt()
                * ((1.0 + 2.0 / PI) * (PI / (4.0 * alpha)).sin()
                    + (1.0 - 2.0 / PI) * (PI / (4.0 * alpha)).cos())
        } else {
            ((PI * t * (1.0 - alpha)).sin() + 4.0 * alpha * t * (PI * t * (1.0 + alpha)).cos())
                / (PI * t * (1.0 - 16.0 * alpha * alpha * t * t))
        };
        h.push(v);
    }
    let e: f64 = h.iter().map(|v| v * v).sum::<f64>().sqrt();
    h.iter().map(|v| v / e).collect()
}

/// A complex64 from a complex32.
#[inline]
pub fn c64(x: Complex32) -> Complex64 {
    Complex64::new(x.re as f64, x.im as f64)
}
