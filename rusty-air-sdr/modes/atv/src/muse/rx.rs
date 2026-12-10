// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Parts adapted from museld, GPL-3.0-or-later, Copyright 2024-2026 Staffan Ulfberg
// (diamond interpolation filter, luma placement).

//! MUSE receiver (port of `muse_demod.cpp`, `muse_sync.cpp`,
//! `muse_picture.cpp` and `muse_rx.cpp`, picture only):
//! FM discriminator -> 9.8 MHz low-pass and receive RRC -> line and frame
//! sync on the HD sync edges -> levelled 1125 x 480 frame -> non-linearity,
//! de-emphasis, inverse gamma -> diamond-interpolated luma and
//! line-sequential chroma -> RGB (SMPTE 240M), 1122 x 1032 (16:9).
use super::tx::emulate_rx;
use super::{
    CHROMA_COL0, CHROMA_ROW0, CHROMA_W, CTRL_COL0, CTRL_ROW0, Control, FIELD_ROWS, H, LUMA_COL0,
    LUMA_ROW0, LUMA_W, OUT_H, OUT_W, PIXEL_HZ, SYNC_AMP, W, control_decode_bits, control_from_bits,
};
use crate::util::{SampleStore, picture, power_db, sanitize};
use rusty_air_sdr_core::{Complex32, Decode, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use std::f64::consts::PI;

/// Dot product with eight independent sums (so it vectorises).
fn dot(a: &[f32], b: &[f32]) -> f32 {
    let n = a.len().min(b.len());
    let (a, b) = (&a[..n], &b[..n]);
    let mut acc = [0f32; 8];
    let mut ca = a.chunks_exact(8);
    let mut cb = b.chunks_exact(8);
    for (x, y) in (&mut ca).zip(&mut cb) {
        for k in 0..8 {
            acc[k] += x[k] * y[k];
        }
    }
    let mut s: f32 = ca
        .remainder()
        .iter()
        .zip(cb.remainder())
        .map(|(x, y)| x * y)
        .sum();
    for v in acc {
        s += v;
    }
    s
}

/// Hamming-windowed sinc, unit DC gain.
fn lowpass(ntaps: usize, cutoff: f64, fs: f64) -> Vec<f32> {
    let fc = cutoff / fs;
    let m = (ntaps - 1) as f64 / 2.0;
    let mut h: Vec<f64> = (0..ntaps)
        .map(|i| {
            let x = i as f64 - m;
            let s = if x.abs() < 1e-9 {
                2.0 * fc
            } else {
                (2.0 * PI * fc * x).sin() / (PI * x)
            };
            s * (0.54 - 0.46 * (2.0 * PI * i as f64 / (ntaps - 1) as f64).cos())
        })
        .collect();
    let s: f64 = h.iter().sum();
    h.iter_mut().for_each(|v| *v /= s);
    h.into_iter().map(|v| v as f32).collect()
}

/// Streaming real FIR (taps stored reversed, history in a flat buffer).
struct Fir {
    hr: Vec<f32>,
    hist: Vec<f32>,
}

impl Fir {
    fn new(h: &[f32]) -> Fir {
        Fir {
            hr: h.iter().rev().copied().collect(),
            hist: vec![0.0; h.len().saturating_sub(1)],
        }
    }
    fn run(&mut self, x: &[f32], out: &mut Vec<f32>) {
        let nt = self.hr.len();
        self.hist.extend_from_slice(x);
        for j in 0..x.len() {
            out.push(dot(&self.hist[j..j + nt], &self.hr));
        }
        let keep = nt - 1;
        let d = self.hist.len() - keep;
        self.hist.drain(..d);
    }
}

/// IQ FM demodulator: baseband on the 0..255 scale (112 f / dev + 128).
pub struct Demod {
    fs: f64,
    pre_re: Fir,
    pre_im: Fir,
    post: Fir,
    prev: Complex32,
    k: f32,
    re: Vec<f32>,
    im: Vec<f32>,
    fre: Vec<f32>,
    fim: Vec<f32>,
    fm: Vec<f32>,
}

impl Demod {
    pub fn new(fs: f64, dev_hz: f64) -> Demod {
        let pre = lowpass(41, (12e6f64).min(0.45 * fs), fs);
        let post = lowpass(65, (9.8e6f64).min(0.45 * fs), fs);
        let n = (10.0 * fs / PIXEL_HZ).ceil() as i64;
        let g: Vec<f32> = (-n..=n)
            .map(|i| (super::tx::rrc(i as f64 * PIXEL_HZ / fs, 0.1) * PIXEL_HZ / fs) as f32)
            .collect();
        // the 9.8 MHz low-pass and the receive RRC in one filter
        let mut both = vec![0f32; post.len() + g.len() - 1];
        for (i, a) in post.iter().enumerate() {
            for (j, b) in g.iter().enumerate() {
                both[i + j] += a * b;
            }
        }
        Demod {
            fs,
            pre_re: Fir::new(&pre),
            pre_im: Fir::new(&pre),
            post: Fir::new(&both),
            prev: Complex32::new(1.0, 0.0),
            k: (fs / (2.0 * PI) / dev_hz * 112.0) as f32,
            re: Vec::new(),
            im: Vec::new(),
            fre: Vec::new(),
            fim: Vec::new(),
            fm: Vec::new(),
        }
    }
    pub fn rate(&self) -> f64 {
        self.fs
    }
    pub fn process(&mut self, iq: &[Complex32], out: &mut Vec<f32>) {
        self.re.clear();
        self.im.clear();
        self.re.extend(iq.iter().map(|z| z.re));
        self.im.extend(iq.iter().map(|z| z.im));
        self.fre.clear();
        self.fim.clear();
        self.pre_re.run(&self.re, &mut self.fre);
        self.pre_im.run(&self.im, &mut self.fim);
        self.fm.clear();
        for (&a, &b) in self.fre.iter().zip(&self.fim) {
            let z = Complex32::new(a, b);
            let d = z * self.prev.conj();
            self.prev = z;
            let f = if d.norm_sqr() > 0.0 {
                d.im.atan2(d.re)
            } else {
                0.0
            };
            self.fm.push(128.0 + self.k * f);
        }
        self.post.run(&self.fm, out);
    }
}

const CHAIN: usize = 8;
const ALPHA: f64 = 0.3;
const BETA: f64 = 0.02;
const MAX_MISS: u32 = 64;
const MIN_D: f32 = 0.35 * SYNC_AMP;
const STRONG_D: f32 = 0.55 * SYNC_AMP;

/// One levelled frame.
#[derive(Clone, Debug, Default)]
pub struct SyncFrame {
    /// H * W, levelled to the transmit scale.
    pub levels: Vec<f32>,
    pub ctrl: [Control; 2],
    pub gain: f32,
    pub offset: f32,
    pub levels_ok: bool,
    pub pulse_ok: bool,
    /// Noise on the two reference plateaus (rms, levels).
    pub noise: f32,
    /// The picture area was resampled (only every `keep_every`-th frame).
    pub picture: bool,
}

#[derive(Clone, Debug, Default)]
pub struct SyncStats {
    pub locked: bool,
    pub lines: u64,
    pub missed: u64,
    pub reanchors: u64,
    pub frames: u64,
    pub locks: u64,
    pub period_ratio: f64,
}

/// Line and frame synchroniser: demodulated baseband -> levelled frames.
pub struct Sync {
    t: f64,
    l: f64,
    buf: SampleStore,
    out: Vec<SyncFrame>,
    pub st: SyncStats,
    track: bool,
    search_start: f64,
    ph: f64,
    p: f64,
    misses: u32,
    prev_sign: i32,
    prev_strong: bool,
    /// Leaky share of lines whose edge was missed or re-anchored.
    bad_rate: f32,
    row: Option<usize>,
    pend: Option<(f64, Option<usize>)>,
    active: bool,
    rows_done: usize,
    fr: Vec<f32>,
    /// Decode only every n-th frame's picture area (the rest are skipped
    /// before resampling); 1 = all.
    pub keep_every: u64,
    seen: u64,
    keep: bool,
}

struct Tap {
    dy: isize,
    dx: isize,
    w: f32,
}

/// 46-tap diamond kernel: rows dy = -3..3, taps where dx + dy is odd.
fn diamond() -> Vec<Tap> {
    const R3: [f32; 7] = [
        -0.000629, -0.006550, 0.014445, 0.009211, 0.014445, -0.006550, -0.000629,
    ];
    const R2: [f32; 6] = [0.003963, 0.032534, -0.072104, -0.072104, 0.032534, 0.003963];
    const R1: [f32; 7] = [
        -0.002064, -0.012998, -0.102378, 0.352523, -0.102378, -0.012998, -0.002064,
    ];
    const R0: [f32; 6] = [0.006019, 0.032681, 0.391126, 0.391126, 0.032681, 0.006019];
    let mut v = Vec::new();
    for dy in -3isize..=3 {
        let a = dy.unsigned_abs();
        let k: &[f32] = match a {
            3 => &R3,
            2 => &R2,
            1 => &R1,
            _ => &R0,
        };
        for (i, &w) in k.iter().enumerate() {
            let dx = if a & 1 == 1 {
                2 * i as isize - 6
            } else {
                2 * i as isize - 5
            };
            v.push(Tap { dy, dx, w });
        }
    }
    v
}

fn refl(i: isize, n: usize) -> usize {
    let n = n as isize;
    let mut i = i.abs();
    if i >= n {
        i = 2 * n - i - 2;
    }
    i.clamp(0, n - 1) as usize
}

fn cubic(p: &[f32], x: f64) -> f32 {
    let n = p.len() as isize;
    let i = x.floor() as isize;
    let t = (x - i as f64) as f32;
    let g = |k: isize| p[k.clamp(0, n - 1) as usize];
    let (a, b, c, d) = (g(i - 1), g(i), g(i + 1), g(i + 2));
    b + 0.5 * t * (c - a + t * (2.0 * a - 5.0 * b + 4.0 * c - d + t * (3.0 * (b - c) + d - a)))
}

#[derive(Clone, Debug, Default)]
pub struct MuseInfo {
    pub locked: bool,
    pub frames_ok: u64,
    pub frames_bad: u64,
    pub ctrl: [Control; 2],
    pub levels_ok: bool,
    pub pulse_ok: bool,
    /// Picture SNR from the reference plateaus (dB, 223 levels peak to rms noise).
    pub snr_db: f32,
    pub afc_hz: f64,
}

pub struct MuseRx {
    id: ModeId,
    fs: f64,
    dev_hz: f64,
    demod: Demod,
    pub sync: Sync,
    pub info: MuseInfo,
    /// Every decoded picture is also kept here at full size (tests).
    pub last_rgba: Vec<u8>,
    afc_rot: f64,
    afc_skip: bool,
    scratch: Vec<Complex32>,
    mixed: Vec<Complex32>,
    bb: Vec<f32>,
    level_db: f32,
    t: f64,
    tbl_t: f64,
    decodes: u64,
    announced: bool,
}

impl MuseRx {
    pub fn new(id: ModeId, fs: f64) -> MuseRx {
        let fs = if fs.is_finite() && fs >= 20e6 {
            fs
        } else {
            super::RATE
        };
        let mut sync = Sync::new(fs);
        sync.keep_every = 3;
        MuseRx {
            id,
            fs,
            dev_hz: 1.9e6,
            demod: Demod::new(fs, 1.9e6),
            sync,
            info: MuseInfo::default(),
            last_rgba: Vec::new(),
            afc_rot: 0.0,
            afc_skip: false,
            scratch: Vec::new(),
            mixed: Vec::new(),
            bb: Vec::new(),
            level_db: -100.0,
            t: 0.0,
            tbl_t: -10.0,
            decodes: 0,
            announced: false,
        }
    }

    fn frame(&mut self, f: SyncFrame, out: &mut RxOutput) {
        let ok = f.levels_ok && f.pulse_ok;
        if ok {
            self.info.frames_ok += 1;
        } else {
            self.info.frames_bad += 1;
        }
        self.info.levels_ok = f.levels_ok;
        self.info.pulse_ok = f.pulse_ok;
        self.info.ctrl = f.ctrl;
        if f.levels_ok {
            self.info.snr_db = (20.0 * (223.0 / f.noise.max(1e-3)).log10()).min(60.0);
            // AFC: the measured value of level 128 says how far the carrier is off
            let m128 = (128.0 - f.offset as f64) / f.gain.max(1e-3) as f64;
            let err = (m128 - 128.0) / 112.0 * self.dev_hz;
            // (the next frame's first rows were demodulated before a change: skip it)
            if std::mem::take(&mut self.afc_skip) {
            } else if err.is_finite() {
                self.afc_skip = true;
                let k = if self.info.frames_ok + self.info.frames_bad <= 1 {
                    1.0
                } else {
                    0.5
                };
                self.info.afc_hz = (self.info.afc_hz + k * err).clamp(-3e6, 3e6);
            }
        }
        if !ok || !f.picture {
            return;
        }
        let rgba = decode_picture(&f.levels, &f.ctrl);
        out.images.push(picture(
            "video",
            "MUSE",
            OUT_W,
            OUT_H,
            &rgba,
            960,
            16.0 / 9.0,
        ));
        self.last_rgba = rgba;
        if !self.announced && f.ctrl[0].field_phase_y.is_some() {
            self.announced = true;
            self.decodes += 1;
            let c = &f.ctrl[0];
            let mi = c.motion_info.map_or("-".to_owned(), |v| v.to_string());
            out.decodes.push(
                Decode::new(
                    self.id,
                    format!("MUSE frame lock, 1125 lines, motion info {mi}"),
                )
                .field("snr_db", format!("{:.1}", self.info.snr_db))
                .field("field_phase_y", c.field_phase_y.map_or(-1, |v| v as i32))
                .field("frame_phase_c", c.frame_phase_c.map_or(-1, |v| v as i32)),
            );
        }
    }
}

mod muse_rx;
mod sync;
pub use sync::*;
