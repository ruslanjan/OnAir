// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! CW skimmer (port of core/src/cw/cw_rx.cpp): every CW signal in the window is found and decoded at once.
//!
//! The input is brought to 24 kHz complex. A 2048-point spectrum every 1024 samples (11.7 Hz bins), held with a fast
//! attack and a slow release, finds the carriers: peaks `threshold` dB over the median of the window (the noise floor),
//! at least 60 Hz apart, not within the keying skirt of a much stronger one. Each carrier gets its own path: mixed to
//! 0 Hz, a triangular (CIC order 2) decimation to 1 kHz, a 65-tap +-50 Hz low-pass, the envelope, an adaptive threshold
//! between a mark level and a noise level with hysteresis, the debounce and the timing decoder (morse.rs). A signal
//! silent for 30 s is retired (its text stays and goes on when a signal comes back at its frequency).
//!
//! Forms: the skimmer of +-`window` Hz around the dial (default), a single frequency (only the focus is decoded, no
//! threshold), and the whole span: the input tiled by 12 kHz slices, one skimmer each.

use super::morse::{Keyer, Timing, callsigns};
use crate::common::{FftPlan, clean, db, hann, keep_tail};
use onair_core::{Complex32, Decode, TableOut};
use onair_dsp::{Mixer, Resampler};

pub const BASE: f64 = 24_000.0;
const N: usize = 2048;
const HOP: usize = 1024;
const BIN_HZ: f64 = BASE / N as f64;
const R: usize = 24; // 24 kHz -> 1 kHz
const TRI: usize = 2 * R - 1;
const FIR: usize = 65;
pub const MAX_SIGNALS: usize = 24;
pub const TEXT_MAX: usize = 600;
const KEPT_MAX: usize = 2 * MAX_SIGNALS;
const SLICE: f64 = 12_000.0;

fn lowpass_1k() -> [f32; FIR] {
    let mut h = [0f32; FIR];
    let fc = 50.0 / 1000.0;
    let mut s = 0.0;
    for (i, v) in h.iter_mut().enumerate() {
        let m = i as f64 - (FIR as f64 - 1.0) / 2.0;
        let sinc = if m == 0.0 {
            2.0 * fc
        } else {
            (2.0 * std::f64::consts::PI * fc * m).sin() / (std::f64::consts::PI * m)
        };
        let x = 2.0 * std::f64::consts::PI * i as f64 / (FIR as f64 - 1.0);
        let w = 0.42 - 0.5 * x.cos() + 0.08 * (2.0 * x).cos();
        *v = (sinc * w) as f32;
        s += sinc * w;
    }
    for v in h.iter_mut() {
        *v = (*v as f64 / s) as f32;
    }
    h
}

/// A signal: what the receiver reports (live or gone quiet).
#[derive(Debug, Clone, Default)]
pub struct SignalInfo {
    pub id: u32,
    pub offset_hz: f64,
    pub wpm: f32,
    pub dash_ratio: f32,
    pub char_gap_dots: f32,
    pub snr_db: f32,
    pub key: bool,
    pub locked: bool,
    pub farnsworth: bool,
    pub live: bool,
    pub last_active: f64,
    pub chars: u64,
    pub bad: u64,
    pub text: String,
    pub calls: Vec<String>,
    pub channel: String,
}

struct Chan {
    id: u32,
    f: f64,
    manual: bool,
    rot: (f64, f64),
    step: (f64, f64),
    rot_count: u32,
    tri: [Complex32; 2 * TRI],
    tri_pos: usize,
    phase: usize,
    fir: [Complex32; 2 * FIR],
    fir_pos: usize,
    init: bool,
    raw: bool,
    hi: f32,
    lo: f32,
    tm: Timing,
    keyer: Keyer,
    text: String,
    calls: Vec<String>,
    channel: String,
    last_active: f64,
    last_peak: f64,
    chars: u64,
    bad: u64,
}

impl Chan {
    fn set_freq(&mut self, hz: f64) {
        self.f = hz;
        let w = -2.0 * std::f64::consts::PI * hz / BASE;
        self.step = (w.cos(), w.sin());
    }
}

/// What a skimmer produced: new text per channel, new callsigns.
#[derive(Debug, Default)]
pub struct Events {
    pub text: Vec<(String, String)>,
    pub spots: Vec<(String, SignalInfo)>,
}

/// One skimmer over 24 kHz complex input centred on `centre` Hz from the dial.
pub struct Skimmer {
    centre: f64,
    half: usize,
    thr_db: f32,
    single: bool,
    single_drop: bool,
    focus_req: Option<f64>,
    focus_id: Option<u32>,
    id_base: u32,
    fft: FftPlan,
    win: Vec<f32>,
    fft_in: Vec<Complex32>,
    fbuf: Vec<Complex32>,
    held: Vec<f32>,
    floor_lin: f32,
    frames: u32,
    lp: [f32; FIR],
    tri_w: [f32; TRI],
    chans: Vec<Chan>,
    kept: Vec<SignalInfo>,
    next_id: u32,
    n_base: u64,
}

impl Skimmer {
    pub fn new(centre: f64, window_hz: f64, id_base: u32) -> Skimmer {
        let mut tri_w = [0f32; TRI];
        for (j, w) in tri_w.iter_mut().enumerate() {
            *w = (R as f64 - (j as f64 - (R as f64 - 1.0)).abs()) as f32 / (R * R) as f32;
        }
        let half = ((window_hz.clamp(500.0, 10_500.0)) / BIN_HZ) as usize;
        Skimmer {
            centre,
            half,
            thr_db: 10.0,
            single: false,
            single_drop: false,
            focus_req: None,
            focus_id: None,
            id_base,
            fft: FftPlan::new(N),
            win: hann(N),
            fft_in: Vec::with_capacity(2 * N),
            fbuf: vec![Complex32::default(); N],
            held: vec![0.0; 2 * half + 1],
            floor_lin: 0.0,
            frames: 0,
            lp: lowpass_1k(),
            tri_w,
            chans: Vec::new(),
            kept: Vec::new(),
            next_id: 1,
            n_base: 0,
        }
    }

    pub fn set_threshold(&mut self, db: f32) {
        self.thr_db = db.clamp(4.0, 30.0);
    }
    pub fn set_single(&mut self, on: bool) {
        if on && !self.single {
            self.single_drop = true;
        }
        self.single = on;
    }
    /// The signal nearest `hz` (from this skimmer's centre) becomes the focus; a new one when none is near.
    pub fn set_focus(&mut self, hz: f64) {
        self.focus_req = Some(hz);
    }
    pub fn clear(&mut self) {
        self.chans.clear();
        self.kept.clear();
        self.focus_id = None;
    }

    fn sec(&self) -> f64 {
        self.n_base as f64 / BASE
    }

    fn find(&self, hz: f64, tol: f64) -> Option<usize> {
        let mut best = None;
        let mut bd = tol;
        for (i, c) in self.chans.iter().enumerate() {
            let d = (c.f - hz).abs();
            if d <= bd {
                bd = d;
                best = Some(i);
            }
        }
        best
    }

    fn info(&self, c: &Chan) -> SignalInfo {
        SignalInfo {
            id: c.id,
            offset_hz: c.f + self.centre,
            wpm: c.tm.wpm() as f32,
            dash_ratio: c.tm.dash_ratio() as f32,
            char_gap_dots: c.tm.char_gap_dots() as f32,
            snr_db: if c.lo > 0.0 {
                20.0 * (c.hi.max(1e-6) / c.lo).log10()
            } else {
                0.0
            },
            key: c.keyer.key(),
            locked: c.tm.locked(),
            farnsworth: c.tm.farnsworth(),
            live: true,
            last_active: c.last_active,
            chars: c.chars,
            bad: c.bad,
            text: c.text.clone(),
            calls: c.calls.clone(),
            channel: c.channel.clone(),
        }
    }

    fn retire(&mut self, i: usize) {
        let c = self.chans.remove(i);
        if c.chars == 0 {
            return;
        }
        let mut s = self.info(&c);
        s.live = false;
        s.key = false;
        self.kept.push(s);
        if self.kept.len() > KEPT_MAX {
            self.kept.remove(0);
        }
    }

    fn add(&mut self, hz: f64, manual: bool) -> usize {
        let now = self.sec();
        let id = self.id_base + self.next_id;
        self.next_id += 1;
        let mut c = Chan {
            id,
            f: 0.0,
            manual,
            rot: (1.0, 0.0),
            step: (1.0, 0.0),
            rot_count: 0,
            tri: [Complex32::default(); 2 * TRI],
            tri_pos: 0,
            phase: 0,
            fir: [Complex32::default(); 2 * FIR],
            fir_pos: 0,
            init: false,
            raw: false,
            hi: 0.0,
            lo: 0.0,
            tm: Timing::default(),
            keyer: Keyer::default(),
            text: String::new(),
            calls: Vec::new(),
            channel: format!("CW {:+.0} Hz", hz + self.centre),
            last_active: now,
            last_peak: now,
            chars: 0,
            bad: 0,
        };
        c.set_freq(hz);
        // a new signal where a gone one was: its text goes on
        if let Some(k) = self
            .kept
            .iter()
            .position(|k| (k.offset_hz - self.centre - hz).abs() <= 60.0)
        {
            let k = self.kept.remove(k);
            c.id = k.id;
            c.text = k.text;
            c.calls = k.calls;
            c.chars = k.chars;
            c.bad = k.bad;
            c.channel = k.channel;
        }
        self.chans.push(c);
        self.chans.len() - 1
    }

    fn skirt(&self, i: usize, v: f32) -> bool {
        let span = (500.0 / BIN_HZ) as usize;
        let lo = i.saturating_sub(span);
        let hi = (i + span + 1).min(self.held.len());
        self.held[lo..hi].iter().any(|&h| h > 1000.0 * v)
    }

    fn spectrum_frame(&mut self) {
        for i in 0..N {
            self.fbuf[i] = self.fft_in[i] * self.win[i];
        }
        self.fft.run(&mut self.fbuf);
        let w = 2 * self.half + 1;
        let scale = 4.0 / (N as f32 * N as f32);
        for i in 0..w {
            let k = (i as isize - self.half as isize).rem_euclid(N as isize) as usize;
            let p = self.fbuf[k].norm_sqr() * scale;
            let h = &mut self.held[i];
            *h += if p > *h { 0.6 } else { 0.04 } * (p - *h);
            if !h.is_finite() {
                *h = 0.0;
            }
        }
        let mut srt = self.held.clone();
        let mid = w / 2;
        srt.select_nth_unstable_by(mid, f32::total_cmp);
        self.floor_lin = srt[mid];
        self.frames += 1;
        if self.frames < 12 {
            return;
        }
        let thr = self.floor_lin * 10f32.powf(self.thr_db / 10.0);
        let now = self.sec();
        const SEP: usize = 5;
        for i in SEP..w.saturating_sub(SEP) {
            let v = self.held[i];
            if v < thr || v <= 0.0 {
                continue;
            }
            if (i - SEP..=i + SEP).any(|j| j != i && self.held[j] > v) {
                continue;
            }
            let a = db(self.held[i - 1] as f64);
            let b = db(v as f64);
            let c = db(self.held[i + 1] as f64);
            let den = a - 2.0 * b + c;
            let d = if den < 0.0 {
                (0.5 * (a - c) / den).clamp(-0.5, 0.5)
            } else {
                0.0
            };
            let hz = (i as f64 - self.half as f64 + d) * BIN_HZ;
            if let Some(ci) = self.find(hz, 40.0) {
                let ch = &mut self.chans[ci];
                ch.last_peak = now;
                if !ch.manual {
                    let nf = ch.f + 0.05 * (hz - ch.f);
                    ch.set_freq(nf);
                }
            } else if !self.single
                && self.find(hz, 60.0).is_none()
                && self.chans.len() < MAX_SIGNALS
                && !self.skirt(i, v)
            {
                self.add(hz, false);
            }
        }
        if self.single_drop {
            self.single_drop = false;
            let mut i = 0;
            while i < self.chans.len() {
                if Some(self.chans[i].id) != self.focus_id {
                    self.retire(i);
                } else {
                    i += 1;
                }
            }
        }
        // signals silent for 30 s are dropped (not the focus); two that drifted onto each other become one
        let mut i = 0;
        while i < self.chans.len() {
            let c = &self.chans[i];
            if Some(c.id) != self.focus_id && now - c.last_active.max(c.last_peak) > 30.0 {
                self.retire(i);
            } else {
                i += 1;
            }
        }
        let mut i = 0;
        while i < self.chans.len() {
            let mut j = i + 1;
            while j < self.chans.len() {
                if (self.chans[i].f - self.chans[j].f).abs() < 25.0
                    && Some(self.chans[j].id) != self.focus_id
                    && self.chans[j].chars <= self.chans[i].chars
                {
                    self.chans.remove(j);
                } else {
                    j += 1;
                }
            }
            i += 1;
        }
    }

    fn take_focus(&mut self) {
        let Some(hz) = self.focus_req.take() else {
            return;
        };
        let ci = match self.find(hz, 60.0) {
            Some(i) => Some(i),
            None if self.chans.len() < MAX_SIGNALS + 4 => Some(self.add(hz, true)),
            None => None,
        };
        if let Some(i) = ci {
            self.focus_id = Some(self.chans[i].id);
            self.chans[i].manual = true;
        }
        let f = self.focus_id;
        for c in self.chans.iter_mut() {
            if c.manual && Some(c.id) != f && c.chars == 0 {
                c.manual = false;
            }
        }
    }

    /// 24 kHz complex in.
    pub fn process(&mut self, x: &[Complex32], ev: &mut Events) {
        self.take_focus();
        let (lp, tri_w) = (self.lp, self.tri_w);
        for &v in x {
            // the spectrum and the signal paths sample by sample: the output does not depend on the block size
            self.fft_in.push(v);
            if self.fft_in.len() >= N {
                self.spectrum_frame();
                self.fft_in.drain(..HOP);
            }
            self.n_base += 1;
            let now = self.n_base as f64 / BASE;
            let (vr, vi) = (v.re as f64, v.im as f64);
            for c in self.chans.iter_mut() {
                let (rr, ri) = c.rot;
                let m = Complex32::new((vr * rr - vi * ri) as f32, (vr * ri + vi * rr) as f32);
                let (sr, si) = c.step;
                c.rot = (rr * sr - ri * si, rr * si + ri * sr);
                c.rot_count += 1;
                if c.rot_count >= 4096 {
                    let a = (c.rot.0 * c.rot.0 + c.rot.1 * c.rot.1).sqrt().max(1e-9);
                    c.rot = (c.rot.0 / a, c.rot.1 / a);
                    c.rot_count = 0;
                }
                c.tri[c.tri_pos] = m;
                c.tri[c.tri_pos + TRI] = m;
                c.tri_pos += 1;
                if c.tri_pos >= TRI {
                    c.tri_pos = 0;
                }
                c.phase += 1;
                if c.phase < R {
                    continue;
                }
                c.phase = 0;
                let w = &c.tri[c.tri_pos..c.tri_pos + TRI];
                let mut d = Complex32::default();
                for j in 0..TRI {
                    d += w[j] * tri_w[j];
                }
                c.fir[c.fir_pos] = d;
                c.fir[c.fir_pos + FIR] = d;
                c.fir_pos += 1;
                if c.fir_pos >= FIR {
                    c.fir_pos = 0;
                }
                let h = &c.fir[c.fir_pos..c.fir_pos + FIR];
                let mut y = Complex32::default();
                for j in 0..FIR {
                    y += h[j] * lp[j];
                }
                let e = y.norm();
                let e = if e.is_finite() { e } else { 0.0 };
                detect(c, e, now, ev);
            }
        }
    }

    /// Live and kept signals.
    pub fn signals(&self) -> Vec<SignalInfo> {
        let mut v: Vec<SignalInfo> = self.chans.iter().map(|c| self.info(c)).collect();
        v.extend(self.kept.iter().cloned());
        v
    }
    pub fn focus_id(&self) -> Option<u32> {
        self.focus_id
    }
    pub fn floor_db(&self) -> f32 {
        db(self.floor_lin as f64) as f32
    }
}

/// The detector and the timing decoder of one signal, once a millisecond.
fn detect(c: &mut Chan, e: f32, now: f64, ev: &mut Events) {
    if !c.init {
        c.init = true;
        c.lo = e;
        c.hi = e;
    }
    let span = c.hi - c.lo;
    let open = c.hi > 2.8 * c.lo;
    let k = if c.raw {
        e > c.lo + 0.35 * span
    } else {
        open && e > c.lo + 0.5 * span
    };
    if e > c.hi {
        c.hi += 0.05 * (e - c.hi);
    }
    if c.raw {
        c.hi += 0.01 * (e - c.hi);
    } else {
        c.lo += if e < c.lo { 0.05 } else { 0.004 } * (e - c.lo);
    }
    c.hi -= 0.0005 * (c.hi - c.lo);
    c.raw = k;
    c.keyer.sample(k, &mut c.tm);
    if c.keyer.key() {
        c.last_active = now;
    }
    let s = c.tm.take();
    if s.is_empty() {
        return;
    }
    for ch in s.chars() {
        if ch == '*' {
            c.bad += 1;
        }
        if ch != ' ' {
            c.chars += 1;
        }
    }
    c.text.push_str(&s);
    keep_tail(&mut c.text, TEXT_MAX);
    ev.text.push((c.channel.clone(), s));
    // the callsigns of the finished words (the last word may still grow)
    let done = &c.text[..c.text.rfind(' ').unwrap_or(0)];
    for k in callsigns(done) {
        if c.calls.contains(&k) {
            continue;
        }
        let info = SignalInfo {
            id: c.id,
            offset_hz: c.f,
            wpm: c.tm.wpm() as f32,
            snr_db: if c.lo > 0.0 {
                20.0 * (c.hi.max(1e-6) / c.lo).log10()
            } else {
                0.0
            },
            channel: c.channel.clone(),
            ..SignalInfo::default()
        };
        ev.spots.push((k.clone(), info));
        c.calls.push(k);
        if c.calls.len() > 16 {
            c.calls.remove(0);
        }
    }
}

/// The receiver: narrow (one skimmer), or the whole span tiled by 12 kHz slices.
pub struct CwSkimmer {
    in_rate: f64,
    wide: bool,
    window_hz: f64,
    thr_db: f32,
    single: bool,
    narrow: Option<(Resampler, Skimmer)>,
    slices: Vec<(Mixer, Resampler, Skimmer, f64)>,
    buf: Vec<Complex32>,
    buf2: Vec<Complex32>,
    n_in: u64,
    next_table: u64,
    power: f64,
    n_power: u64,
    level_db: f32,
    pub decodes: u64,
    spotted: Vec<(String, u32)>,
}

impl CwSkimmer {
    pub fn new(in_rate: f64) -> CwSkimmer {
        let in_rate = if in_rate.is_finite() && in_rate >= BASE {
            in_rate
        } else {
            BASE
        };
        let mut s = CwSkimmer {
            in_rate,
            wide: false,
            window_hz: 7000.0,
            thr_db: 10.0,
            single: false,
            narrow: None,
            slices: Vec::new(),
            buf: Vec::new(),
            buf2: Vec::new(),
            n_in: 0,
            next_table: 0,
            power: 0.0,
            n_power: 0,
            level_db: -200.0,
            decodes: 0,
            spotted: Vec::new(),
        };
        s.build();
        s
    }

    pub fn wide(&self) -> bool {
        self.wide
    }
    pub fn window_hz(&self) -> f64 {
        self.window_hz
    }
    pub fn threshold_db(&self) -> f32 {
        self.thr_db
    }
    pub fn single(&self) -> bool {
        self.single
    }

    /// The span the wide form covers, +- Hz.
    pub fn span_half_hz(&self) -> f64 {
        let k = self.slice_count() as f64;
        k * SLICE / 2.0
    }

    fn slice_count(&self) -> usize {
        // slices whose 12 kHz fit in 90 % of the input band
        let half = ((0.45 * self.in_rate - SLICE / 2.0) / SLICE)
            .floor()
            .max(0.0) as usize;
        2 * half + 1
    }

    fn build(&mut self) {
        self.narrow = None;
        self.slices.clear();
        if self.wide {
            let k = self.slice_count() as isize / 2;
            for (n, j) in (-k..=k).enumerate() {
                let c = j as f64 * SLICE;
                let mut sk = Skimmer::new(c, 7000.0, (n as u32 + 1) * 100_000);
                sk.set_threshold(self.thr_db);
                self.slices.push((
                    Mixer::new(self.in_rate, -c),
                    Resampler::new(self.in_rate, BASE),
                    sk,
                    c,
                ));
            }
        } else {
            let mut sk = Skimmer::new(0.0, self.window_hz, 0);
            sk.set_threshold(self.thr_db);
            sk.set_single(self.single);
            self.narrow = Some((Resampler::new(self.in_rate, BASE), sk));
        }
    }

    pub fn reset(&mut self) {
        self.build();
        self.n_in = 0;
        self.next_table = 0;
        self.spotted.clear();
    }

    pub fn set_wide(&mut self, on: bool) {
        if on != self.wide {
            self.wide = on;
            self.build();
        }
    }
    pub fn set_window(&mut self, hz: f64) {
        self.window_hz = hz.clamp(1000.0, (0.45 * self.in_rate).min(10_000.0));
        if !self.wide {
            self.build();
        }
    }
    pub fn set_threshold(&mut self, db: f32) {
        self.thr_db = db.clamp(4.0, 30.0);
        if let Some((_, s)) = self.narrow.as_mut() {
            s.set_threshold(self.thr_db);
        }
        for s in self.slices.iter_mut() {
            s.2.set_threshold(self.thr_db);
        }
    }
    pub fn set_single(&mut self, on: bool) {
        self.single = on;
        if let Some((_, s)) = self.narrow.as_mut() {
            s.set_single(on);
        }
    }
    pub fn set_focus(&mut self, hz: f64) {
        if !hz.is_finite() {
            return;
        }
        if let Some((_, s)) = self.narrow.as_mut() {
            s.set_focus(hz);
        } else if let Some(sl) = self
            .slices
            .iter_mut()
            .min_by(|a, b| (a.3 - hz).abs().total_cmp(&(b.3 - hz).abs()))
        {
            let c = sl.3;
            sl.2.set_focus(hz - c);
        }
    }

    /// All signals (live and kept), by frequency.
    pub fn signals(&self) -> Vec<SignalInfo> {
        let mut v = Vec::new();
        if let Some((_, s)) = self.narrow.as_ref() {
            v = s.signals();
        }
        let n = self.slices.len();
        for (i, sl) in self.slices.iter().enumerate() {
            let edge = if i == 0 || i + 1 == n { 1000.0 } else { 0.0 };
            for s in sl.2.signals() {
                if (s.offset_hz - sl.3).abs() <= SLICE / 2.0 + edge {
                    v.push(s);
                }
            }
        }
        v.sort_by(|a, b| a.offset_hz.total_cmp(&b.offset_hz));
        v
    }

    pub fn focus(&self) -> Option<SignalInfo> {
        let ids: Vec<u32> = self
            .narrow
            .iter()
            .filter_map(|n| n.1.focus_id())
            .chain(self.slices.iter().filter_map(|s| s.2.focus_id()))
            .collect();
        self.signals().into_iter().find(|s| ids.contains(&s.id))
    }

    pub fn level_db(&self) -> f32 {
        self.level_db
    }

    pub fn process(&mut self, x: &[Complex32], ev: &mut Events, tables: &mut Vec<TableOut>) {
        self.buf.clear();
        for &v in x {
            let v = clean(v);
            self.power += v.norm_sqr() as f64;
            self.buf.push(v);
        }
        self.n_power += x.len() as u64;
        self.n_in += x.len() as u64;
        let edge_of = |n: usize, i: usize| if i == 0 || i + 1 == n { 1000.0 } else { 0.0 };
        if let Some((rs, sk)) = self.narrow.as_mut() {
            rs.process(&self.buf, &mut self.buf2);
            sk.process(&self.buf2, ev);
        } else {
            let n = self.slices.len();
            for (i, (mix, rs, sk, c)) in self.slices.iter_mut().enumerate() {
                let mut m = self.buf.clone();
                mix.process_in_place(&mut m);
                rs.process(&m, &mut self.buf2);
                let mut e = Events::default();
                sk.process(&self.buf2, &mut e);
                // a slice reports only its own 12 kHz (the outer ones a little more)
                let lim = SLICE / 2.0 + edge_of(n, i);
                ev.text.append(&mut e.text);
                for (call, mut info) in e.spots {
                    info.offset_hz += *c;
                    if (info.offset_hz - *c).abs() <= lim {
                        ev.spots.push((call, info));
                    }
                }
            }
        }
        // one decode per callsign and signal
        ev.spots.retain(|(call, info)| {
            if self
                .spotted
                .iter()
                .any(|(c, id)| c == call && *id == info.id)
            {
                return false;
            }
            self.spotted.push((call.clone(), info.id));
            if self.spotted.len() > 512 {
                self.spotted.remove(0);
            }
            true
        });
        self.decodes += ev.spots.len() as u64;
        if self.n_in >= self.next_table {
            self.next_table = self.n_in + self.in_rate as u64;
            if self.n_power > 0 {
                self.level_db = db(self.power / self.n_power as f64) as f32;
            }
            self.power = 0.0;
            self.n_power = 0;
            tables.push(self.table());
        }
    }

    fn table(&self) -> TableOut {
        let rows = self
            .signals()
            .into_iter()
            .map(|s| {
                let tail: String = {
                    let c: Vec<char> = s.text.chars().collect();
                    c[c.len().saturating_sub(40)..].iter().collect()
                };
                vec![
                    format!("{:+.0}", s.offset_hz),
                    if s.wpm > 0.0 {
                        format!("{:.0}{}", s.wpm, if s.farnsworth { " F" } else { "" })
                    } else {
                        "-".into()
                    },
                    if s.live {
                        format!("{:.0}", s.snr_db)
                    } else {
                        "".into()
                    },
                    if !s.live {
                        "gone".into()
                    } else if s.key {
                        "key".into()
                    } else if s.locked {
                        "locked".into()
                    } else {
                        "listening".into()
                    },
                    s.chars.to_string(),
                    s.calls.join(" "),
                    tail,
                ]
            })
            .collect();
        TableOut {
            key: "cw-signals".into(),
            title: "CW signals".into(),
            columns: [
                "Offset Hz",
                "WPM",
                "SNR dB",
                "State",
                "Chars",
                "Calls",
                "Text",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        }
    }

    pub fn spot_decode(call: &str, s: &SignalInfo) -> Decode {
        Decode::new(
            super::ID,
            format!("{call} at {:+.0} Hz, {:.0} WPM", s.offset_hz, s.wpm),
        )
        .field("callsign", call)
        .field("offset_hz", format!("{:.0}", s.offset_hz))
        .field("wpm", format!("{:.0}", s.wpm))
        .field("snr_db", format!("{:.0}", s.snr_db))
        .field("signal", &s.channel)
    }
}
