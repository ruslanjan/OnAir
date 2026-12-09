// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! HF chirp sounders (ionosondes, oblique sounders): the sweep detector and the ionogram. Port of
//! core/src/iono/iono_dsp.cpp and iono_dechirp.h.
//!
//! A sounder sweeps 0 .. 30 MHz linearly at a known rate (100, 125, 150, 200 or 500 kHz/s) and starts each sweep at a
//! known offset in its period. Detection: a short Hann FFT (about 3 ms) of the captured span; each strong bin at RF
//! frequency f at time t says "a sweep of rate r passed 0 MHz at t - f / r". Hits of every candidate rate are counted
//! per 10 ms of that start time; a start time that keeps getting hits long enough is a sweep (rounded to the whole
//! second when the timing is locked). Ionogram: the samples are dechirped with the model chirp, so an echo delayed by
//! tau becomes a tone at -r tau; a boxcar decimation and a 256-point FFT over 20 kHz of sweep give the delay profile,
//! accumulated per 50 kHz column (delay 0 .. 10 ms in 0.05 ms bins). Once the period is known the next sweeps are
//! expected and dechirped from the moment they enter the span.

use crate::util::{Fft32, clean};
use num_complex::Complex;
use onair_core::Complex32;
use std::collections::{BTreeMap, HashMap};
use std::f64::consts::PI;

type Cd = Complex<f64>;

/// km/s
pub const C_KM: f64 = 299_792.458;
pub const RATES: [f64; 5] = [100e3, 125e3, 150e3, 200e3, 500e3];
pub const BAND_HZ: f64 = 30e6;
pub const COL_HZ: f64 = 50e3;
pub const COLS: usize = 600;
pub const DELAY_BIN: f64 = 50e-6;
pub const ROWS: usize = 200;
/// The usable span: +-0.45 x the sample rate around the centre.
pub const EDGE: f64 = 0.45;

const M: usize = 256;
const KEY: f64 = 0.01;
const PEAKS: usize = 8;
const THR_DB: f64 = 11.0;
const WIN_LO: f64 = -0.012;
const WIN_HI: f64 = 0.040;
const TIMELINE_MAX: usize = 300;

pub fn group_range_km(delay_s: f64) -> f64 {
    C_KM * delay_s
}
pub fn row_delay(row: usize) -> f64 {
    row as f64 * DELAY_BIN
}

/// A chirp sounder heard at least once.
#[derive(Clone, Debug, Default)]
pub struct Sounder {
    pub id: i32,
    pub rate_hz: f64,
    /// 0 until two sweeps were seen.
    pub period_s: f64,
    pub offset_s: f64,
    pub last_t0: f64,
    pub last_seen: f64,
    pub next_t0: f64,
    pub snr_db: f64,
    pub f_lo_hz: f64,
    pub f_hi_hz: f64,
    pub sweeps: i32,
    pub missed: i32,
    pub active: bool,
}

/// One sweep heard (the timeline).
#[derive(Clone, Copy, Debug, Default)]
pub struct Event {
    pub t0: f64,
    pub sounder: i32,
    pub rate_hz: f64,
    pub f_lo_hz: f64,
    pub f_hi_hz: f64,
    pub snr_db: f64,
    pub predicted: bool,
}

#[derive(Clone, Copy, Default)]
struct Acc {
    count: i32,
    frames: i32,
    last_frame: u64,
    w: f64,
    wtz: f64,
    last: f64,
    snr: f64,
}

struct SounderAcc {
    info: Sounder,
    rate_idx: usize,
    ion: Vec<f64>,
    cnt: Vec<u32>,
    armed_for: f64,
}

struct Sweep {
    rate_idx: usize,
    r: f64,
    t0: f64,
    sounder: Option<usize>,
    predicted: bool,
    confirmed: bool,
    done: bool,
    hits: i32,
    snr_sum: f64,
    f_lo: f64,
    f_hi: f64,
    g_entry: u64,
    g_exit: u64,
    d: usize,
    fd: f64,
    z: Cd,
    w: Cd,
    dw: Cd,
    acc: Cd,
    dc: usize,
    block_g: u64,
    blk: Vec<Complex32>,
    temp: BTreeMap<usize, Vec<f64>>,
}

/// The ionogram of one sounder: ROWS x COLS dB over each column's median (NaN where never swept).
#[derive(Clone, Debug, Default)]
pub struct Ionogram {
    pub db: Vec<f32>,
    pub swept: Vec<bool>,
}

pub struct Processor {
    fs: f64,
    fc: f64,
    origin: f64,
    pub locked: bool,
    pub selected: Option<usize>,
    g: u64,
    n: usize,
    fft: Fft32,
    fft_m: Fft32,
    win: Vec<f32>,
    win_m: Vec<f32>,
    buf: Vec<Complex32>,
    tmp: Vec<Complex32>,
    tmp_m: Vec<Complex32>,
    pw: Vec<f32>,
    scratch: Vec<f32>,
    frame_dur: f64,
    acc: [HashMap<i64, Acc>; 5],
    min_span: [f64; 5],
    min_hits: [i32; 5],
    sweeps: Vec<Sweep>,
    sounders: Vec<SounderAcc>,
    timeline: Vec<Event>,
    covered: Vec<bool>,
    frames: u64,
    hits: u64,
    p_acc: f64,
    p_n: u64,
    power_db: f64,
    retuned: bool,
}

impl Processor {
    /// fs: sample rate; centre: the radio's frequency; origin: the time of the first sample.
    pub fn new(fs: f64, centre: f64, origin: f64) -> Processor {
        let fs = if fs.is_finite() && fs > 1000.0 {
            fs
        } else {
            1e6
        };
        let mut n = 256usize;
        while n < 65536 && (n * 2) as f64 <= fs * 3.2e-3 * 1.414 {
            n *= 2;
        }
        let hann = |n: usize| -> Vec<f32> {
            (0..n)
                .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos()) as f32)
                .collect()
        };
        let frame_dur = n as f64 / fs;
        let mut min_span = [0.0; 5];
        let mut min_hits = [0; 5];
        for i in 0..5 {
            let mut dwell: f64 = 0.0;
            for j in 0..5 {
                if j != i {
                    dwell = dwell.max(5.0 * KEY / (1.0 - RATES[j] / RATES[i]).abs());
                }
            }
            min_span[i] = (2.6 * dwell).max(0.1);
            min_hits[i] = ((0.5 * min_span[i] / frame_dur) as i32).max(12);
        }
        Processor {
            fs,
            fc: if centre.is_finite() { centre } else { 0.0 },
            origin: if origin.is_finite() { origin } else { 0.0 },
            locked: true,
            selected: None,
            g: 0,
            n,
            fft: Fft32::new(n),
            fft_m: Fft32::new(M),
            win: hann(n),
            win_m: hann(M),
            buf: Vec::with_capacity(n),
            tmp: vec![Complex32::default(); n],
            tmp_m: vec![Complex32::default(); M],
            pw: vec![0.0; n],
            scratch: Vec::new(),
            frame_dur,
            acc: Default::default(),
            min_span,
            min_hits,
            sweeps: Vec::new(),
            sounders: Vec::new(),
            timeline: Vec::new(),
            covered: vec![false; COLS],
            frames: 0,
            hits: 0,
            p_acc: 0.0,
            p_n: 0,
            power_db: -200.0,
            retuned: false,
        }
    }

    pub fn set_centre(&mut self, hz: f64) {
        if hz.is_finite() && hz != self.fc {
            self.fc = hz;
            self.retuned = true;
        }
    }
    pub fn centre(&self) -> f64 {
        self.fc
    }
    pub fn rate(&self) -> f64 {
        self.fs
    }
    pub fn now(&self) -> f64 {
        self.origin + self.g as f64 / self.fs
    }
    pub fn detector_fft(&self) -> usize {
        self.n
    }
    pub fn frames(&self) -> u64 {
        self.frames
    }
    pub fn hits(&self) -> u64 {
        self.hits
    }
    pub fn power_db(&self) -> f64 {
        self.power_db
    }
    pub fn span(&self) -> (f64, f64) {
        (
            (self.fc - EDGE * self.fs).max(0.0),
            (self.fc + EDGE * self.fs).min(BAND_HZ),
        )
    }
    pub fn covered(&self) -> &[bool] {
        &self.covered
    }
    pub fn timeline(&self) -> &[Event] {
        &self.timeline
    }
    pub fn active_sweeps(&self) -> usize {
        self.sweeps.iter().filter(|s| s.confirmed).count()
    }
    pub fn clear(&mut self) {
        for a in self.acc.iter_mut() {
            a.clear();
        }
        self.sweeps.clear();
        self.sounders.clear();
        self.timeline.clear();
        self.covered = vec![false; COLS];
    }

    /// The sounders heard, with `active` set.
    pub fn sounders(&self) -> Vec<Sounder> {
        self.sounders
            .iter()
            .enumerate()
            .map(|(k, s)| {
                let mut i = s.info.clone();
                if i.f_hi_hz < i.f_lo_hz {
                    i.f_lo_hz = 0.0;
                    i.f_hi_hz = 0.0;
                }
                i.active = self
                    .sweeps
                    .iter()
                    .any(|w| w.sounder == Some(k) && w.confirmed);
                i
            })
            .collect()
    }

    /// The index of the sounder whose ionogram is shown: the selected one, else the latest heard.
    pub fn shown(&self) -> Option<usize> {
        if let Some(s) = self.selected
            && s < self.sounders.len()
        {
            return Some(s);
        }
        let mut best = None;
        let mut bt = f64::NEG_INFINITY;
        for (k, s) in self.sounders.iter().enumerate() {
            if s.info.last_seen > bt {
                bt = s.info.last_seen;
                best = Some(k);
            }
        }
        best
    }

    pub fn ionogram(&self, k: usize) -> Option<Ionogram> {
        let so = self.sounders.get(k)?;
        let mut db = vec![f32::NAN; ROWS * COLS];
        let mut swept = vec![false; COLS];
        let mut v = vec![0.0; ROWS];
        for c in 0..COLS {
            let n = so.cnt[c];
            if n == 0 {
                continue;
            }
            swept[c] = true;
            for j in 0..ROWS {
                v[j] = so.ion[j * COLS + c] / n as f64;
            }
            let med = crate::util::median(&v, 0.0).max(1e-30);
            for j in 0..ROWS {
                db[j * COLS + c] = (10.0 * (v[j].max(1e-30) / med).log10()) as f32;
            }
        }
        Some(Ionogram { db, swept })
    }

    fn t_abs(&self, rel: f64) -> f64 {
        self.origin + rel
    }

    fn mark_coverage(&mut self) {
        let (lo, hi) = self.span();
        for c in 0..COLS {
            let f = (c as f64 + 0.5) * COL_HZ;
            if f >= lo && f <= hi {
                self.covered[c] = true;
            }
        }
    }

    fn sounder_sweep(&mut self, si: usize, t0abs: f64, snr_db: f64) {
        let now = self.t_abs(self.g as f64 / self.fs);
        let locked = self.locked;
        let s = &mut self.sounders[si].info;
        let d = t0abs - s.last_t0;
        if s.sweeps == 0 || d.abs() >= 0.5 {
            if s.sweeps > 0 && s.period_s <= 0.0 && d >= 2.0 {
                s.period_s = if locked { d.round() } else { d };
            }
            s.sweeps += 1;
            s.last_t0 = t0abs;
        }
        if s.period_s > 0.0 {
            s.offset_s = t0abs.rem_euclid(s.period_s);
        }
        s.snr_db = snr_db;
        s.last_seen = now;
    }

    fn match_sounder(&mut self, ri: usize, t0abs: f64) -> usize {
        for (k, s) in self.sounders.iter().enumerate() {
            if s.rate_idx != ri {
                continue;
            }
            let d = t0abs - s.info.last_t0;
            if d.abs() < 0.5 {
                return k;
            }
            if s.info.period_s > 0.0 {
                let m = (d / s.info.period_s).round();
                if m >= 1.0 && (d - m * s.info.period_s).abs() < 0.5 {
                    return k;
                }
            }
        }
        for (k, s) in self.sounders.iter().enumerate() {
            if s.rate_idx == ri && s.info.period_s <= 0.0 && t0abs - s.info.last_t0 >= 2.0 {
                return k;
            }
        }
        if self.sounders.len() >= 64 {
            // bounded: the oldest heard gives way
            let mut old = 0;
            for k in 1..self.sounders.len() {
                if self.sounders[k].info.last_seen < self.sounders[old].info.last_seen {
                    old = k;
                }
            }
            self.sounders.remove(old);
            for s in self.sweeps.iter_mut() {
                s.sounder = match s.sounder {
                    Some(x) if x == old => None,
                    Some(x) if x > old => Some(x - 1),
                    o => o,
                };
            }
        }
        let id = self.sounders.last().map(|s| s.info.id + 1).unwrap_or(1);
        self.sounders.push(SounderAcc {
            info: Sounder {
                id,
                rate_hz: RATES[ri],
                f_lo_hz: f64::INFINITY,
                f_hi_hz: f64::NEG_INFINITY,
                ..Default::default()
            },
            rate_idx: ri,
            ion: vec![0.0; ROWS * COLS],
            cnt: vec![0; COLS],
            armed_for: f64::NEG_INFINITY,
        });
        self.sounders.len() - 1
    }

    fn open_sweep(
        &mut self,
        ri: usize,
        t0: f64,
        si: Option<usize>,
        predicted: bool,
        hits0: i32,
        snr0: f64,
    ) {
        let r = RATES[ri];
        let (f_ent, f_exit) = self.span();
        if f_exit <= f_ent || self.sweeps.len() >= 32 {
            return;
        }
        let fs = self.fs;
        let d = ((fs / (M as f64 * r * DELAY_BIN)).round() as usize).max(1);
        self.sweeps.push(Sweep {
            rate_idx: ri,
            r,
            t0,
            sounder: si,
            predicted,
            confirmed: !predicted,
            done: false,
            hits: hits0,
            snr_sum: snr0,
            f_lo: f64::INFINITY,
            f_hi: f64::NEG_INFINITY,
            g_entry: (self.g as f64).max(((t0 + f_ent / r) * fs).ceil()) as u64,
            g_exit: (((t0 + f_exit / r) * fs).floor()).max(0.0) as u64,
            d,
            fd: fs / d as f64,
            z: Cd::new(1.0, 0.0),
            w: Cd::new(1.0, 0.0),
            dw: Cd::from_polar(1.0, -2.0 * PI * r / (fs * fs)),
            acc: Cd::default(),
            dc: 0,
            block_g: 0,
            blk: Vec::with_capacity(M),
            temp: BTreeMap::new(),
        });
    }

    fn add_column(so: &mut SounderAcc, col: usize, rows: &[f64], n: f64) {
        for j in 0..ROWS {
            so.ion[j * COLS + col] += rows[j];
        }
        so.cnt[col] = so.cnt[col].saturating_add(n as u32);
    }

    fn block(&mut self, k: usize) {
        let fs = self.fs;
        let s = &mut self.sweeps[k];
        let t = (M * s.d) as f64 / fs;
        let tmid = s.block_g as f64 / fs + t / 2.0;
        let fmid = s.r * (tmid - s.t0);
        let col = (fmid / COL_HZ).floor();
        if !(0.0..COLS as f64).contains(&col) {
            return;
        }
        let col = col as usize;
        for i in 0..M {
            self.tmp_m[i] = s.blk[i] * self.win_m[i];
        }
        self.fft_m.forward(&mut self.tmp_m);
        let mut rows = [0.0f64; ROWS];
        for (j, r) in rows.iter_mut().enumerate() {
            let f = -s.r * row_delay(j);
            let kk = (f * M as f64 / s.fd).round() as i64;
            *r = self.tmp_m[kk.rem_euclid(M as i64) as usize].norm_sqr() as f64;
        }
        s.f_lo = s.f_lo.min(fmid);
        s.f_hi = s.f_hi.max(fmid);
        match (s.confirmed, s.sounder) {
            (true, Some(si)) => Self::add_column(&mut self.sounders[si], col, &rows, 1.0),
            _ => {
                let v = s.temp.entry(col).or_insert_with(|| vec![0.0; ROWS + 1]);
                for j in 0..ROWS {
                    v[j] += rows[j];
                }
                v[ROWS] += 1.0;
            }
        }
    }

    fn confirm(&mut self, k: usize) {
        self.sweeps[k].confirmed = true;
        let Some(si) = self.sweeps[k].sounder else {
            return;
        };
        let temp = std::mem::take(&mut self.sweeps[k].temp);
        for (col, v) in &temp {
            Self::add_column(&mut self.sounders[si], *col, &v[..ROWS], v[ROWS]);
        }
        let s = &self.sweeps[k];
        let snr = 10.0 * (s.snr_sum / s.hits.max(1) as f64).max(1e-9).log10();
        let t0 = self.t_abs(s.t0);
        self.sounder_sweep(si, t0, snr);
    }

    fn run_sweep(&mut self, k: usize, x: &[Complex32], g0: u64) {
        let fs = self.fs;
        let fc = self.fc;
        let m = x.len();
        let mut i = 0usize;
        {
            let s = &self.sweeps[k];
            if g0 + m as u64 <= s.g_entry {
                return;
            }
            if g0 < s.g_entry && s.blk.is_empty() && s.dc == 0 {
                i = (s.g_entry - g0) as usize;
            }
        }
        while i < m {
            let gi = g0 + i as u64;
            let s = &mut self.sweeps[k];
            if s.dc == 0 {
                if s.blk.is_empty() {
                    if gi + (M * s.d) as u64 > s.g_exit {
                        s.done = true;
                        return;
                    }
                    s.block_g = gi;
                }
                let fb = s.r * (gi as f64 / fs - s.t0) - fc;
                s.w = Cd::from_polar(1.0, -2.0 * PI * fb / fs);
                let a = s.z.norm();
                if a > 0.0 && a.is_finite() {
                    s.z /= a;
                } else {
                    s.z = Cd::new(1.0, 0.0);
                }
            }
            let len = (m - i).min(s.d - s.dc);
            for v in &x[i..i + len] {
                s.acc += Cd::new(v.re as f64, v.im as f64) * s.z;
                s.z *= s.w;
                s.w *= s.dw;
            }
            i += len;
            s.dc += len;
            if s.dc == s.d {
                let dd = s.d as f64;
                s.blk.push(Complex32::new(
                    (s.acc.re / dd) as f32,
                    (s.acc.im / dd) as f32,
                ));
                s.acc = Cd::default();
                s.dc = 0;
                if s.blk.len() == M {
                    self.block(k);
                    self.sweeps[k].blk.clear();
                }
            }
        }
    }

    fn end_sweep(&mut self, k: usize) {
        let need = (self.min_hits[self.sweeps[k].rate_idx] / 3).max(6);
        if !self.sweeps[k].confirmed && self.sweeps[k].hits >= need {
            self.confirm(k);
        }
        let s = &self.sweeps[k];
        let Some(si) = s.sounder else { return };
        let so = &mut self.sounders[si].info;
        if !s.confirmed {
            so.missed += 1;
            return;
        }
        let have = s.f_hi >= s.f_lo;
        let e = Event {
            t0: self.origin + s.t0,
            sounder: so.id,
            rate_hz: s.r,
            predicted: s.predicted,
            f_lo_hz: if have { s.f_lo } else { 0.0 },
            f_hi_hz: if have { s.f_hi } else { 0.0 },
            snr_db: 10.0 * (s.snr_sum / s.hits.max(1) as f64).max(1e-9).log10(),
        };
        if have {
            so.f_lo_hz = so.f_lo_hz.min(s.f_lo);
            so.f_hi_hz = so.f_hi_hz.max(s.f_hi);
        }
        so.snr_db = e.snr_db;
        self.timeline.push(e);
        if self.timeline.len() > TIMELINE_MAX {
            self.timeline.remove(0);
        }
    }

    fn promote(&mut self, ri: usize, tz: f64, count: i32, snr_sum: f64) {
        let mut t0abs = self.t_abs(tz);
        if self.locked {
            let rr = t0abs.round();
            t0abs = if (t0abs - rr).abs() < 0.05 {
                rr
            } else {
                t0abs - 0.002
            };
        } else {
            t0abs -= 0.002;
        }
        let t0 = t0abs - self.origin;
        if self
            .sweeps
            .iter()
            .any(|s| s.rate_idx == ri && (s.t0 - t0).abs() < 0.5)
        {
            return;
        }
        let si = self.match_sounder(ri, t0abs);
        self.sounder_sweep(
            si,
            t0abs,
            10.0 * (snr_sum / count.max(1) as f64).max(1e-9).log10(),
        );
        self.open_sweep(ri, t0, Some(si), false, count, snr_sum);
    }

    fn evaluate(&mut self, now: f64) {
        for i in 0..RATES.len() {
            self.acc[i].retain(|_, a| a.last >= now - 1.5);
            let mut best: Option<(i64, Acc)> = None;
            // a deterministic order of the cells
            let mut keys: Vec<i64> = self.acc[i].keys().copied().collect();
            keys.sort_unstable();
            for key in keys {
                if self.acc[i][&key].last < now - 0.1 {
                    continue;
                }
                let mut c = Acc::default();
                for d in -2..=2 {
                    if let Some(a) = self.acc[i].get(&(key + d)) {
                        c.count += a.count;
                        c.frames += a.frames;
                        c.w += a.w;
                        c.wtz += a.wtz;
                        c.snr += a.snr;
                    }
                }
                if c.count >= self.min_hits[i]
                    && c.frames as f64 * self.frame_dur >= self.min_span[i]
                    && best.is_none_or(|b| c.count > b.1.count)
                {
                    best = Some((key, c));
                }
            }
            if let Some((key, b)) = best {
                for d in -3..=3 {
                    self.acc[i].remove(&(key + d));
                }
                if b.w > 0.0 {
                    self.promote(i, b.wtz / b.w, b.count, b.snr);
                }
            }
        }
        let (f_ent, f_exit) = self.span();
        for k in 0..self.sounders.len() {
            let so = &self.sounders[k];
            if so.info.period_s <= 0.0 {
                self.sounders[k].info.next_t0 = 0.0;
                continue;
            }
            let r = RATES[so.rate_idx];
            let p = so.info.period_s;
            let mut next = so.info.last_t0 + p;
            if f_exit > f_ent {
                let behind = (now - (next - self.origin + f_exit / r)) / p;
                if behind > 0.0 {
                    next += (behind.floor() + 1.0).min(1e9) * p;
                }
                while next - self.origin + f_exit / r < now {
                    next += p;
                }
            }
            self.sounders[k].info.next_t0 = next;
            if f_exit <= f_ent || self.sounders[k].armed_for == next {
                continue;
            }
            let t0 = next - self.origin;
            if now >= t0 + f_ent / r - 0.2 && now < t0 + f_exit / r {
                let ri = self.sounders[k].rate_idx;
                let open = self
                    .sweeps
                    .iter()
                    .any(|s| s.rate_idx == ri && (s.t0 - t0).abs() < 0.5);
                self.sounders[k].armed_for = next;
                if !open {
                    self.open_sweep(ri, t0, Some(k), true, 0, 0.0);
                }
            }
        }
    }

    fn frame(&mut self, g_start: u64) {
        let n = self.n;
        let fs = self.fs;
        let tmid = (g_start as f64 + n as f64 / 2.0) / fs;
        for i in 0..n {
            self.tmp[i] = self.buf[i] * self.win[i];
        }
        self.fft.forward(&mut self.tmp);
        for j in 0..n {
            self.pw[j] = self.tmp[(j + n / 2) % n].norm_sqr();
        }
        let half = (EDGE * n as f64) as usize;
        let (lo, hi) = (n / 2 - half, n / 2 + half);
        self.scratch.clear();
        self.scratch.extend((lo..hi).step_by(4).map(|j| self.pw[j]));
        let med = crate::util::median_f32(&self.scratch) as f64;
        let mean = (med / 2f64.ln()).max(1e-30);
        let thr = mean * 10f64.powf(THR_DB / 10.0);
        let mut pk: Vec<(f32, usize)> = Vec::with_capacity(PEAKS);
        for j in lo.max(1)..hi.min(n - 1) {
            let v = self.pw[j];
            if (v as f64) < thr
                || v < self.pw[j - 1]
                || v < self.pw[j + 1]
                || j.abs_diff(n / 2) <= 2
            {
                continue;
            }
            if pk.len() < PEAKS {
                pk.push((v, j));
                continue;
            }
            let mut mi = 0;
            for q in 1..PEAKS {
                if pk[q].0 < pk[mi].0 {
                    mi = q;
                }
            }
            if v > pk[mi].0 {
                pk[mi] = (v, j);
            }
        }
        for &(_, j) in &pk {
            let (a, b, c) = (
                self.pw[j - 1] as f64,
                self.pw[j] as f64,
                self.pw[j + 1] as f64,
            );
            let den = a - 2.0 * b + c;
            let dl = if den != 0.0 {
                (0.5 * (a - c) / den).clamp(-0.5, 0.5)
            } else {
                0.0
            };
            let f = self.fc + (j as f64 + dl - (n / 2) as f64) * fs / n as f64;
            let snr = b / mean;
            let mut taken = false;
            for k in 0..self.sweeps.len() {
                let s = &mut self.sweeps[k];
                let tz = tmid - f / s.r;
                if tz >= s.t0 + WIN_LO && tz <= s.t0 + WIN_HI {
                    s.hits += 1;
                    s.snr_sum += snr;
                    taken = true;
                    let (si, conf, hits, ri) = (s.sounder, s.confirmed, s.hits, s.rate_idx);
                    if let Some(si) = si {
                        self.sounders[si].info.last_seen = self.origin + tmid;
                    }
                    if !conf && hits >= (self.min_hits[ri] / 3).max(6) {
                        self.confirm(k);
                    }
                    break;
                }
            }
            if taken || !(0.0..=BAND_HZ).contains(&f) {
                continue;
            }
            self.hits += 1;
            for i in 0..RATES.len() {
                let tz = tmid - f / RATES[i];
                let key = (tz / KEY).floor() as i64;
                if self.acc[i].len() > 100_000 {
                    continue;
                }
                let ac = self.acc[i].entry(key).or_insert(Acc {
                    last_frame: u64::MAX,
                    ..Default::default()
                });
                ac.count += 1;
                ac.w += b;
                ac.wtz += b * tz;
                ac.snr += snr;
                ac.last = tmid;
                if ac.last_frame != self.frames {
                    ac.last_frame = self.frames;
                    ac.frames += 1;
                }
            }
        }
        self.frames += 1;
        if self.frames.is_multiple_of(16) {
            self.evaluate(tmid);
            self.mark_coverage();
        }
    }

    pub fn feed(&mut self, x: &[Complex32]) {
        if self.retuned {
            self.retuned = false;
            for k in 0..self.sweeps.len() {
                self.end_sweep(k);
            }
            self.sweeps.clear();
            for a in self.acc.iter_mut() {
                a.clear();
            }
        }
        let mut cleaned = Vec::new();
        let mut off = 0;
        while off < x.len() {
            let m = (x.len() - off).min(self.n - self.buf.len());
            cleaned.clear();
            cleaned.extend(x[off..off + m].iter().map(|&v| clean(v)));
            let g0 = self.g;
            for k in 0..self.sweeps.len() {
                self.run_sweep(k, &cleaned, g0);
            }
            for &v in &cleaned {
                self.p_acc += v.norm_sqr() as f64;
                self.p_n += 1;
                self.buf.push(v);
            }
            self.g += m as u64;
            off += m;
            if self.buf.len() == self.n {
                self.frame(self.g - self.n as u64);
                self.buf.clear();
                if self.p_n as f64 >= self.fs / 4.0 {
                    self.power_db = 10.0 * (self.p_acc / self.p_n as f64).max(1e-20).log10();
                    self.p_acc = 0.0;
                    self.p_n = 0;
                }
            }
            let mut k = 0;
            while k < self.sweeps.len() {
                if self.sweeps[k].done {
                    self.end_sweep(k);
                    self.sweeps.remove(k);
                } else {
                    k += 1;
                }
            }
        }
    }
}

/// The ionogram as CSV (frequency MHz, delay ms, group range km, dB), one line per cell with data.
pub fn ionogram_csv(io: &Ionogram) -> String {
    let mut out = String::from("frequency_mhz,delay_ms,group_range_km,db\n");
    if io.db.len() != ROWS * COLS {
        return out;
    }
    for c in 0..COLS {
        if io.swept.get(c) == Some(&false) {
            continue;
        }
        for j in 0..ROWS {
            let v = io.db[j * COLS + c];
            if v.is_nan() {
                continue;
            }
            out += &format!(
                "{:.3},{:.3},{:.1},{:.2}\n",
                (c as f64 + 0.5) * COL_HZ / 1e6,
                row_delay(j) * 1e3,
                group_range_km(row_delay(j)),
                v
            );
        }
    }
    out
}
