// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Ham science event monitors: Schumann resonances, whistlers and tweeks, the Moon echo (EME) test, Radio Jove,
//! e-CALLISTO style solar bursts and the aurora / sporadic-E / TEP beacon event log. One monitor, constructed with the
//! kind; each kind turns the samples into a spectrogram, timed events and a trend. Port of
//! core/src/hamsci/hamsci_evt.cpp (written for OnAir from public descriptions; tested on simulated signals only).

use crate::util::{Cd, PI, db10, fft, median};
use onair_core::Complex32;
use std::collections::VecDeque;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EvtKind {
    Schumann,
    Whistler,
    Eme,
    Jove,
    Callisto,
    Aurora,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct EvtEvent {
    /// Signal time of the start, s.
    pub time_sec: f64,
    pub dur_sec: f64,
    pub kind: String,
    pub freq_hz: f64,
    pub peak_db: f64,
    /// Kind specific: whistler dispersion / echo delay and spread / burst drift and bandwidth / opening width and
    /// flutter.
    pub aux1: f64,
    pub aux2: f64,
    pub note: String,
}

#[derive(Clone, Debug, Default)]
pub struct EvtState {
    pub time_sec: f64,
    pub level_db: f32,
    /// Spectrogram rows (newest last), dB over the background.
    pub rows: VecDeque<Vec<f32>>,
    pub row_sec: f64,
    pub bin_hz: f64,
    pub f0_hz: f64,
    /// One value per minute.
    pub trend: Vec<f32>,
    pub trend2: Vec<f32>,
    pub trend_name: &'static str,
    pub trend2_name: &'static str,
    /// Schumann: the five resonances found (0 where none).
    pub peak_hz: Vec<f32>,
    pub peak_db: Vec<f32>,
    pub peak_q: Vec<f32>,
    pub avg_spec: Vec<f32>,
    pub avg_f0_hz: f64,
    pub avg_bin_hz: f64,
    pub events_total: usize,
    pub tx_freq_hz: f64,
    pub tx_pulses: usize,
    pub info: Vec<String>,
}

struct Pulse {
    r0: u64,
    r1: u64,
    k0: i64,
    tx_p: f64,
    done: bool,
}

pub struct EvtMonitor {
    pub kind: EvtKind,
    rate: f64,
    offset_hz: f64,
    /// Detection threshold over the background, dB (<= 0: the kind's default).
    pub thr_db: f64,
    dec: usize,
    fs: f64,
    nco: f64,
    acc: Cd,
    acc_n: usize,
    real_only: bool,
    y: Vec<Cd>,
    out_n: u64,
    pub st: EvtState,
    fresh: Vec<EvtEvent>,
    next_trend: f64,
    trend_cnt1: usize,
    trend_max: f64,
    trend_sum: f64,
    trend_n: usize,
    // spectra
    n: usize,
    hop: usize,
    win: Vec<f64>,
    wp: f64,
    buf: Vec<Cd>,
    p: Vec<f64>,
    frame: Vec<Cd>,
    row_no: u64,
    row_end: f64,
    // Schumann
    avg: Vec<f64>,
    avg_count: usize,
    hp: f64,
    lp1: f64,
    lp2: f64,
    prev_x: f64,
    blk_e: f64,
    blk_n: usize,
    blk_hist: VecDeque<f64>,
    t_on: bool,
    t_start: f64,
    t_peak: f64,
    t_rows: usize,
    // whistler
    ring: VecDeque<Vec<f32>>,
    floor_p: Vec<f64>,
    ring_base: u64,
    last_whistler_t: f64,
    last_tweek_t: f64,
    next_check: u64,
    bb_hist: VecDeque<f32>,
    sferic_count: usize,
    disp_acc_n: usize,
    disp_acc: Vec<f32>,
    // EME
    pring: VecDeque<Vec<f32>>,
    g_noise: f64,
    g_noise_n: usize,
    pulses: Vec<Pulse>,
    tx_on: bool,
    tx_start: u64,
    tx_bins: Vec<i64>,
    tx_psum: f64,
    tx_pn: usize,
    off_rows: usize,
    // bursts
    bg: Vec<f64>,
    var: Vec<f64>,
    row_pow: Vec<f64>,
    fr: usize,
    row_frames: usize,
    ev_on: bool,
    ev_inactive: usize,
    ev_start: f64,
    ev_peak: f64,
    ev_bw: f64,
    ev_t: Vec<f64>,
    ev_c: Vec<f64>,
    bg_rows: usize,
    minute_level_sum: f64,
    minute_level_n: usize,
    level0: Option<f64>,
    // aurora
    a_on: bool,
    a_hits: usize,
    a_miss: usize,
    a_start: f64,
    a_peak: f64,
    a_snr: Vec<f64>,
    a_width: Vec<f64>,
    a_dop: Vec<f64>,
}

/// Rows kept for the picture.
const SHOW_ROWS: usize = 150;

impl EvtMonitor {
    pub fn new(kind: EvtKind, rate: f64) -> Self {
        EvtMonitor::blank(kind, rate)
    }

    /// The front-end decimation of a kind at an input rate (the generators use it too).
    pub fn decimation(kind: EvtKind, rate: f64) -> usize {
        let target = match kind {
            EvtKind::Schumann => 200.0,
            EvtKind::Whistler => 24_000.0,
            EvtKind::Jove | EvtKind::Callisto => rate,
            _ => 2000.0,
        };
        if rate / target < 1.0 {
            1
        } else {
            ((rate / target + 0.5).floor() as usize).max(1)
        }
    }

    pub fn set_offset(&mut self, hz: f64) {
        self.offset_hz = if hz.is_finite() { hz } else { 0.0 };
    }

    pub fn reset(&mut self) {
        self.reconfigure();
    }

    pub fn take(&mut self) -> Vec<EvtEvent> {
        std::mem::take(&mut self.fresh)
    }

    fn thr(&self, dflt: f64) -> f64 {
        if self.thr_db > 0.0 { self.thr_db } else { dflt }
    }

    fn reconfigure(&mut self) {
        let (off, thr) = (self.offset_hz, self.thr_db);
        *self = EvtMonitor::blank(self.kind, self.rate);
        self.offset_hz = off;
        self.thr_db = thr;
    }

    fn blank(kind: EvtKind, rate: f64) -> Self {
        let rate = if rate.is_finite() && rate > 0.0 {
            rate
        } else {
            1.0
        };
        let mut m = EvtMonitor::raw(kind, rate);
        m.real_only = matches!(kind, EvtKind::Schumann | EvtKind::Whistler);
        m.dec = EvtMonitor::decimation(kind, rate);
        m.fs = rate / m.dec as f64;
        let fs = m.fs;
        match kind {
            EvtKind::Schumann => {
                m.n = 2048;
                m.hop = 1024;
                m.st.row_sec = m.hop as f64 / fs;
                m.st.bin_hz = fs / m.n as f64;
                m.st.trend_name = "fundamental peak, Hz";
                m.st.trend2_name = "fundamental peak, dB over baseline";
            }
            EvtKind::Whistler => {
                m.n = 512;
                m.hop = 128;
                m.st.row_sec = 19.0 * 128.0 / fs;
                m.st.bin_hz = fs / m.n as f64 * 2.0;
                m.st.f0_hz = 500.0;
                m.st.trend_name = "events per minute";
                m.st.trend2_name = "sferics per minute";
            }
            EvtKind::Eme => {
                m.n = 512;
                m.hop = 128;
                m.st.row_sec = m.hop as f64 * 4.0 / fs;
                m.st.bin_hz = fs / m.n as f64 * 2.0;
                m.st.trend_name = "echo level, dB (last in the minute)";
                m.st.trend2_name = "echo delay, s";
            }
            EvtKind::Jove | EvtKind::Callisto => {
                let target_bin = if kind == EvtKind::Jove {
                    31_250.0
                } else {
                    62_500.0
                };
                let mut n = 8;
                while n < 256 && fs / (n * 2) as f64 >= target_bin * 0.7 {
                    n *= 2;
                }
                m.n = n;
                m.hop = n;
                m.st.row_sec = if kind == EvtKind::Jove { 0.1 } else { 0.25 };
                m.st.bin_hz = fs / n as f64;
                m.st.f0_hz = -fs / 2.0;
                m.row_frames = ((m.st.row_sec * fs / n as f64).round() as usize).max(1);
                m.st.trend_name = "background level, dB re first minute";
                m.st.trend2_name = "bursts per minute";
            }
            EvtKind::Aurora => {
                m.n = 1024;
                m.hop = 1024;
                m.st.row_sec = m.hop as f64 / fs;
                m.st.bin_hz = fs / m.n as f64 * 4.0;
                m.st.f0_hz = -fs / 2.0;
                m.st.trend_name = "peak S/N in the minute, dB";
                m.st.trend2_name = "best width, Hz";
            }
        }
        m.win = crate::util::hann(m.n);
        m.wp = m.win.iter().map(|w| w * w).sum();
        m.buf = vec![Cd::new(0.0, 0.0); m.n];
        m.st.level_db = -200.0;
        m
    }

    fn raw(kind: EvtKind, rate: f64) -> Self {
        // the fields, all empty
        EvtMonitor {
            kind,
            rate,
            offset_hz: 0.0,
            thr_db: -1.0,
            dec: 1,
            fs: rate,
            nco: 0.0,
            acc: Cd::new(0.0, 0.0),
            acc_n: 0,
            real_only: false,
            y: Vec::new(),
            out_n: 0,
            st: EvtState::default(),
            fresh: Vec::new(),
            next_trend: 60.0,
            trend_cnt1: 0,
            trend_max: 0.0,
            trend_sum: 0.0,
            trend_n: 0,
            n: 8,
            hop: 8,
            win: Vec::new(),
            wp: 1.0,
            buf: Vec::new(),
            p: Vec::new(),
            frame: Vec::new(),
            row_no: 0,
            row_end: 0.0,
            avg: Vec::new(),
            avg_count: 0,
            hp: 0.0,
            lp1: 0.0,
            lp2: 0.0,
            prev_x: 0.0,
            blk_e: 0.0,
            blk_n: 0,
            blk_hist: VecDeque::new(),
            t_on: false,
            t_start: 0.0,
            t_peak: 0.0,
            t_rows: 0,
            ring: VecDeque::new(),
            floor_p: Vec::new(),
            ring_base: 0,
            last_whistler_t: -100.0,
            last_tweek_t: -100.0,
            next_check: 0,
            bb_hist: VecDeque::new(),
            sferic_count: 0,
            disp_acc_n: 0,
            disp_acc: Vec::new(),
            pring: VecDeque::new(),
            g_noise: 0.0,
            g_noise_n: 0,
            pulses: Vec::new(),
            tx_on: false,
            tx_start: 0,
            tx_bins: Vec::new(),
            tx_psum: 0.0,
            tx_pn: 0,
            off_rows: 0,
            bg: Vec::new(),
            var: Vec::new(),
            row_pow: Vec::new(),
            fr: 0,
            row_frames: 1,
            ev_on: false,
            ev_inactive: 0,
            ev_start: 0.0,
            ev_peak: 0.0,
            ev_bw: 0.0,
            ev_t: Vec::new(),
            ev_c: Vec::new(),
            bg_rows: 0,
            minute_level_sum: 0.0,
            minute_level_n: 0,
            level0: None,
            a_on: false,
            a_hits: 0,
            a_miss: 0,
            a_start: 0.0,
            a_peak: 0.0,
            a_snr: Vec::new(),
            a_width: Vec::new(),
            a_dop: Vec::new(),
        }
    }

    // ------------------------------------------------------------------------------------- shared
    fn emit(&mut self, e: EvtEvent) {
        self.st.events_total += 1;
        if self.fresh.len() < 1000 {
            self.fresh.push(e);
        }
    }

    fn push_trend(&mut self, a: f32, b: f32) {
        self.st.trend.push(a);
        self.st.trend2.push(b);
        if self.st.trend.len() > 1440 {
            self.st.trend.remove(0);
            self.st.trend2.remove(0);
        }
    }

    fn push_row(&mut self, r: Vec<f32>) {
        self.st.rows.push_back(r);
        while self.st.rows.len() > SHOW_ROWS {
            self.st.rows.pop_front();
        }
    }

    fn front(&mut self, x: &[Complex32]) {
        let w = if self.real_only {
            0.0
        } else {
            -2.0 * PI * self.offset_hz / self.rate
        };
        for &v in x {
            let mut v =
                if v.re.is_finite() && v.im.is_finite() && v.re.abs() < 1e15 && v.im.abs() < 1e15 {
                    Cd::new(f64::from(v.re), f64::from(v.im))
                } else {
                    Cd::new(0.0, 0.0)
                };
            if self.real_only {
                v.im = 0.0;
            } else if w != 0.0 {
                self.nco += w;
                if self.nco < -PI {
                    self.nco += 2.0 * PI;
                }
                if self.nco > PI {
                    self.nco -= 2.0 * PI;
                }
                v *= Cd::new(self.nco.cos(), self.nco.sin());
            }
            self.acc += v;
            self.acc_n += 1;
            if self.acc_n >= self.dec {
                self.y.push(self.acc / self.acc_n as f64);
                self.acc = Cd::new(0.0, 0.0);
                self.acc_n = 0;
            }
        }
    }

    pub fn feed(&mut self, x: &[Complex32]) {
        self.front(x);
        match self.kind {
            EvtKind::Schumann => self.run_schumann(),
            _ => self.run_frames(),
        }
        self.st.time_sec = self.out_n as f64 / self.fs;
        while self.st.time_sec >= self.next_trend {
            self.next_trend += 60.0;
            self.minute_end();
        }
    }

    fn run_frames(&mut self) {
        let y = std::mem::take(&mut self.y);
        self.frame.extend_from_slice(&y);
        self.out_n += y.len() as u64;
        self.y = y;
        self.y.clear();
        let mut pos = 0;
        while self.frame.len() - pos >= self.n {
            for i in 0..self.n {
                self.buf[i] = self.frame[pos + i] * self.win[i];
            }
            fft(&mut self.buf);
            self.p.clear();
            let wp = self.wp;
            self.p.extend(self.buf.iter().map(|z| z.norm_sqr() / wp));
            self.row_end =
                (self.out_n as f64 - self.frame.len() as f64 + pos as f64 + self.n as f64)
                    / self.fs;
            pos += self.hop;
            match self.kind {
                EvtKind::Schumann => self.schumann_frame(),
                EvtKind::Whistler => self.whistler_row(),
                EvtKind::Eme => self.eme_row(),
                EvtKind::Jove | EvtKind::Callisto => {
                    let n = self.n;
                    if self.row_pow.len() != n {
                        self.row_pow = vec![0.0; n];
                    }
                    for k in 0..n {
                        self.row_pow[(k + n / 2) % n] += self.p[k];
                    }
                    self.fr += 1;
                    if self.fr >= self.row_frames {
                        self.burst_row();
                        self.fr = 0;
                        self.row_pow.iter_mut().for_each(|v| *v = 0.0);
                    }
                }
                EvtKind::Aurora => self.aurora_row(),
            }
        }
        self.frame.drain(..pos);
    }

    fn minute_end(&mut self) {
        match self.kind {
            EvtKind::Schumann => {
                let a = self.st.peak_hz.first().copied().unwrap_or(0.0);
                let b = self.st.peak_db.first().copied().unwrap_or(0.0);
                self.push_trend(a, b);
            }
            EvtKind::Whistler => {
                let (a, b) = (self.trend_cnt1 as f32, self.sferic_count as f32);
                self.push_trend(a, b);
                self.trend_cnt1 = 0;
                self.sferic_count = 0;
            }
            EvtKind::Eme | EvtKind::Aurora => {
                let (a, b) = if self.trend_n > 0 {
                    (
                        self.trend_max as f32,
                        (self.trend_sum / self.trend_n as f64) as f32,
                    )
                } else {
                    (0.0, 0.0)
                };
                self.push_trend(a, b);
                self.trend_max = 0.0;
                self.trend_sum = 0.0;
                self.trend_n = 0;
            }
            EvtKind::Jove | EvtKind::Callisto => {
                let l = if self.minute_level_n > 0 {
                    self.minute_level_sum / self.minute_level_n as f64
                } else {
                    0.0
                };
                if self.level0.is_none() && self.minute_level_n > 0 {
                    self.level0 = Some(l);
                }
                let b = self.trend_cnt1 as f32;
                self.push_trend((l - self.level0.unwrap_or(0.0)) as f32, b);
                self.trend_cnt1 = 0;
                self.minute_level_sum = 0.0;
                self.minute_level_n = 0;
            }
        }
    }

    // ------------------------------------------------------------------------------------- Schumann
    // Decimated to about 200 Hz, 2048-point spectra (0.1 Hz), a 5 minute average; the five lowest resonances are
    // looked for around 7.83, 14.1, 20.3, 26.3 and 32.5 Hz and count when 2 dB over the median baseline. Transients:
    // a 5 .. 40 Hz band energy in 0.5 s blocks against the median of the last 5 minutes.
    fn run_schumann(&mut self) {
        let fs = self.fs;
        let a_hp = (-2.0 * PI * 5.0 / fs).exp();
        let a_lp = 1.0 - (-2.0 * PI * 40.0 / fs).exp();
        let blk = ((fs * 0.5).round() as usize).max(1);
        let ys = std::mem::take(&mut self.y);
        for (i, v) in ys.iter().enumerate() {
            let xv = v.re;
            self.hp = a_hp * (self.hp + xv - self.prev_x);
            self.prev_x = xv;
            self.lp1 += a_lp * (self.hp - self.lp1);
            self.lp2 += a_lp * (self.lp1 - self.lp2);
            self.blk_e += self.lp2 * self.lp2;
            self.blk_n += 1;
            if self.blk_n >= blk {
                let e = self.blk_e / self.blk_n as f64;
                self.blk_e = 0.0;
                self.blk_n = 0;
                let ready = self.blk_hist.len() >= 60;
                let med = if ready {
                    median(self.blk_hist.make_contiguous())
                } else {
                    0.0
                };
                let dbv = if ready { db10(e / med.max(1e-30)) } else { 0.0 };
                let t = (self.out_n + i as u64) as f64 / fs;
                if ready && dbv >= self.thr(8.0) {
                    if !self.t_on {
                        self.t_on = true;
                        self.t_start = t - 0.5;
                        self.t_peak = dbv;
                        self.t_rows = 0;
                    }
                    self.t_peak = self.t_peak.max(dbv);
                    self.t_rows += 1;
                } else if self.t_on {
                    let ev = EvtEvent {
                        time_sec: self.t_start,
                        dur_sec: self.t_rows as f64 * 0.5,
                        kind: "transient".into(),
                        peak_db: self.t_peak,
                        note: "ELF transient in 5 - 40 Hz".into(),
                        ..EvtEvent::default()
                    };
                    self.emit(ev);
                    self.t_on = false;
                }
                if !self.t_on {
                    self.blk_hist.push_back(e);
                    if self.blk_hist.len() > 600 {
                        self.blk_hist.pop_front();
                    }
                }
                self.st.level_db = db10(e) as f32;
            }
        }
        self.y = ys;
        self.run_frames();
    }

    fn schumann_frame(&mut self) {
        const MODE: [f64; 5] = [7.83, 14.1, 20.3, 26.3, 32.5];
        let h = self.n / 2;
        if self.avg.is_empty() {
            self.avg = vec![0.0; h];
        }
        self.avg_count += 1;
        let alpha = (1.0 / self.avg_count as f64).max(self.st.row_sec / 300.0);
        for k in 0..h {
            self.avg[k] += alpha * (self.p[k] - self.avg[k]);
        }
        let bh = self.fs / self.n as f64;
        let k_lo = ((3.0 / bh) as usize).max(1);
        let k_hi = (h - 1).min((60.0 / bh) as usize);
        if k_hi <= k_lo + 4 {
            return;
        }
        let w_half = (5.0 / bh) as usize;
        let mut base = vec![1.0; k_hi + 1];
        for k in k_lo..=k_hi {
            let a = k.saturating_sub(w_half);
            let b = h.min(k + w_half + 1);
            base[k] = median(&self.avg[a..b]).max(1e-30);
        }
        let k_end = k_hi.min((45.0 / bh) as usize);
        let mut row = Vec::new();
        let mut k = k_lo;
        while k + 3 <= k_end {
            let mut m = 0f64;
            for j in 0..4 {
                m = m.max(self.p[k + j] / base[k + j]);
            }
            row.push(db10(m) as f32);
            k += 4;
        }
        self.st.f0_hz = k_lo as f64 * bh;
        self.st.bin_hz = bh * 4.0;
        self.push_row(row);
        self.st.avg_spec = (k_lo..=k_end)
            .map(|k| db10(self.avg[k] / base[k]) as f32)
            .collect();
        self.st.avg_f0_hz = k_lo as f64 * bh;
        self.st.avg_bin_hz = bh;
        if (self.avg_count as f64) * self.st.row_sec < 60.0 {
            return;
        }
        self.st.peak_hz = vec![0.0; 5];
        self.st.peak_db = vec![0.0; 5];
        self.st.peak_q = vec![0.0; 5];
        let mut found = 0;
        for (m, &fm) in MODE.iter().enumerate() {
            let a = ((fm - 1.6) / bh).max(1.0) as usize;
            let b = k_hi.min(((fm + 1.6) / bh) as usize);
            if b <= a {
                continue;
            }
            let (mut kb, mut best) = (a, 0.0);
            for k in a..=b {
                let r = self.avg[k] / base[k];
                if r > best {
                    best = r;
                    kb = k;
                }
            }
            if db10(best) < 2.0 {
                continue;
            }
            let mut f = kb as f64 * bh;
            if kb > 1 && kb + 1 < h && kb < k_hi {
                let l0 = (self.avg[kb - 1] / base[kb - 1]).ln();
                let l1 = best.ln();
                let l2 = (self.avg[kb + 1] / base[kb + 1]).ln();
                let d = l0 - 2.0 * l1 + l2;
                if d < 0.0 {
                    f += (0.5 * (l0 - l2) / d).clamp(-0.5, 0.5) * bh;
                }
            }
            let half = 1.0 + (best - 1.0) / 2.0;
            let (mut lo, mut hi) = (kb, kb);
            while lo > a && self.avg[lo] / base[lo] > half {
                lo -= 1;
            }
            while hi < b && self.avg[hi] / base[hi] > half {
                hi += 1;
            }
            let w = bh.max((hi - lo) as f64 * bh);
            self.st.peak_hz[m] = f as f32;
            self.st.peak_db[m] = db10(best) as f32;
            self.st.peak_q[m] = (f / w) as f32;
            found += 1;
        }
        self.st.info.clear();
        self.st
            .info
            .push(format!("{found} of 5 resonance peaks found"));
        if self.st.peak_hz[0] > 0.0 {
            self.st.info.push(format!(
                "fundamental {:.2} Hz, {:.1} dB over the baseline",
                self.st.peak_hz[0], self.st.peak_db[0]
            ));
        }
    }

    // ------------------------------------------------------------------------------------- whistler and tweek
    // Spectrogram of the audio (512 points, 128 hop), per-bin noise floor. Tweeks: after a broadband impulse, a narrow
    // ridge near n x 1.8 kHz. Whistlers: a descending tone t = t0 + D / sqrt(f), found by a path sum over D and t0.
    fn whistler_row(&mut self) {
        let n = self.n;
        let h = n / 2 + 1;
        let fs = self.fs;
        let hop_sec = self.hop as f64 / fs;
        if self.floor_p.is_empty() {
            self.floor_p = vec![0.0; h];
        }
        let abs_row = self.ring_base + self.ring.len() as u64;
        let init = abs_row < 200;
        let mut d = vec![0f32; h];
        for k in 0..h {
            let pk = self.p[k];
            if init {
                self.floor_p[k] += (pk - self.floor_p[k]) / (abs_row as f64 + 1.0);
            } else {
                self.floor_p[k] +=
                    (pk.min(3.0 * self.floor_p[k]) - self.floor_p[k]) * (hop_sec / 20.0);
            }
            d[k] = db10(pk / self.floor_p[k].max(1e-30)).clamp(-10.0, 40.0) as f32;
        }
        let bh = fs / n as f64;
        let ka = (1000.0 / bh) as usize;
        let kb = (h - 1).min((10_000.0 / bh) as usize);
        let tot: f64 = d[ka..=kb].iter().map(|&v| f64::from(v.max(0.0))).sum();
        self.bb_hist.push_back((tot / (kb - ka + 1) as f64) as f32);
        // display row: max over 19 hops, 0.5 .. 10 kHz, bins grouped by 2
        if self.disp_acc.len() != h {
            self.disp_acc = vec![-10.0; h];
        }
        for k in 0..h {
            self.disp_acc[k] = self.disp_acc[k].max(d[k]);
        }
        self.ring.push_back(d);
        let keep = (4.0 / hop_sec) as usize;
        while self.ring.len() > keep {
            self.ring.pop_front();
            self.bb_hist.pop_front();
            self.ring_base += 1;
        }
        self.disp_acc_n += 1;
        if self.disp_acc_n >= 19 {
            let k0 = (500.0 / bh) as usize;
            let mut row = Vec::new();
            let mut k = k0;
            while k < kb {
                row.push(self.disp_acc[k].max(self.disp_acc[k + 1]));
                k += 2;
            }
            self.push_row(row);
            self.disp_acc = vec![-10.0; h];
            self.disp_acc_n = 0;
            self.st.f0_hz = k0 as f64 * bh;
        }
        self.st.level_db = db10(self.p[ka]) as f32;
        if abs_row < 400 {
            return;
        }
        let cur = abs_row;
        if self.next_check < 250 {
            self.next_check = 250;
        }
        let tail = 18u64;
        while self.next_check + tail <= cur {
            let r = self.next_check;
            self.next_check += 1;
            if r < self.ring_base + 10 || r + 10 > self.ring_base + self.ring.len() as u64 {
                continue;
            }
            self.tweek_check(r);
        }
        if abs_row.is_multiple_of(94) && self.ring.len() >= (3.0 / hop_sec) as usize {
            self.whistler_search();
        }
    }

    fn bb_at(&self, r: u64) -> f32 {
        self.bb_hist[(r - self.ring_base) as usize]
    }

    fn tweek_check(&mut self, r: u64) {
        let fs = self.fs;
        let n = self.n;
        let bh = fs / n as f64;
        let hop_sec = self.hop as f64 / fs;
        let c = self.bb_at(r);
        if c < 5.0 {
            return;
        }
        for j in -8i64..=8 {
            let rr = (r as i64 + j) as u64;
            let v = self.bb_at(rr);
            if v > c || (v == c && j < 0) {
                return;
            }
        }
        self.sferic_count += 1;
        let t = r as f64 * hop_sec;
        if t - self.last_tweek_t < 0.12 {
            return;
        }
        let h = n / 2 + 1;
        let mut m = vec![0f64; h];
        let mut m_late = vec![0f64; h];
        for j in 3..=9u64 {
            let row = &self.ring[(r + j - self.ring_base) as usize];
            for k in 0..h {
                m[k] += f64::from(row[k]) / 7.0;
                if j >= 7 {
                    m_late[k] += f64::from(row[k]) / 3.0;
                }
            }
        }
        let ka = (1200.0 / bh) as usize;
        let kb = (h - 3).min((5000.0 / bh) as usize);
        let (mut kp, mut mp) = (ka, -100.0);
        for k in ka..=kb {
            let v = (m[k - 1] + m[k] + m[k + 1]) / 3.0;
            if v > mp {
                mp = v;
                kp = k;
            }
        }
        let fp = kp as f64 * bh;
        if mp < 6.0 {
            return;
        }
        let n1 = (1400.0..=2300.0).contains(&fp);
        let n2 = (3100.0..=4600.0).contains(&fp);
        if !n1 && !n2 {
            return;
        }
        let dk = (600.0 / bh) as usize;
        let side = (if kp > dk { m[kp - dk] } else { 0.0 }).max(if kp + dk < h {
            m[kp + dk]
        } else {
            0.0
        });
        let (mut hi, mut hn) = (0.0, 0);
        for k in (6000.0 / bh) as usize..h.min((9000.0 / bh) as usize) {
            hi += m[k];
            hn += 1;
        }
        if mp - side < 4.0 || (hn > 0 && hi / hn as f64 > 4.0) {
            return;
        }
        let mut kl = ka;
        let mut b = -100.0;
        for k in ka..=kb {
            if m_late[k] > b {
                b = m_late[k];
                kl = k;
            }
        }
        self.last_tweek_t = t;
        let mode = if n1 { 1 } else { 2 };
        let f = kl as f64 * bh;
        let ev = EvtEvent {
            time_sec: t,
            dur_sec: 0.04,
            kind: "tweek".into(),
            freq_hz: f,
            peak_db: mp,
            aux1: f64::from(mode),
            note: format!(
                "ridge settles near {f:.0} Hz (mode {mode}, cut-off about {mode} x 1.8 kHz)"
            ),
            ..EvtEvent::default()
        };
        self.emit(ev);
        self.trend_cnt1 += 1;
    }

    fn whistler_search(&mut self) {
        let fs = self.fs;
        let n = self.n;
        let bh = fs / n as f64;
        let hop_sec = self.hop as f64 / fs;
        let h = n / 2 + 1;
        let rows = self.ring.len();
        if rows < 100 {
            return;
        }
        let mut kf = Vec::new();
        let mut f = 1500.0;
        while f <= 9000.0 {
            let k = (f / bh) as usize;
            if k < h {
                kf.push(k);
            }
            f += 3.0 * bh;
        }
        if kf.is_empty() {
            return;
        }
        let ref_f: f64 = 4000.0;
        let isr = 1.0 / ref_f.sqrt();
        let (mut best_s, mut best_d, mut best_t, mut best_fr) = (0.0, 0.0, 0.0, 0.0);
        let max_end = rows as i64 - 1;
        let mut ds = 10.0;
        while ds <= 300.0 {
            let off: Vec<i64> = kf
                .iter()
                .map(|&k| (ds * (1.0 / (k as f64 * bh).sqrt() - isr) / hop_sec).round() as i64)
                .collect();
            let off_min = *off.iter().min().unwrap_or(&0);
            let off_max = *off.iter().max().unwrap_or(&0);
            let mut t4 = -off_min;
            while t4 + off_max <= max_end - 4 {
                let mut s = 0.0;
                let mut hit = 0;
                for (i, &k) in kf.iter().enumerate() {
                    let v = self.ring[(t4 + off[i]) as usize][k];
                    s += f64::from(v.clamp(0.0, 15.0));
                    if v > 4.0 {
                        hit += 1;
                    }
                }
                s /= kf.len() as f64;
                if (hit as f64) >= 0.75 * kf.len() as f64 && s > best_s {
                    best_s = s;
                    best_d = ds;
                    best_t = (self.ring_base as i64 + t4) as f64 * hop_sec;
                    best_fr = hit as f64 / kf.len() as f64;
                }
                t4 += 1;
            }
            ds *= 1.07;
        }
        if best_s < self.thr(6.0) || best_t - self.last_whistler_t < 1.5 {
            return;
        }
        self.last_whistler_t = best_t;
        let ev = EvtEvent {
            time_sec: best_t,
            dur_sec: best_d * (1.0 / 1500f64.sqrt() - 1.0 / 9000f64.sqrt()),
            kind: "whistler".into(),
            freq_hz: ref_f,
            peak_db: best_s,
            aux1: best_d,
            note: format!(
                "D = {best_d:.0} s sqrt(Hz), {:.0} % of the path above 4 dB, time given at 4 kHz",
                best_fr * 100.0
            ),
            ..EvtEvent::default()
        };
        self.emit(ev);
        self.trend_cnt1 += 1;
    }

    // ------------------------------------------------------------------------------------- Moon echo
    // Finds the strong keyed carrier of your own transmission and looks 2.3 .. 2.85 s after each pulse for a weaker
    // copy of the same length within +-500 Hz; the echo must stand out against the same search at control delays.
    fn eme_row(&mut self) {
        let n = self.n;
        let fs = self.fs;
        let hop_sec = self.hop as f64 / fs;
        let abs_row = self.row_no;
        self.row_no += 1;
        let (mut kmax, mut pmax) = (0usize, 0.0);
        for k in 0..n {
            if self.p[k] > pmax {
                pmax = self.p[k];
                kmax = k;
            }
        }
        let med = median(&self.p) / 0.693;
        if self.g_noise_n < 60 {
            self.g_noise += (med - self.g_noise) / (self.g_noise_n + 1) as f64;
            self.g_noise_n += 1;
        } else if !self.tx_on {
            self.g_noise += (med - self.g_noise) * (hop_sec / 30.0);
        }
        self.pring
            .push_back(self.p.iter().map(|&v| v as f32).collect());
        let keep = (24.0 / hop_sec) as usize;
        while self.pring.len() > keep {
            self.pring.pop_front();
            self.ring_base += 1;
        }
        self.st.level_db = db10(med) as f32;
        let on = self.g_noise_n >= 60 && pmax > self.g_noise * 10f64.powf(2.5);
        if on {
            if !self.tx_on {
                self.tx_on = true;
                self.tx_start = abs_row;
                self.tx_bins.clear();
                self.tx_psum = 0.0;
                self.tx_pn = 0;
            }
            if self.tx_bins.len() < 100_000 {
                self.tx_bins.push(kmax as i64);
            }
            self.tx_psum += pmax;
            self.tx_pn += 1;
            self.off_rows = 0;
        } else if self.tx_on {
            self.off_rows += 1;
            if self.off_rows >= 3 {
                self.tx_on = false;
                let r1 = abs_row - 2;
                if (r1 - self.tx_start) as f64 * hop_sec >= 0.5 {
                    let mut b = self.tx_bins.clone();
                    b.sort_unstable();
                    let k0 = b[b.len() / 2];
                    let p = Pulse {
                        r0: self.tx_start,
                        r1,
                        k0,
                        tx_p: self.tx_psum / self.tx_pn.max(1) as f64,
                        done: false,
                    };
                    self.st.tx_pulses += 1;
                    self.st.tx_freq_hz = (if k0 < n as i64 / 2 { k0 } else { k0 - n as i64 })
                        as f64
                        * (fs / n as f64);
                    self.pulses.push(p);
                }
            }
        }
        for i in 0..self.pulses.len() {
            let p = &self.pulses[i];
            if p.done {
                continue;
            }
            if ((abs_row - p.r0) as f64) * hop_sec < 3.9 + 2.0 * (p.r1 - p.r0 + 1) as f64 * hop_sec
            {
                continue;
            }
            self.pulses[i].done = true;
            self.eme_search(i);
        }
        while self
            .pulses
            .first()
            .is_some_and(|p| p.done && p.r0 < self.ring_base)
            || self.pulses.len() > 64
        {
            self.pulses.remove(0);
        }
        self.st.info.clear();
        if self.st.tx_pulses == 0 {
            self.st
                .info
                .push("no keyed strong carrier yet: send a pulse of 1 s or more".into());
        } else {
            self.st.info.push(format!(
                "own carrier {:+.1} Hz, {} pulses seen, {} echoes",
                self.st.tx_freq_hz, self.st.tx_pulses, self.st.events_total
            ));
        }
        self.disp_acc_n += 1;
        if self.disp_acc_n >= 4 {
            self.disp_acc_n = 0;
            let kc = self.pulses.last().map(|p| p.k0).unwrap_or(0);
            let half = (500.0 / (fs / n as f64)) as i64;
            let nn = n as i64;
            let mut r = Vec::new();
            let mut j = -half;
            while j < half {
                let k1 = (kc + j).rem_euclid(nn) as usize;
                let k2 = (kc + j + 1).rem_euclid(nn) as usize;
                r.push(db10(self.p[k1].max(self.p[k2]) / self.g_noise.max(1e-30)) as f32);
                j += 2;
            }
            self.st.f0_hz = -500.0;
            self.push_row(r);
        }
    }

    fn score_at(&self, r_start: u64, len: usize, kd: i64) -> f64 {
        let nn = self.n as i64;
        let mut s = 0.0;
        for j in 0..len as u64 {
            let row = &self.pring[(r_start + j - self.ring_base) as usize];
            for d in -1..=1 {
                s += f64::from(row[(kd + d).rem_euclid(nn) as usize]);
            }
        }
        s / (3.0 * len as f64)
    }

    fn overlaps_tx(&self, a: u64, len: usize) -> bool {
        let b = a + len as u64;
        self.pulses.iter().any(|q| q.r0 <= b && q.r1 + 1 >= a) || (self.tx_on && self.tx_start <= b)
    }

    fn eme_search(&mut self, pi: usize) {
        let fs = self.fs;
        let n = self.n;
        let hop_sec = self.hop as f64 / fs;
        let (r0, r1, k0, tx_p) = {
            let p = &self.pulses[pi];
            (p.r0, p.r1, p.k0, p.tx_p)
        };
        let len = 2usize.max((r1 - r0 + 1) as usize).saturating_sub(2).max(2);
        let half = (500.0 / (fs / n as f64)) as i64;
        let row_of = |tau: f64| r0 + (tau / hop_sec).round() as u64;
        let ok_range = |s: &Self, tau: f64| {
            let a = row_of(tau);
            a >= s.ring_base && a + (len as u64) < s.ring_base + s.pring.len() as u64
        };
        let c0 = 3.15 + len as f64 * hop_sec;
        if !ok_range(self, 2.3) || !ok_range(self, c0 + 0.6) {
            return;
        }
        let mut ctrl = Vec::new();
        let mut tau = c0;
        while tau <= c0 + 0.6 {
            if ok_range(self, tau) {
                let a = row_of(tau);
                if !self.overlaps_tx(a, len) {
                    let mut kd = -half;
                    while kd <= half {
                        ctrl.push(self.score_at(a, len, k0 + kd));
                        kd += 3;
                    }
                }
            }
            tau += hop_sec;
        }
        if ctrl.len() < 20 {
            return;
        }
        let mean = ctrl.iter().sum::<f64>() / ctrl.len() as f64;
        let sd =
            (ctrl.iter().map(|c| (c - mean) * (c - mean)).sum::<f64>() / ctrl.len() as f64).sqrt();
        let (mut best, mut best_tau, mut best_kd) = (0.0, 0.0, 0i64);
        let mut tau = 2.3;
        while tau <= 2.85 {
            if ok_range(self, tau) {
                let a = row_of(tau);
                if !self.overlaps_tx(a, len) {
                    for kd in -half..=half {
                        let sc = self.score_at(a, len, k0 + kd);
                        if sc > best {
                            best = sc;
                            best_tau = tau;
                            best_kd = kd;
                        }
                    }
                }
            }
            tau += hop_sec;
        }
        let z = (best - mean) / sd.max(1e-30);
        if z < self.thr(6.0) {
            return;
        }
        let mut tau = best_tau;
        {
            let s_at = |t: f64| {
                if ok_range(self, t) {
                    self.score_at(row_of(t), len, k0 + best_kd)
                } else {
                    best
                }
            };
            let s0 = s_at(best_tau - hop_sec);
            let s2 = s_at(best_tau + hop_sec);
            let dd = s0 - 2.0 * best + s2;
            if dd < 0.0 {
                tau += (0.5 * (s0 - s2) / dd).clamp(-0.5, 0.5) * hop_sec;
            }
        }
        let a = row_of(best_tau);
        let (mut lo, mut hi) = (best_kd, best_kd);
        while lo > -half && self.score_at(a, len, k0 + lo - 1) - mean > 0.5 * (best - mean) {
            lo -= 1;
        }
        while hi < half && self.score_at(a, len, k0 + hi + 1) - mean > 0.5 * (best - mean) {
            hi += 1;
        }
        let bin = fs / n as f64;
        let freq = best_kd as f64 * bin;
        let width = (hi - lo + 1) as f64 * bin;
        let ev = EvtEvent {
            time_sec: r0 as f64 * hop_sec,
            dur_sec: len as f64 * hop_sec,
            kind: "echo".into(),
            freq_hz: freq,
            peak_db: db10(best / mean.max(1e-30)),
            aux1: tau,
            aux2: width,
            note: format!(
                "delay {tau:.3} s, Doppler {freq:+.1} Hz, {:.1} dB below your carrier, {z:.1} sigma over the control delays, width at half height {width:.0} Hz",
                db10(tx_p / best.max(1e-30))
            ),
        };
        self.trend_max = self.trend_max.max(ev.peak_db);
        self.trend_sum += tau;
        self.trend_n += 1;
        self.emit(ev);
    }

    // ------------------------------------------------------------------------------------- Jove / CALLISTO
    // A fast spectrogram of the whole capture, a per-bin background (20 s memory, quiet rows only) with its own
    // spread; a burst is a run of rows with many bins above it (half the band for Jove, two bins for CALLISTO).
    fn burst_row(&mut self) {
        let n = self.n;
        let t = self.row_end - self.st.row_sec;
        let fr = self.fr.max(1) as f64;
        let d: Vec<f64> = self.row_pow.iter().map(|&v| db10(v / fr)).collect();
        let tot: f64 = self.row_pow.iter().map(|&v| v / fr).sum();
        let lvl = db10(tot / n as f64);
        self.st.level_db = lvl as f32;
        self.minute_level_sum += lvl;
        self.minute_level_n += 1;
        if self.bg.len() != n {
            self.bg = d.clone();
            self.var = vec![0.04; n];
            self.bg_rows = 1;
        }
        let a_bg = (1.0 / (self.bg_rows + 1) as f64).max(self.st.row_sec / 20.0);
        let thr_bin = self.thr(1.0);
        let mut row = vec![0f32; n];
        let (mut cnt, mut sum_e, mut cw, mut cs) = (0usize, 0.0, 0.0, 0.0);
        for k in 0..n {
            let e = d[k] - self.bg[k];
            let x = self.bg_rows >= 20 && e > thr_bin.max(5.0 * self.var[k].sqrt());
            row[k] = e.clamp(-5.0, 30.0) as f32;
            if x {
                cnt += 1;
                sum_e += e;
                cw += e * k as f64;
                cs += e;
            }
        }
        self.push_row(row);
        let active = if self.kind == EvtKind::Jove {
            cnt >= n / 2
        } else {
            cnt >= 2
        };
        if !active && !self.ev_on {
            for k in 0..n {
                let e = d[k] - self.bg[k];
                self.bg[k] += a_bg * e;
                self.var[k] += a_bg * (e * e - self.var[k]);
                self.var[k] = self.var[k].max(0.0025);
            }
            self.bg_rows += 1;
        }
        if active {
            if !self.ev_on {
                self.ev_on = true;
                self.ev_start = t;
                self.ev_peak = 0.0;
                self.ev_bw = 0.0;
                self.ev_t.clear();
                self.ev_c.clear();
            }
            self.ev_inactive = 0;
            self.ev_peak = self.ev_peak.max(sum_e / cnt as f64);
            self.ev_bw = self.ev_bw.max(cnt as f64 * self.st.bin_hz);
            if self.ev_t.len() < 100_000 {
                self.ev_t.push(t);
                self.ev_c
                    .push(self.st.f0_hz + (cw / cs.max(1e-9) + 0.5) * self.st.bin_hz);
            }
        } else if self.ev_on {
            self.ev_inactive += 1;
            if self.ev_inactive >= 2 {
                self.ev_on = false;
                self.finish_burst();
            }
        }
        self.st.info.clear();
        self.st.info.push(format!(
            "{n} bins of {:.1} kHz, rows of {:.2} s",
            self.st.bin_hz / 1e3,
            self.st.row_sec
        ));
    }

    fn finish_burst(&mut self) {
        let dur = self
            .st
            .row_sec
            .max(match (self.ev_t.first(), self.ev_t.last()) {
                (Some(a), Some(b)) => b - a + self.st.row_sec,
                _ => 0.0,
            });
        let mut slope = 0.0;
        let m = self.ev_t.len();
        if m >= 4 {
            let mt = self.ev_t.iter().sum::<f64>() / m as f64;
            let mc = self.ev_c.iter().sum::<f64>() / m as f64;
            let sxx: f64 = self.ev_t.iter().map(|t| (t - mt) * (t - mt)).sum();
            let sxy: f64 = self
                .ev_t
                .iter()
                .zip(&self.ev_c)
                .map(|(t, c)| (t - mt) * (c - mc))
                .sum();
            if sxx > 0.0 {
                slope = sxy / sxx;
            }
        }
        let drift = m >= 4 && slope.abs() * dur >= 2.0 * self.st.bin_hz;
        let (kind, note) = if self.kind == EvtKind::Jove {
            (
                "burst",
                format!(
                    "{}, {:.1} MHz of the band, {dur:.2} s",
                    if dur < 1.0 {
                        "short (under 1 s)"
                    } else {
                        "long (1 s or more)"
                    },
                    self.ev_bw / 1e6
                ),
            )
        } else if drift {
            (
                "drifting burst",
                format!(
                    "drift {:+.2} MHz/s, {:.1} MHz wide",
                    slope / 1e6,
                    self.ev_bw / 1e6
                ),
            )
        } else {
            (
                "burst",
                format!("no resolved drift, {:.2} MHz wide", self.ev_bw / 1e6),
            )
        };
        let ev = EvtEvent {
            time_sec: self.ev_start,
            dur_sec: dur,
            kind: kind.into(),
            freq_hz: self.ev_c.first().copied().unwrap_or(0.0),
            peak_db: self.ev_peak,
            aux1: slope,
            aux2: self.ev_bw,
            note,
        };
        self.emit(ev);
        self.trend_cnt1 += 1;
    }

    // ------------------------------------------------------------------------------------- beacons
    // Every row the spectrum is searched with sliding windows of 5 .. 155 bins for the most significant excess over
    // the median noise; an opening needs four significant rows in a row and ends after ten seconds without.
    fn aurora_row(&mut self) {
        let n = self.n;
        let fs = self.fs;
        let bh = fs / n as f64;
        let t = self.row_end - n as f64 / fs;
        let mut q = vec![0f64; n];
        for k in 0..n {
            q[(k + n / 2) % n] = self.p[k];
        }
        let nm = (median(&q) / 0.693).max(1e-30);
        self.st.level_db = db10(nm) as f32;
        let mut pre = vec![0f64; n + 1];
        for k in 0..n {
            pre[k + 1] = pre[k] + q[k];
        }
        const W: [usize; 5] = [5, 13, 31, 77, 155];
        let best_of = |w: usize| -> (f64, f64, f64) {
            let (mut zb, mut cb, mut eb) = (-1e9, 0.0, 0.0);
            let mut c = 0;
            while c + w <= n {
                let s = pre[c + w] - pre[c];
                let z = (s - w as f64 * nm) / (nm * (w as f64).sqrt());
                if z > zb {
                    zb = z;
                    cb = c as f64 + w as f64 / 2.0;
                    eb = s - w as f64 * nm;
                }
                c += (w / 4).max(1);
            }
            (zb, cb, eb)
        };
        let per: Vec<(f64, f64, f64)> = W.iter().map(|&w| best_of(w)).collect();
        let mut bi = 0;
        for i in 1..W.len() {
            if per[i].0 > per[bi].0 {
                bi = i;
            }
        }
        let best_z = per[bi].0;
        let (mut best_w, mut best_c, mut best_ex) = (W[bi], per[bi].1, per[bi].2);
        if let Some(i) = (0..W.len()).find(|&i| per[i].0 >= 0.85 * best_z && per[i].0 > 0.0) {
            best_w = W[i];
            best_c = per[i].1;
            best_ex = per[i].2;
        }
        let snr = if best_ex > 0.0 {
            db10(best_ex / nm)
        } else {
            -10.0
        };
        let thr = self.thr(12.0);
        let mut width = best_w as f64 * bh;
        {
            let lo = (best_c as i64 - 100).max(0) as usize;
            let hi = ((best_c as i64 + 100).min(n as i64 - 1)).max(0) as usize;
            let (mut sw, mut sx, mut sxx) = (0.0, 0.0, 0.0);
            for k in lo..=hi {
                let wv = (q[k] - 4.0 * nm).max(0.0);
                sw += wv;
                sx += wv * k as f64;
                sxx += wv * (k * k) as f64;
            }
            if sw > 0.0 {
                let mu = sx / sw;
                let var = (sxx / sw - mu * mu).max(0.0);
                width = width.max(2.355 * var.sqrt() * bh);
            }
        }
        let dop = (best_c - n as f64 / 2.0) * bh;
        let mut row = Vec::with_capacity(n / 4);
        for k in (0..n.saturating_sub(3)).step_by(4) {
            let m = q[k].max(q[k + 1]).max(q[k + 2]).max(q[k + 3]);
            row.push(db10(m / nm).clamp(-5.0, 40.0) as f32);
        }
        self.push_row(row);
        let heard = best_z >= thr;
        self.trend_max = self.trend_max.max(if heard { snr } else { 0.0 });
        if heard {
            self.trend_sum += width;
            self.trend_n += 1;
            self.a_hits += 1;
            self.a_miss = 0;
            if self.a_snr.len() < 100_000 {
                self.a_snr.push(snr);
                self.a_width.push(width);
                self.a_dop.push(dop);
            }
            if !self.a_on && self.a_hits >= 4 {
                self.a_on = true;
                self.a_start = t - 3.0 * self.st.row_sec;
                self.a_peak = snr;
            }
            self.a_peak = self.a_peak.max(snr);
        } else {
            self.a_hits = 0;
            if self.a_on {
                self.a_miss += 1;
                if self.a_miss as f64 * self.st.row_sec >= 10.0 {
                    self.a_on = false;
                    let t_end = t - self.a_miss as f64 * self.st.row_sec;
                    self.finish_opening(t_end);
                }
            } else {
                self.a_snr.clear();
                self.a_width.clear();
                self.a_dop.clear();
            }
        }
        self.st.info.clear();
        self.st.info.push(format!(
            "noise {:.1} dB, now: {}, best width {width:.0} Hz, z {best_z:.1}, S/N {snr:.1} dB",
            db10(nm),
            if self.a_on { "open" } else { "closed" }
        ));
    }

    fn finish_opening(&mut self, t_end: f64) {
        if self.a_snr.len() < 4 {
            self.a_snr.clear();
            self.a_width.clear();
            self.a_dop.clear();
            return;
        }
        let med_w = median(&self.a_width);
        let med_d = median(&self.a_dop);
        let (a, b) = (1, self.a_snr.len() - 1);
        let m = self.a_snr[a..b].iter().sum::<f64>() / (b - a) as f64;
        let flutter = (self.a_snr[a..b]
            .iter()
            .map(|v| (v - m) * (v - m))
            .sum::<f64>()
            / (b - a) as f64)
            .sqrt();
        let cls = if med_w >= 40.0 {
            "Doppler-spread (aurora-like)"
        } else if flutter >= 3.0 {
            "fluttering carrier (TEP / scatter-like)"
        } else {
            "steady carrier (sporadic-E-like)"
        };
        let ev = EvtEvent {
            time_sec: self.a_start,
            dur_sec: t_end - self.a_start,
            kind: "opening".into(),
            freq_hz: med_d,
            peak_db: self.a_peak,
            aux1: med_w,
            aux2: flutter,
            note: format!(
                "{cls}: width {med_w:.0} Hz, shift {med_d:+.0} Hz, flutter {flutter:.1} dB"
            ),
        };
        self.emit(ev);
        self.a_snr.clear();
        self.a_width.clear();
        self.a_dop.clear();
    }
}
