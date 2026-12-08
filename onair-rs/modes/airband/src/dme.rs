// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DME, distance measuring equipment on 962-1213 MHz (port of `core/src/dme/dme_iq.cpp`, `dme_rx.cpp`, `tacan.cpp` and the
//! signal of `tests/dme/test_dme*.cpp`): Gaussian pulses of 3.5 us, in pairs 12 us apart (X), 30 us (Y reply) or 36 us
//! (Y interrogation). The beacon replies at random about 2700 pairs per second; for the Morse ident (every 30 s or so) it
//! sends a regular train of 1350 pairs per second, keyed as dots and dashes.
//!
//! The IQ is summed to about 1.2 MHz, matched-filtered (Gaussian, sigma 1.5 us) and squared. A pair candidate at sample i
//! on channel c has the statistic (p[i] + p[i + spacing_c]) / noise; candidates are merged over 15 us and the best one is
//! kept. A pair needs both pulses (the weaker at least 0.12 of the stronger) and the statistic over the pair threshold.
//! The ident is found by folding every candidate at the 1350 pairs/s period over the last 20 ms: a phase bin that fills up
//! is key-down. TACAN: the pulse amplitudes of the filtered envelope give the bearing from the 15 and 135 Hz modulation
//! between the reference bursts (least squares, as the C++).

use crate::common::*;
use onair_core::{Decode, Generator, ModeId, Param, Receiver, RxOutput, RxStatus, TableOut};
use std::collections::VecDeque;

pub const ID: ModeId = ModeId("dme");
pub const RATE: f64 = 2_400_000.0;
pub const SPACING_US: [f64; 3] = [12.0, 30.0, 36.0];
pub const IDENT_PPS: f64 = 1350.0;
const BINS: usize = 370;
const FOLD_SEC: f64 = 0.02;
const NOISE_TAU: f64 = 0.05;
const RING: usize = 128;

/// The DME channel of a reply frequency in MHz: (number, is_y), None outside the plan.
pub fn channel_from_reply_mhz(mhz: f64) -> Option<(u32, bool)> {
    if !mhz.is_finite() {
        return None;
    }
    let f = mhz.round();
    if (mhz - f).abs() > 0.01 || !(962.0..=1213.0).contains(&f) {
        return None;
    }
    let f = f as i64;
    const PLAN: [(i64, i64, u32, bool); 8] = [
        (962, 977, 1, false),
        (978, 1020, 17, true),
        (1021, 1030, 60, false),
        (1031, 1087, 70, true),
        (1088, 1103, 1, true),
        (1104, 1146, 17, false),
        (1147, 1156, 60, true),
        (1157, 1213, 70, false),
    ];
    PLAN.iter()
        .find(|r| f >= r.0 && f <= r.1)
        .map(|r| (r.2 + (f - r.0) as u32, r.3))
}

// ------------------------------------------------------------------ TACAN bearing

#[derive(Clone, Copy, Default)]
struct Cycle {
    a: [[f64; 5]; 5],
    b: [f64; 5],
    n: f64,
}

/// TACAN bearing from the pulse amplitudes (port of `tacan.cpp`).
#[derive(Clone, Default)]
pub struct Tacan {
    cluster: Vec<(f64, f32)>,
    last_t: Option<f64>,
    last_main: Option<f64>,
    good: u32,
    cycles: VecDeque<Cycle>,
    cur: Cycle,
    pub valid: bool,
    pub radial: f64,
    pub d15: f64,
    pub d135: f64,
}

impl Tacan {
    const PERIOD: f64 = 1.0 / 15.0;

    pub fn pulse(&mut self, t: f64, a: f32) {
        if let Some(l) = self.last_t
            && (t - l) * 1e6 > 65.0
        {
            self.end_cluster();
        }
        if self.cluster.len() < 4096 {
            self.cluster.push((t, a));
        }
        self.last_t = Some(t);
    }

    fn end_cluster(&mut self) {
        if self.cluster.len() >= 9 {
            let dur = (self.cluster[self.cluster.len() - 1].0 - self.cluster[0].0) * 1e6;
            if dur >= 300.0 && self.cluster.len() >= 12 {
                let t0 = self.cluster[0].0;
                if let Some(lm) = self.last_main {
                    let dt = t0 - lm;
                    if dt < 0.9 * Self::PERIOD {
                        self.cluster.clear();
                        return;
                    }
                    let k = (dt / Self::PERIOD).round();
                    if (1.0..=3.0).contains(&k)
                        && (dt - k * Self::PERIOD).abs() < 0.01 * k * Self::PERIOD
                    {
                        self.good += 1;
                        self.cycles.push_back(self.cur);
                        if self.cycles.len() > 30 {
                            self.cycles.pop_front();
                        }
                        self.solve();
                    } else {
                        self.good = 0;
                        self.cycles.clear();
                    }
                }
                self.cur = Cycle::default();
                self.last_main = Some(t0);
            }
        } else if let Some(lm) = self.last_main {
            for &(t, a) in &self.cluster {
                let ph = TWO_PI * 15.0 * (t - lm);
                if ph < 0.0 {
                    continue;
                }
                let x = [1.0, ph.cos(), ph.sin(), (9.0 * ph).cos(), (9.0 * ph).sin()];
                self.cur.n += 1.0;
                for i in 0..5 {
                    self.cur.b[i] += x[i] * a as f64;
                    for j in 0..5 {
                        self.cur.a[i][j] += x[i] * x[j];
                    }
                }
            }
        }
        self.cluster.clear();
    }

    fn solve(&mut self) {
        let mut s = Cycle::default();
        for c in &self.cycles {
            s.n += c.n;
            for i in 0..5 {
                s.b[i] += c.b[i];
                for j in 0..5 {
                    s.a[i][j] += c.a[i][j];
                }
            }
        }
        self.valid = false;
        if self.good < 6 || s.n < 500.0 {
            return;
        }
        let mut m = [[0f64; 6]; 5];
        for i in 0..5 {
            m[i][..5].copy_from_slice(&s.a[i]);
            m[i][5] = s.b[i];
        }
        for c in 0..5 {
            let mut piv = c;
            for r in c + 1..5 {
                if m[r][c].abs() > m[piv][c].abs() {
                    piv = r;
                }
            }
            if m[piv][c].abs() < 1e-9 {
                return;
            }
            m.swap(c, piv);
            for r in 0..5 {
                if r != c {
                    let f = m[r][c] / m[c][c];
                    for k in 0..6 {
                        m[r][k] -= f * m[c][k];
                    }
                }
            }
        }
        let sol: Vec<f64> = (0..5).map(|i| m[i][5] / m[i][i]).collect();
        let mean = sol[0];
        if mean.is_nan() || mean <= 0.0 {
            return;
        }
        self.d15 = sol[1].hypot(sol[2]) / mean;
        self.d135 = sol[3].hypot(sol[4]) / mean;
        if self.d15 < 0.03 {
            return;
        }
        let mut coarse = 90.0 + sol[2].atan2(sol[1]).to_degrees();
        let fine = 90.0 + sol[4].atan2(sol[3]).to_degrees() / 9.0;
        if self.d135 >= 0.03 {
            let k = ((coarse - fine) / 40.0).round();
            coarse = fine + 40.0 * k;
        }
        self.radial = wrap360(coarse);
        self.valid = self.radial.is_finite();
    }
}

// ------------------------------------------------------------------ receiver

pub struct DmeRx {
    fs: f64,
    dec: usize,
    fo: f64,
    taps: Vec<f32>,
    hist: Vec<C32>,
    hpos: usize,
    acc: C32,
    acc_n: usize,
    out_count: i64,
    sp: [i64; 3],
    win: i64,
    alpha: f64,
    pw: Vec<f32>,
    noise: f64,
    warm: i64,
    pend: Option<(i64, f64, f64, f64, usize)>,
    // ident fold
    bins: Vec<i32>,
    folded: VecDeque<(f64, usize)>,
    tick_n: i64,
    next_tick: i64,
    keyed: bool,
    on_sec: f64,
    off_sec: f64,
    dot: f64,
    code: String,
    word: String,
    // pairs
    recent: VecDeque<(f64, u8)>,
    pairs: [u64; 3],
    pair_rate: f64,
    channel: Option<bool>,
    // TACAN pulses on the filtered amplitude
    tpeak: f32,
    t_in: bool,
    t_start: i64,
    t_max: f32,
    tacan: Tacan,
    level: f32,
    dial: f64,
    pub ident: String,
    pub words: Vec<String>,
    pending: Vec<Decode>,
    decodes: u64,
    table_due: i64,
}

impl Default for DmeRx {
    fn default() -> Self {
        DmeRx::new(RATE)
    }
}

impl DmeRx {
    pub fn new(fs: f64) -> DmeRx {
        let fs = if fs.is_finite() && fs >= 1e6 {
            fs
        } else {
            RATE
        };
        let dec = ((fs / 1.2e6).floor() as usize).max(1);
        let fo = fs / dec as f64;
        let sig = 1.5e-6 * fo;
        let h = (2.7 * sig).ceil().max(1.0) as i64;
        let taps: Vec<f32> = (-h..=h)
            .map(|k| (-((k * k) as f64) / (2.0 * sig * sig)).exp() as f32)
            .collect();
        let l = taps.len();
        let sp = SPACING_US.map(|u| (u * 1e-6 * fo).round() as i64);
        DmeRx {
            fs,
            dec,
            fo,
            taps,
            hist: vec![C32::new(0.0, 0.0); 2 * l],
            hpos: 0,
            acc: C32::new(0.0, 0.0),
            acc_n: 0,
            out_count: 0,
            sp,
            win: (15e-6 * fo).round() as i64,
            alpha: 1.0 / (NOISE_TAU * fo),
            pw: vec![0.0; RING],
            noise: 0.0,
            warm: (0.002 * fo) as i64 + l as i64,
            pend: None,
            bins: vec![0; BINS],
            folded: VecDeque::new(),
            tick_n: (0.001 * fo).round().max(1.0) as i64,
            next_tick: (0.001 * fo).round().max(1.0) as i64,
            keyed: false,
            on_sec: 0.0,
            off_sec: 0.0,
            dot: 0.125,
            code: String::new(),
            word: String::new(),
            recent: VecDeque::new(),
            pairs: [0; 3],
            pair_rate: 0.0,
            channel: None,
            tpeak: 0.0,
            t_in: false,
            t_start: 0,
            t_max: 0.0,
            tacan: Tacan::default(),
            level: -200.0,
            dial: 0.0,
            ident: String::new(),
            words: Vec::new(),
            pending: Vec::new(),
            decodes: 0,
            table_due: 0,
        }
    }

    fn time(&self) -> f64 {
        self.out_count as f64 / self.fo
    }

    fn sample(&mut self, v: C32) {
        let l = self.taps.len();
        self.hpos = if self.hpos + 1 == l { 0 } else { self.hpos + 1 };
        self.hist[self.hpos] = v;
        self.hist[self.hpos + l] = v;
        let w = &self.hist[self.hpos + 1..self.hpos + 1 + l];
        let (mut re, mut im) = (0f32, 0f32);
        for (x, h) in w.iter().zip(self.taps.iter()) {
            re += h * x.re;
            im += h * x.im;
        }
        let p = re * re + im * im;
        let m = self.out_count;
        self.out_count += 1;
        self.pw[(m as usize) & (RING - 1)] = p;
        self.tacan_pulse(p.sqrt(), m);
        if m < self.warm {
            self.noise += (p as f64 - self.noise) / (m + 1) as f64;
            return;
        }
        if (p as f64) < 6.0 * self.noise {
            self.noise += self.alpha * (p as f64 - self.noise);
        }
        let i = m - self.sp[2];
        if let Some(pe) = self.pend
            && i - pe.0 > self.win
        {
            self.emit();
        }
        if self.noise > 1e-30 {
            let a = self.pw[(i as usize) & (RING - 1)] as f64;
            let (mut best, mut bb, mut bc) = (0.0, 0.0, 0usize);
            for c in 0..3 {
                let b = self.pw[((i + self.sp[c]) as usize) & (RING - 1)] as f64;
                let z = (a + b) / self.noise - self.extra_k(c);
                if z > best {
                    best = z;
                    bb = b;
                    bc = c;
                }
            }
            if best >= 7.0 {
                let cand = (i, best, a / self.noise, bb / self.noise, bc);
                match self.pend {
                    Some(pe) if i - pe.0 <= self.win => {
                        if best > pe.1 {
                            self.pend = Some(cand);
                        }
                    }
                    _ => self.pend = Some(cand),
                }
            }
        }
        if m >= self.next_tick {
            self.next_tick += self.tick_n;
            self.tick();
        }
    }

    fn extra_k(&self, c: usize) -> f64 {
        match self.channel {
            None => {
                if c > 0 {
                    3.0
                } else {
                    0.0
                }
            }
            Some(y) => {
                if (c == 0) != y {
                    0.0
                } else {
                    3.0
                }
            }
        }
    }

    fn tacan_pulse(&mut self, a: f32, m: i64) {
        if !a.is_finite() {
            return;
        }
        let decay = (-1.0 / (0.2 * self.fo)).exp() as f32;
        self.tpeak = a.max(self.tpeak * decay);
        let above = self.tpeak > 0.0 && a > 0.3 * self.tpeak;
        if !self.t_in && above {
            self.t_in = true;
            self.t_start = m;
            self.t_max = 0.0;
        }
        if self.t_in && a > self.t_max {
            self.t_max = a;
        }
        if self.t_in && !above {
            self.t_in = false;
            let us = (m - self.t_start) as f64 * 1e6 / self.fo;
            if us > 2.0 && us < 12.0 {
                self.tacan.pulse(self.t_start as f64 / self.fo, self.t_max);
            }
        }
    }

    fn emit(&mut self) {
        let Some((idx, z, a, b, ch)) = self.pend.take() else {
            return;
        };
        let s = |k: i64| {
            self.pw[(k as usize) & (RING - 1)] as f64
                + self.pw[((k + self.sp[ch]) as usize) & (RING - 1)] as f64
        };
        let (sm, s0, sp) = (s(idx - 1), s(idx), s(idx + 1));
        let den = sm - 2.0 * s0 + sp;
        let frac = if den < 0.0 {
            (0.5 * (sm - sp) / den).clamp(-0.5, 0.5)
        } else {
            0.0
        };
        let t = (idx as f64 + frac) / self.fo;
        let mut ph = t * IDENT_PPS;
        ph -= ph.floor();
        let bin = ((ph * BINS as f64) as usize).min(BINS - 1);
        self.bins[bin] += 1;
        self.folded.push_back((t, bin));
        if self.folded.len() > 20_000
            && let Some((_, b0)) = self.folded.pop_front()
        {
            self.bins[b0] -= 1;
        }
        let (lo, hi) = (a.min(b), a.max(b));
        if z < 18.0 || lo < 1.0 || lo < 0.12 * hi {
            return;
        }
        self.pairs[ch] += 1;
        self.recent.push_back((t, ch as u8));
        if self.recent.len() > 20_000 {
            self.recent.pop_front();
        }
    }

    fn tick(&mut self) {
        let now = self.time();
        while let Some(&(t, b)) = self.folded.front() {
            if t >= now - FOLD_SEC {
                break;
            }
            self.bins[b] -= 1;
            self.folded.pop_front();
        }
        let mut c = 0;
        for k in 0..BINS {
            c = c.max(self.bins[(k + BINS - 1) % BINS] + self.bins[k] + self.bins[(k + 1) % BINS]);
        }
        let th = 10.0 + 3.0 * self.folded.len() as f64 / BINS as f64;
        if !self.keyed && c as f64 >= th {
            self.keyed = true;
            self.on_sec = now;
        } else if self.keyed && (c as f64) < 0.6 * th {
            self.keyed = false;
            self.element(now - self.on_sec);
        }
        if !self.keyed {
            let off = now - self.off_sec;
            if !self.code.is_empty() && off > 2.0 * self.dot {
                self.letter();
            }
            if !self.word.is_empty() && off > 5.0 * self.dot {
                self.end_word();
            }
        }
        while let Some(&(t, _)) = self.recent.front() {
            if t >= now - 1.0 {
                break;
            }
            self.recent.pop_front();
        }
        let nx = self.recent.iter().filter(|r| r.1 == 0).count();
        let ny = self.recent.len() - nx;
        self.pair_rate = self.recent.len() as f64 / now.clamp(0.05, 1.0);
        self.channel = if self.recent.len() < 5 {
            None
        } else {
            Some(ny > nx)
        };
    }

    fn element(&mut self, dur: f64) {
        if dur < 0.04 {
            return;
        }
        if dur > 8.0 * self.dot {
            // a steady key-down is not Morse
            self.code.clear();
            self.off_sec = self.on_sec + dur;
            return;
        }
        if !self.code.is_empty() && self.on_sec - self.off_sec > 2.0 * self.dot {
            self.letter();
        }
        if dur < 2.0 * self.dot {
            self.code.push('.');
            self.dot = 0.75 * self.dot + 0.25 * dur;
        } else {
            self.code.push('-');
            self.dot = 0.75 * self.dot + 0.25 * dur / 3.0;
        }
        self.dot = self.dot.clamp(0.07, 0.22);
        self.off_sec = self.on_sec + dur;
        if self.code.len() > 8 {
            self.code.clear();
        }
    }

    fn letter(&mut self) {
        let c = morse_letter(&self.code);
        self.code.clear();
        if self.word.len() < 12 {
            self.word.push(c);
        }
    }

    fn end_word(&mut self) {
        let w = std::mem::take(&mut self.word);
        if w.contains('?') || w.len() > 5 {
            return;
        }
        if self.words.len() >= 16 {
            self.words.remove(0);
        }
        self.words.push(w.clone());
        self.ident = w.clone();
        let mut d = Decode::new(ID, format!("DME ident {w} ({})", self.chan_text()))
            .field("ident", &w)
            .field("pair_rate_pps", format!("{:.0}", self.pair_rate));
        if let Some((n, y)) = channel_from_reply_mhz(self.dial / 1e6) {
            d = d.field("channel", format!("{n}{}", if y { 'Y' } else { 'X' }));
        }
        if let Some(y) = self.channel {
            d = d.field("spacing", if y { "Y" } else { "X" });
        }
        if self.tacan.valid {
            d = d.field("tacan_radial_deg", format!("{:.1}", self.tacan.radial));
        }
        self.pending.push(d);
    }

    fn chan_text(&self) -> String {
        let sp = match self.channel {
            None => "no pairs",
            Some(false) => "X, 12 us",
            Some(true) => {
                if self.pairs[2] > self.pairs[1] {
                    "Y, 36 us interrogations"
                } else {
                    "Y, 30 us"
                }
            }
        };
        match channel_from_reply_mhz(self.dial / 1e6) {
            Some((n, y)) => format!("channel {n}{}, {sp}", if y { 'Y' } else { 'X' }),
            None => sp.to_string(),
        }
    }

    pub fn tacan(&self) -> &Tacan {
        &self.tacan
    }
    pub fn pair_rate(&self) -> f64 {
        self.pair_rate
    }
    pub fn channel_y(&self) -> Option<bool> {
        self.channel
    }
    pub fn pair_counts(&self) -> [u64; 3] {
        self.pairs
    }

    fn table(&self) -> TableOut {
        let rows = vec![
            vec!["Channel".into(), self.chan_text()],
            vec!["Pair rate".into(), format!("{:.0} pairs/s", self.pair_rate)],
            vec![
                "Pairs (X / Y / Y interrogation)".into(),
                format!("{} / {} / {}", self.pairs[0], self.pairs[1], self.pairs[2]),
            ],
            vec![
                "Ident".into(),
                format!(
                    "{}{} {}",
                    self.words.join(" "),
                    if self.keyed { " (keyed)" } else { "" },
                    self.code
                ),
            ],
            vec![
                "TACAN".into(),
                if self.tacan.valid {
                    format!(
                        "radial {:.1} deg, 15 Hz {:.0} %, 135 Hz {:.0} %",
                        self.tacan.radial,
                        self.tacan.d15 * 100.0,
                        self.tacan.d135 * 100.0
                    )
                } else {
                    "-".into()
                },
            ],
            vec!["Level".into(), format!("{:.1} dBFS", self.level)],
        ];
        TableOut {
            key: "dme".into(),
            title: "DME".into(),
            columns: vec!["Item".into(), "Value".into()],
            rows,
        }
    }
}

impl Receiver for DmeRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[C32], out: &mut RxOutput) {
        let mut pk = 0f32;
        for &x in iq {
            let x = clean(x, 1e3);
            pk = pk.max(x.norm_sqr());
            self.acc += x;
            self.acc_n += 1;
            if self.acc_n >= self.dec {
                let v = self.acc / self.dec as f32;
                self.acc = C32::new(0.0, 0.0);
                self.acc_n = 0;
                self.sample(v);
            }
        }
        if !iq.is_empty() {
            let l = db(pk as f64) as f32;
            self.level = if l > self.level {
                l
            } else {
                self.level - 0.1 * (self.level - l)
            };
        }
        self.table_due += iq.len() as i64;
        out.decodes.append(&mut self.pending);
        self.decodes += out.decodes.len() as u64;
        if self.table_due as f64 >= 0.5 * self.fs {
            self.table_due = 0;
            out.tables.push(self.table());
        }
    }

    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.channel.is_some(),
            level_db: self.level,
            snr_db: None,
            text: format!(
                "{}, {:.0} pairs/s{}{}",
                self.chan_text(),
                self.pair_rate,
                if self.ident.is_empty() {
                    String::new()
                } else {
                    format!(", ident {}", self.ident)
                },
                if self.tacan.valid {
                    format!(", TACAN {:.0} deg", self.tacan.radial)
                } else {
                    String::new()
                }
            ),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        let mut n = DmeRx::new(self.fs);
        n.dial = self.dial;
        n.decodes = self.decodes;
        *self = n;
    }

    fn params(&self) -> Vec<Param> {
        Vec::new()
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let d = center + offset;
        self.dial = if d.is_finite() && d > 0.0 { d } else { 0.0 };
    }
}

// ------------------------------------------------------------------ generator

#[derive(Clone, Debug)]
pub struct DmeGenConfig {
    pub rate: f64,
    /// Pulse peak power over the noise power in 1 MHz; >= 90: no noise.
    pub snr_db: f64,
    pub cfo_hz: f64,
    /// Sample clock error in ppm (the pulse timing scales).
    pub clock_ppm: f64,
    /// Pulse spacing, us: 12 (X), 30 (Y reply), 36 (Y interrogation).
    pub spacing_us: f64,
    /// Random replies, pairs per second.
    pub reply_pps: f64,
    pub ident: String,
    /// Dot length, s.
    pub dot: f64,
    /// The ident repeats every this many seconds (first at `ident_start`).
    pub ident_period: f64,
    pub ident_start: f64,
    /// TACAN bearing (degrees) or None for a plain DME.
    pub tacan: Option<f64>,
    pub amp: f64,
    pub seed: u64,
}

impl Default for DmeGenConfig {
    fn default() -> Self {
        DmeGenConfig {
            rate: RATE,
            snr_db: 20.0,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            spacing_us: 12.0,
            reply_pps: 2700.0,
            ident: "MUC".into(),
            dot: 0.1,
            ident_period: 5.0,
            ident_start: 0.3,
            tacan: None,
            amp: 0.3,
            seed: 1,
        }
    }
}

pub struct DmeGen {
    c: DmeGenConfig,
    keys: Vec<(f64, f64)>,
    word_len: f64,
    rng: Noise,
    sigma: f64,
    frame: usize,
    buf: Vec<f64>,
    pos: usize,
    n: u64,
    ph: f64,
    t_cursor: f64,
}

impl DmeGen {
    const FRAME: f64 = 0.01;
    const SIG_US: f64 = 3.5 / 2.354_820_045;

    pub fn new(mut c: DmeGenConfig) -> DmeGen {
        c.rate = if c.rate.is_finite() && c.rate >= 1e6 {
            c.rate
        } else {
            RATE
        };
        c.dot = c.dot.clamp(0.05, 0.3);
        c.ident_period = c.ident_period.max(1.0);
        c.reply_pps = c.reply_pps.clamp(0.0, 10_000.0);
        let mut keys = Vec::new();
        let mut t = 0.0;
        let ch: Vec<char> = c.ident.chars().filter(|x| morse(*x).is_some()).collect();
        for (li, l) in ch.iter().enumerate() {
            let code = morse(*l).unwrap_or("");
            for (j, e) in code.chars().enumerate() {
                let d = if e == '-' { 3.0 * c.dot } else { c.dot };
                keys.push((t, t + d));
                t += d;
                if j + 1 < code.len() {
                    t += c.dot;
                } else if li + 1 < ch.len() {
                    t += 3.0 * c.dot;
                }
            }
        }
        let sigma = if c.snr_db < 90.0 {
            (c.amp * c.amp / 10f64.powf(c.snr_db / 10.0) * c.rate / 1e6 / 2.0).sqrt()
        } else {
            0.0
        };
        DmeGen {
            rng: Noise::new(c.seed),
            sigma,
            frame: 0,
            buf: Vec::new(),
            pos: 0,
            n: 0,
            ph: 0.0,
            t_cursor: 0.0,
            word_len: t,
            keys,
            c,
        }
    }

    fn keyed(&self, t: f64) -> bool {
        if t < self.c.ident_start || self.keys.is_empty() {
            return false;
        }
        let tm = (t - self.c.ident_start) % self.c.ident_period;
        if tm > self.word_len {
            return false;
        }
        self.keys.iter().any(|&(a, b)| tm >= a && tm < b)
    }

    fn tacan_amp(&self, t: f64) -> f64 {
        match self.c.tacan {
            None => 1.0,
            Some(b) => {
                let w = TWO_PI * 15.0;
                let w1 = (b - 90.0).to_radians();
                let w9 = (b - 90.0).to_radians() * 9.0;
                1.0 + 0.2 * (w * t - w1).cos() + 0.15 * (9.0 * w * t - w9).cos()
            }
        }
    }

    /// Pulses (time, amplitude) whose centre is in [t0, t1).
    fn pulses(&mut self, t0: f64, t1: f64) -> Vec<(f64, f64)> {
        let mut v = Vec::new();
        let sp = self.c.spacing_us * 1e-6;
        let in_burst = |t: f64| self.c.tacan.is_some() && (t % (1.0 / 135.0)) < 700e-6;
        // replies and the ident
        let mut t = self.t_cursor.max(t0);
        loop {
            let next = if self.keyed(t) {
                let g = (t * IDENT_PPS + 1e-6).floor() + 1.0;
                let nt = g / IDENT_PPS;
                if !self.keyed(nt) {
                    t = nt;
                    if t >= t1 {
                        break;
                    }
                    continue;
                }
                nt
            } else {
                if self.c.reply_pps <= 0.0 {
                    t += 1e-3;
                    if t >= t1 {
                        break;
                    }
                    continue;
                }
                let dt = (-self.rng.uniform().ln() / self.c.reply_pps).max(70e-6);
                let nt = t + dt;
                if self.keyed(nt) {
                    t = nt;
                    if t >= t1 {
                        break;
                    }
                    continue;
                }
                nt
            };
            if next >= t1 {
                self.t_cursor = next;
                // put it in the next frame
                break;
            }
            t = next;
            if !in_burst(t) {
                let jit = if self.keyed(t) {
                    1e-6 * self.rng.gauss()
                } else {
                    0.0
                };
                let a = self.tacan_amp(t)
                    * if self.keyed(t) {
                        1.0
                    } else {
                        0.6 + 0.4 * self.rng.uniform()
                    };
                v.push((t + jit, a));
                v.push((t + jit + sp, a));
            }
        }
        if self.t_cursor < t1 {
            self.t_cursor = t1;
        }
        // TACAN reference bursts
        if self.c.tacan.is_some() {
            let y = self.c.spacing_us > 20.0;
            let c0 = (t0 * 15.0).ceil() as i64;
            let c1 = (t1 * 15.0).ceil() as i64;
            for c in c0..c1 {
                let t = c as f64 / 15.0;
                let a = self.tacan_amp(t);
                for k in 0..if y { 13 } else { 12 } {
                    v.push((t + k as f64 * 30e-6, a));
                    if !y {
                        v.push((t + k as f64 * 30e-6 + 12e-6, a));
                    }
                }
            }
            let c0 = (t0 * 135.0).ceil() as i64;
            let c1 = (t1 * 135.0).ceil() as i64;
            for c in c0..c1 {
                if c % 9 == 0 {
                    continue;
                }
                let t = c as f64 / 135.0;
                let a = self.tacan_amp(t);
                if y {
                    for k in 0..13 {
                        v.push((t + k as f64 * 15e-6, a));
                    }
                } else {
                    for k in 0..6 {
                        v.push((t + k as f64 * 24e-6, a));
                        v.push((t + k as f64 * 24e-6 + 12e-6, a));
                    }
                }
            }
        }
        v
    }

    fn render_frame(&mut self) {
        let fs = self.c.rate * (1.0 + self.c.clock_ppm * 1e-6);
        let n = (Self::FRAME * self.c.rate).round() as usize;
        let tail = (30e-6 * fs).ceil() as usize + 2;
        // carry the tail of the last frame
        let mut nb = vec![0f64; n + 2 * tail];
        if self.buf.len() > self.pos {
            let rest = &self.buf[self.pos..];
            for (i, v) in rest.iter().enumerate().take(nb.len()) {
                nb[i] = *v;
            }
        }
        let t0 = self.frame as f64 * Self::FRAME;
        let t1 = t0 + Self::FRAME;
        let ps = self.pulses(t0, t1);
        let sig = Self::SIG_US * 1e-6 * fs;
        let span = (4.0 * sig).ceil() as i64;
        let base = (t0 * fs).round() as i64;
        for (t, a) in ps {
            let c = t * fs - base as f64;
            let ci = c.round() as i64;
            for k in ci - span..=ci + span {
                if k < 0 || k as usize >= nb.len() {
                    continue;
                }
                let d = k as f64 - c;
                nb[k as usize] += a * (-d * d / (2.0 * sig * sig)).exp();
            }
        }
        self.buf = nb;
        self.pos = 0;
        self.frame += 1;
    }
}

impl Generator for DmeGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [C32]) {
        let n_frame = (Self::FRAME * self.c.rate).round() as usize;
        let d = TWO_PI * self.c.cfo_hz / self.c.rate;
        for o in out.iter_mut() {
            if self.buf.is_empty() || self.pos >= n_frame {
                self.render_frame();
            }
            let e = self.buf[self.pos] * self.c.amp;
            self.pos += 1;
            self.ph = (self.ph + d) % TWO_PI;
            let mut s = C64::from_polar(e, self.ph);
            if self.sigma > 0.0 {
                s += self.rng.cgauss(self.sigma);
            }
            *o = C32::new(s.re as f32, s.im as f32);
            self.n += 1;
        }
    }
}

pub fn test_gen() -> DmeGen {
    DmeGen::new(DmeGenConfig::default())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(rx: &mut DmeRx, g: &mut DmeGen, secs: f64, block: usize) -> Vec<Decode> {
        let mut out = RxOutput::default();
        let mut v = Vec::new();
        let mut buf = vec![C32::default(); block];
        let total = (secs * RATE) as usize;
        let mut done = 0;
        while done < total {
            g.generate(&mut buf);
            out.clear();
            rx.process(&buf, &mut out);
            v.append(&mut out.decodes);
            done += block;
        }
        v
    }

    #[test]
    fn channel_plan() {
        assert_eq!(channel_from_reply_mhz(1104.0), Some((17, false)));
        assert_eq!(channel_from_reply_mhz(962.0), Some((1, false)));
        assert_eq!(channel_from_reply_mhz(1088.0), Some((1, true)));
        assert_eq!(channel_from_reply_mhz(1213.0), Some((126, false)));
        assert_eq!(channel_from_reply_mhz(961.0), None);
        assert_eq!(channel_from_reply_mhz(1050.5), None);
        let mut seen = std::collections::HashSet::new();
        for f in 962..=1213 {
            seen.insert(channel_from_reply_mhz(f as f64).unwrap());
        }
        assert_eq!(seen.len(), 252);
    }

    fn ident_case(id: &str, sp: f64, dot: f64, rate: f64, snr: f64, cfo: f64, ppm: f64) {
        let mut g = DmeGen::new(DmeGenConfig {
            ident: id.into(),
            spacing_us: sp,
            dot,
            reply_pps: rate,
            snr_db: snr,
            cfo_hz: cfo,
            clock_ppm: ppm,
            ident_period: 10.0,
            ..DmeGenConfig::default()
        });
        let mut rx = DmeRx::new(RATE);
        let secs = g.c.ident_start + g.word_len + 6.0 * dot + 0.3;
        let d = run(&mut rx, &mut g, secs, 4096);
        assert!(
            d.iter()
                .any(|x| x.fields.iter().any(|f| f.0 == "ident" && f.1 == id)),
            "{id} sp {sp} snr {snr}: {:?} words {:?}",
            d.iter().map(|x| &x.summary).collect::<Vec<_>>(),
            rx.words
        );
        assert_eq!(rx.channel_y(), Some(sp > 20.0), "channel");
        assert!(
            rx.pair_rate() > 0.5 * rate.min(1350.0),
            "rate {}",
            rx.pair_rate()
        );
        if sp > 33.0 {
            assert!(rx.pair_counts()[2] > rx.pair_counts()[1]);
        }
    }

    #[test]
    fn idents_x_y() {
        ident_case("MUC", 12.0, 0.10, 2700.0, 15.0, 0.0, 0.0);
        ident_case("ORD", 30.0, 0.12, 1400.0, 15.0, 0.0, 0.0);
        ident_case("SYD", 36.0, 0.10, 800.0, 15.0, 0.0, 0.0);
    }

    #[test]
    fn ident_low_snr_offsets() {
        ident_case("DLH", 12.0, 0.14, 2700.0, 8.0, 20_000.0, 0.0);
        ident_case("KLM", 30.0, 0.10, 2000.0, 10.0, -15_000.0, 30.0);
    }

    #[test]
    fn tacan_bearing() {
        for (b, y) in [(12.0, false), (187.0, true), (268.5, false)] {
            let mut g = DmeGen::new(DmeGenConfig {
                tacan: Some(b),
                spacing_us: if y { 30.0 } else { 12.0 },
                snr_db: 20.0,
                ..DmeGenConfig::default()
            });
            let mut rx = DmeRx::new(RATE);
            run(&mut rx, &mut g, 3.0, 4096);
            let t = rx.tacan();
            assert!(t.valid, "bearing {b}: no TACAN");
            assert!(
                ang_diff(t.radial, b).abs() < 2.0,
                "bearing {b}: {}",
                t.radial
            );
        }
        // a plain DME has none
        let mut g = test_gen();
        let mut rx = DmeRx::new(RATE);
        run(&mut rx, &mut g, 2.0, 4096);
        assert!(!rx.tacan().valid);
    }

    #[test]
    fn block_sizes_agree() {
        let mut res = Vec::new();
        for b in [1usize, 37, 4096] {
            let mut g = DmeGen::new(DmeGenConfig {
                ident_period: 1.5,
                ident: "TE".into(),
                ..DmeGenConfig::default()
            });
            let mut rx = DmeRx::new(RATE);
            let d = run(&mut rx, &mut g, 2.5, b);
            res.push(d.iter().map(|x| x.summary.clone()).collect::<Vec<_>>());
        }
        assert!(!res[0].is_empty());
        assert_eq!(res[0], res[1]);
        assert_eq!(res[0], res[2]);
    }

    #[test]
    fn steady_train_and_noise_no_ident() {
        let mut g = DmeGen::new(DmeGenConfig {
            ident: "".into(),
            ..DmeGenConfig::default()
        });
        let mut rx = DmeRx::new(RATE);
        assert!(run(&mut rx, &mut g, 1.5, 4096).is_empty());
        let mut rx = DmeRx::new(RATE);
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        rx.process(&vec![C32::new(f32::NAN, f32::INFINITY); 5000], &mut out);
        let mut n = Noise::new(3);
        let v: Vec<C32> = (0..2_400_000)
            .map(|_| C32::new(n.gauss() as f32, n.gauss() as f32))
            .collect();
        rx.process(&v, &mut out);
        assert!(out.decodes.is_empty());
        assert!(rx.pair_rate() < 100.0, "noise pairs {}", rx.pair_rate());
        let _ = rx.status();
    }
}
