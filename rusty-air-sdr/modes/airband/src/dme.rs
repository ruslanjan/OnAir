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
use rusty_air_sdr_core::{Decode, Generator, ModeId, Param, Receiver, RxOutput, RxStatus, TableOut};
use std::collections::VecDeque;

mod generator;
mod ident;
mod tacan;

pub use generator::*;
pub use tacan::*;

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

#[cfg(test)]
mod tests;
