// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! SSR interrogations on 1030 MHz (port of `core/src/x40/x40_ssrint.cpp`, ICAO Annex 10 Vol. IV): P1 - P3 pairs of Mode 1, 2,
//! A, B, C, D (3, 5, 8, 17, 21, 25 us), the side-lobe suppression pulse P2, intermode P4 and Mode S (P6 of 56 or 112 bits).
//! Pulses are found in the envelope (adaptive floor, half-peak edges) and grouped over 37 us; every 2 s the counts per mode,
//! the measured spacings and the rate are summarised, with the share of side-lobe (P2 suppressed) interrogations.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};
use std::collections::BTreeMap;
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("ssr_int");
pub const RATE: f64 = 4_000_000.0;

const MODES: [(&str, f64); 6] = [
    ("Mode 1", 3.0),
    ("Mode 2", 5.0),
    ("Mode A", 8.0),
    ("Mode B", 17.0),
    ("Mode C", 21.0),
    ("Mode D", 25.0),
];
const GROUP_US: f64 = 37.0;
const TOL_US: f64 = 0.35;
const MIN_PEAK: f64 = 8.0;
const RING: usize = 4096;
const MAX_PTS: usize = 2000;

#[derive(Clone, Copy, Default)]
struct Pulse {
    lead: f64,
    width: f64,
    peak: f64,
}

#[derive(Clone, Default)]
struct Res {
    ok: bool,
    text: String,
    facts: Vec<(String, String)>,
}

#[derive(Default)]
pub struct SsrDec {
    fs: f64,
    dt: f64,
    last_row: f64,
    win_start: f64,
    lvl_sum: f64,
    nf: f32,
    peak: f32,
    n: u64,
    start_idx: u64,
    rp: usize,
    skip: usize,
    win_count: i32,
    lvl_n: i32,
    low_run: i32,
    side_win: i32,
    total: u64,
    in_pulse: bool,
    have: bool,
    ring: Vec<f32>,
    pulses: Vec<Pulse>,
    counts: BTreeMap<String, i32>,
    spacing_sum: BTreeMap<String, f64>,
    spacing_n: BTreeMap<String, i32>,
    res: Res,
    side_pts: Vec<(f64, f64)>,
}

impl SsrDec {
    pub fn new() -> Self {
        SsrDec::default()
    }

    fn at(&self, idx: u64) -> f64 {
        self.ring[(self.rp + RING - (self.n - idx) as usize) % RING] as f64
    }

    fn end_pulse(&mut self, end_idx: u64, out: &mut Sink) {
        let half = 0.5 * self.peak as f64;
        let span = end_idx - self.start_idx + 1;
        if span as usize + 4 >= RING || self.n - end_idx > (RING / 2) as u64 {
            return;
        }
        let s0 = self.start_idx.saturating_sub(2);
        let (mut lead, mut trail) = (-1f64, -1f64);
        for k in s0 + 1..=end_idx {
            let (a, b) = (self.at(k - 1), self.at(k));
            if a < half && b >= half {
                lead = (k - 1) as f64 + (half - a) / (b - a);
                break;
            }
        }
        let mut k = end_idx;
        while k > s0 {
            let (a, b) = (self.at(k - 1), self.at(k));
            if a >= half && b < half {
                trail = (k - 1) as f64 + (a - half) / (a - b);
                break;
            }
            k -= 1;
        }
        if lead < 0.0 || trail < 0.0 || trail <= lead {
            return;
        }
        let p = Pulse {
            lead: lead * self.dt * 1e6,
            width: (trail - lead) * self.dt * 1e6,
            peak: self.peak as f64 / (self.nf as f64).max(1e-9),
        };
        if !((0.45..=2.2).contains(&p.width) || (12.0..=33.0).contains(&p.width)) {
            return;
        }
        if p.peak < MIN_PEAK {
            return;
        }
        if self.pulses.len() < 4096 {
            self.pulses.push(p);
        }
        while self
            .pulses
            .first()
            .is_some_and(|f| p.lead - f.lead > GROUP_US)
        {
            self.group(out);
        }
    }

    fn group(&mut self, out: &mut Sink) {
        if self.pulses.is_empty() {
            return;
        }
        let p1 = self.pulses[0];
        let used = self
            .pulses
            .iter()
            .take_while(|q| q.lead - p1.lead <= GROUP_US)
            .count()
            .max(1);
        let g: Vec<Pulse> = self.pulses.drain(..used).collect();
        if g.len() < 2 || p1.width < 0.45 || p1.width > 1.3 {
            return;
        }
        let find = |sp: f64, tol: f64, wmin: f64, wmax: f64| -> Option<Pulse> {
            g[1..]
                .iter()
                .find(|q| {
                    (q.lead - p1.lead - sp).abs() <= tol && q.width >= wmin && q.width <= wmax
                })
                .copied()
        };
        let p2 = find(2.0, TOL_US, 0.45, 1.3);
        let p6 = find(4.75, 0.6, 12.0, 33.0);
        let mut name = String::new();
        let mut sp = 0.0;
        if let (Some(_), Some(p6)) = (p2, p6) {
            name = if p6.width > 23.0 {
                "Mode S (112 bit)"
            } else {
                "Mode S (56 bit)"
            }
            .into();
            sp = p6.lead - p1.lead;
        } else {
            for (mname, msp) in MODES {
                let Some(p3) = find(msp, TOL_US, 0.45, 1.3) else {
                    continue;
                };
                let r = 20.0 * (p1.peak.max(1e-9) / p3.peak.max(1e-9)).log10();
                if r.abs() > 6.0 {
                    continue;
                }
                name = mname.into();
                sp = p3.lead - p1.lead;
                if find(msp + 2.0, TOL_US, 0.45, 1.3).is_some() {
                    name += " + P4 (A/C-only all-call)";
                } else if find(msp + 2.0, TOL_US, 1.3, 2.2).is_some() {
                    name += " + P4 (A/C/S all-call)";
                }
                break;
            }
        }
        if name.is_empty() {
            return;
        }
        let mut supp = false;
        if let (Some(p2), None) = (p2, p6) {
            supp = p2.peak >= p1.peak * 0.35;
            name += if supp {
                " (P2: side lobe, suppressed)"
            } else {
                " (P2 low: main beam)"
            };
        }
        self.total += 1;
        self.win_count += 1;
        if supp {
            self.side_win += 1;
        }
        *self.counts.entry(name.clone()).or_default() += 1;
        *self.spacing_sum.entry(name.clone()).or_default() += sp;
        *self.spacing_n.entry(name).or_default() += 1;
        let lv = 20.0 * p1.peak.max(1.0).log10();
        self.lvl_sum += lv;
        self.lvl_n += 1;
        out.good(lv as f32, 0.0);
    }

    fn summarise(&mut self, now: f64, out: &mut Sink) {
        self.last_row = now;
        while self
            .pulses
            .first()
            .is_some_and(|f| now * 1e6 - f.lead > 45.0)
        {
            self.group(out);
        }
        if self.counts.is_empty() {
            if self.total == 0 {
                out.energy();
            }
            return;
        }
        let span = (now - self.win_start).max(0.5);
        let mut order: Vec<(i32, String)> =
            self.counts.iter().map(|(k, v)| (*v, k.clone())).collect();
        order.sort_by(|a, b| b.cmp(a));
        let mut text = String::new();
        let mut r = Res {
            ok: true,
            ..Res::default()
        };
        let rate = self.win_count as f64 / span;
        r.facts.push((
            "rate".into(),
            format!("{rate:.0} interrogations per second"),
        ));
        for (c, nm) in &order {
            let msp = self.spacing_sum[nm] / self.spacing_n[nm].max(1) as f64;
            if !text.is_empty() {
                text += "; ";
            }
            text += &format!("{nm}: {c} ({msp:.2} us)");
            r.facts.push((
                nm.clone(),
                format!("{c} in {span:.1} s, spacing {msp:.2} us"),
            ));
        }
        let lvl = if self.lvl_n > 0 {
            self.lvl_sum / self.lvl_n as f64
        } else {
            0.0
        };
        r.text = format!(
            "{} interrogations in {:.1} s ({:.0} per second), P1 about {:.0} dB over the floor",
            self.win_count, span, rate, lvl
        );
        self.res = r;
        out.row(
            "Interrogations",
            format!("{rate:.0} /s"),
            format!("{text}; P1 about {lvl:.0} dB over the floor"),
            lvl as f32,
        );
        if self.side_pts.len() >= MAX_PTS {
            self.side_pts.remove(0);
        }
        self.side_pts
            .push((now, 100.0 * self.side_win as f64 / self.win_count as f64));
        self.counts.clear();
        self.spacing_sum.clear();
        self.spacing_n.clear();
        self.win_start = now;
        self.win_count = 0;
        self.lvl_sum = 0.0;
        self.lvl_n = 0;
        self.side_win = 0;
    }
}

impl Decoder for SsrDec {
    fn configure(&mut self, fs: f64) -> bool {
        self.fs = fs;
        self.dt = 1.0 / fs;
        self.reset();
        fs >= 1.9e6
    }
    fn reset(&mut self) {
        self.nf = 0.0;
        self.n = 0;
        self.in_pulse = false;
        self.peak = 0.0;
        self.ring = vec![0.0; RING];
        self.rp = 0;
        self.pulses.clear();
        self.counts.clear();
        self.last_row = 0.0;
        self.have = false;
        self.skip = (0.002 * self.fs) as usize;
        self.total = 0;
        self.win_start = 0.0;
        self.win_count = 0;
        self.res = Res::default();
        self.spacing_sum.clear();
        self.spacing_n.clear();
        self.lvl_sum = 0.0;
        self.lvl_n = 0;
        self.side_win = 0;
        self.side_pts.clear();
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for v in x {
            let e = v.norm();
            if self.skip > 0 {
                self.skip -= 1;
                self.nf = e;
                self.ring[self.rp] = e;
                self.rp = (self.rp + 1) % RING;
                self.n += 1;
                continue;
            }
            self.have = true;
            let idx = self.n;
            self.ring[self.rp] = e;
            self.rp = (self.rp + 1) % RING;
            self.n += 1;
            if !self.in_pulse {
                if e < 3.0 * self.nf || self.nf == 0.0 {
                    self.nf += 0.002 * (e - self.nf);
                }
                if e > 4.0 * self.nf.max(1e-9) && self.nf > 0.0 {
                    self.in_pulse = true;
                    self.peak = e;
                    self.start_idx = idx;
                    self.low_run = 0;
                }
            } else {
                self.peak = self.peak.max(e);
                if e < 0.25 * self.peak {
                    self.low_run += 1;
                } else {
                    self.low_run = 0;
                }
                if self.low_run as f64 * self.dt >= 0.3e-6
                    || (self.low_run >= 1 && self.dt >= 0.3e-6)
                    || (idx - self.start_idx) as f64 * self.dt > 40e-6
                {
                    self.end_pulse(idx, out);
                    self.in_pulse = false;
                    self.low_run = 0;
                }
            }
            if self.n & 0x3FFF == 0 {
                let now = self.n as f64 * self.dt;
                if now - self.last_row >= 2.0 {
                    self.summarise(now, out);
                }
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.side_pts.is_empty() {
            t.plots.push(Plot {
                title: "P2 side-lobe share".into(),
                x: "time s".into(),
                y: "interrogations with P2 suppressed %".into(),
                pts: self.side_pts.clone(),
            });
        }
        if !self.have {
            t.headline = "waiting for data".into();
            return;
        }
        if !self.res.ok {
            t.headline = if self.total > 0 {
                format!("{} interrogations so far", self.total)
            } else {
                "no interrogation yet".into()
            };
            return;
        }
        t.headline = self.res.text.clone();
        t.facts.extend(self.res.facts.iter().cloned());
        t.fact("interrogations so far", format!("{}", self.total));
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(ID, Kind::Measure, RATE, Box::new(SsrDec::new())))
}

mod generator;
pub use generator::*;

#[cfg(test)]
mod tests;
