// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Radar pulse analyser (port of `core/src/x40/x40_radar.cpp`): the pulses of one dominant pulsed emitter are found in the
//! envelope and measured (half-power width, time of arrival, level, carrier inside the pulse). The spacings are classified
//! (constant, staggered with 2 - 8 positions, jittered, irregular); the pulse level over the last 30 s gives the antenna
//! scan period and the beamwidth. It measures the emitter; it says nothing of what the radar is.

use crate::common::*;
use rusty_air_sdr_core::{Generator, ModeId, Receiver};
use std::collections::VecDeque;
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("radar_pulse");
pub const RATE: f64 = 2_000_000.0;

const WORK_MAX: f64 = 2.5e6;
const REPORT_SEC: f64 = 1.0;
const SCAN_WINDOW: f64 = 30.0;
const SIGMAS: f32 = 6.5;
const PRI_WINDOW: f64 = 8.0;
const MAX_PULSES: usize = 200_000;

#[derive(Clone, Copy)]
struct Pulse {
    t: f64,
    w: f64,
    amp: f64,
    f: f64,
}

fn median(mut v: Vec<f64>) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    v.sort_by(|a, b| a.total_cmp(b));
    v[v.len() / 2]
}

fn stagger_means(d: &[f64], n: usize) -> Vec<f64> {
    let mut m = vec![0f64; n];
    let mut c = vec![0usize; n];
    for (i, v) in d.iter().enumerate() {
        m[i % n] += v;
        c[i % n] += 1;
    }
    for k in 0..n {
        if c[k] > 0 {
            m[k] /= c[k] as f64;
        }
    }
    m
}

#[derive(Default)]
pub struct RadarDec {
    dec: Decimator,
    rate: f64,
    start_t: f64,
    next_report: f64,
    last_pulse_t: f64,
    last_pri: f64,
    cand_pri: f64,
    n: u64,
    warm: u64,
    n_pulses: u64,
    mean: f32,
    var: f32,
    pk: f32,
    level_db: f32,
    prev_a: C32,
    acc: C32,
    inp: bool,
    have: bool,
    cnt: i32,
    seg: Vec<f32>,
    pul: VecDeque<Pulse>,
    spacings: Vec<f64>,
    stag_us: Vec<f64>,
    cls: String,
    cand: String,
    pri: f64,
    pw: f64,
    scan: f64,
    beam_deg: f64,
    prf_hz: f64,
    spread: f64,
    if_hz: f64,
}

impl RadarDec {
    pub fn new() -> Self {
        RadarDec::default()
    }

    fn step(&mut self, a: C32, out: &mut Sink) {
        self.n += 1;
        let t = self.n as f64 / self.rate;
        let e = (0.5 * (a.norm_sqr() + self.prev_a.norm_sqr())).sqrt();
        if t < 0.02 {
            self.mean = e;
            self.var = 0.0;
            self.prev_a = a;
            return;
        }
        if self.warm < (0.01 * self.rate) as u64 {
            self.warm += 1;
            let k = 1.0 / self.warm as f32;
            let d = e - self.mean;
            self.mean += k * d;
            self.var += k * (d * d - self.var);
            self.prev_a = a;
            return;
        }
        let thr = self.mean + SIGMAS * self.var.max(0.0).sqrt() + 1e-9;
        if e > thr {
            if !self.inp {
                self.inp = true;
                self.pk = e;
                self.seg.clear();
                self.acc = C32::default();
                self.start_t = t;
            }
            self.seg.push(e);
            if e > self.pk {
                self.pk = e;
            }
            self.acc += a * self.prev_a.conj();
            if self.seg.len() > (0.002 * self.rate) as usize {
                self.inp = false;
                self.seg.clear();
            }
        } else {
            if self.inp {
                self.end_pulse(t, out);
                self.inp = false;
            }
            let k = 1.0 / (0.002 * self.rate) as f32;
            let d = e - self.mean;
            self.mean += k * d;
            self.var += k * (d * d - self.var);
        }
        if !self.mean.is_finite() || !self.var.is_finite() {
            self.mean = 0.0;
            self.var = 0.0;
            self.warm = 0;
        }
        self.prev_a = a;
        if t >= self.next_report {
            self.next_report = t + REPORT_SEC;
            self.report(t, out);
        }
    }

    fn end_pulse(&mut self, t: f64, out: &mut Sink) {
        let half = self.pk * std::f32::consts::FRAC_1_SQRT_2;
        let seg = &self.seg;
        let n = seg.len();
        if n < 2 {
            return;
        }
        let ip = seg.iter().position(|v| *v >= self.pk).unwrap_or(0);
        let mut i = ip;
        while i > 0 && seg[i - 1] >= half {
            i -= 1;
        }
        let a = if i > 0 {
            (i - 1) as f64 + ((half - seg[i - 1]) / (seg[i] - seg[i - 1]).max(1e-12)) as f64
        } else {
            0.0
        };
        let mut j = ip;
        while j + 1 < n && seg[j + 1] >= half {
            j += 1;
        }
        let b = if j + 1 < n {
            j as f64 + ((seg[j] - half) / (seg[j] - seg[j + 1]).max(1e-12)) as f64
        } else {
            n as f64
        };
        let w = (b - a).max(1.0) / self.rate;
        let f = if n >= 5 {
            self.acc.im.atan2(self.acc.re) as f64 * self.rate / (2.0 * PI)
        } else {
            f64::NAN
        };
        let toa = self.start_t + ((a + b) * 0.5) / self.rate;
        if self.pul.len() >= MAX_PULSES {
            self.pul.pop_front();
        }
        self.pul.push_back(Pulse {
            t: toa,
            w,
            amp: self.pk as f64,
            f,
        });
        self.n_pulses += 1;
        self.last_pulse_t = t;
        out.energy();
    }
}
impl Decoder for RadarDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK_MAX).floor() as usize).max(1);
        let r = fs / d as f64;
        if !self.dec.configure(fs, d, 0.42 * r) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.n = 0;
        self.mean = 0.0;
        self.var = 0.0;
        self.warm = 0;
        self.inp = false;
        self.pul.clear();
        self.next_report = REPORT_SEC;
        self.have = false;
        self.cls.clear();
        self.cand.clear();
        self.cnt = 0;
        self.pri = 0.0;
        self.pw = 0.0;
        self.scan = 0.0;
        self.beam_deg = 0.0;
        self.prf_hz = 0.0;
        self.spread = 0.0;
        self.if_hz = 0.0;
        self.level_db = -120.0;
        self.n_pulses = 0;
        self.last_pulse_t = -1e9;
        self.spacings.clear();
        self.stag_us.clear();
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            if let Some(a) = self.dec.push(s) {
                self.step(a, out);
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.have {
            t.headline = "waiting for data".into();
            return;
        }
        t.headline = if self.cls.is_empty() {
            if self.n_pulses > 0 {
                "pulses seen, no steady emitter".into()
            } else {
                "no pulses".into()
            }
        } else {
            format!(
                "{}, PRI {:.1} us ({:.1} Hz), width {:.2} us{}",
                self.cls,
                self.pri * 1e6,
                self.prf_hz,
                self.pw * 1e6,
                if self.scan > 0.0 {
                    format!(", scan {:.2} s", self.scan)
                } else {
                    String::new()
                }
            )
        };
        t.fact("pulses counted", format!("{}", self.n_pulses));
        if self.cls.is_empty() {
            return;
        }
        t.fact(
            "PRI",
            format!(
                "{:.2} us mean, PRF {:.2} Hz, spread {:.2} %",
                self.pri * 1e6,
                self.prf_hz,
                self.spread * 100.0
            ),
        );
        t.fact("PRI type", self.cls.clone());
        if !self.stag_us.is_empty() {
            let s: Vec<String> = self
                .stag_us
                .iter()
                .map(|v| format!("{:.2}", v * 1e6))
                .collect();
            t.fact("stagger spacings", format!("{} us", s.join(", ")));
        }
        t.fact(
            "pulse width (half power)",
            format!("{:.3} us", self.pw * 1e6),
        );
        t.fact(
            "frequency inside the pulse",
            if self.if_hz.is_nan() {
                "not measurable (pulses under 2.5 microseconds at this rate)".into()
            } else {
                format!("{:+.1} kHz from the tuned frequency", self.if_hz / 1000.0)
            },
        );
        t.fact("pulse level", format!("{:.1} dB (relative)", self.level_db));
        t.fact(
            "antenna scan",
            if self.scan > 0.0 {
                format!("{:.2} s per turn ({:.1} rpm)", self.scan, 60.0 / self.scan)
            } else {
                "not seen".into()
            },
        );
        if self.scan > 0.0 && self.beam_deg > 0.0 {
            t.fact("antenna beamwidth", format!("{:.2} deg", self.beam_deg));
        }
        if !self.spacings.is_empty() && self.pri > 0.0 {
            const BINS: usize = 40;
            let mut cnt = vec![0f64; BINS];
            let lo = 0.5 * self.pri;
            let bw = self.pri / BINS as f64;
            for v in &self.spacings {
                let b = ((v - lo) / bw).floor();
                if b >= 0.0 && (b as usize) < BINS {
                    cnt[b as usize] += 1.0;
                }
            }
            t.plots.push(Plot {
                title: "PRI histogram".into(),
                x: "spacing between pulses us".into(),
                y: "count".into(),
                pts: (0..BINS)
                    .map(|b| ((lo + (b as f64 + 0.5) * bw) * 1e6, cnt[b]))
                    .collect(),
            });
        }
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Measure,
        RATE,
        Box::new(RadarDec::new()),
    ))
}

mod generator;
mod report;
pub use generator::*;

#[cfg(test)]
mod tests;
