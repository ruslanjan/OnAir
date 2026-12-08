// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Radar pulse analyser (port of `core/src/x40/x40_radar.cpp`): the pulses of one dominant pulsed emitter are found in the
//! envelope and measured (half-power width, time of arrival, level, carrier inside the pulse). The spacings are classified
//! (constant, staggered with 2 - 8 positions, jittered, irregular); the pulse level over the last 30 s gives the antenna
//! scan period and the beamwidth. It measures the emitter; it says nothing of what the radar is.

use crate::common::*;
use onair_core::{Generator, ModeId, Receiver};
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

    fn report(&mut self, t: f64, out: &mut Sink) {
        self.have = true;
        while self.pul.front().is_some_and(|p| p.t < t - SCAN_WINDOW) {
            self.pul.pop_front();
        }
        let w: Vec<Pulse> = self
            .pul
            .iter()
            .copied()
            .filter(|p| p.t > t - PRI_WINDOW)
            .collect();
        let mut cls = String::new();
        let (mut pri, mut spread, mut stag) = (0f64, 0f64, 0usize);
        if w.len() >= 12 {
            let mut d: Vec<f64> = w.windows(2).map(|p| p[1].t - p[0].t).collect();
            let md0 = median(d.clone());
            d.retain(|v| *v < 3.0 * md0);
            if d.len() < 10 {
                self.cnt = 0;
                self.cand.clear();
                return;
            }
            let md = median(d.clone());
            let within = d.iter().filter(|v| (*v - md).abs() < 0.006 * md).count();
            if within as f64 >= 0.85 * d.len() as f64 {
                cls = "constant PRI".into();
                pri = md;
            } else {
                for nn in 2..=8 {
                    let (mut ok, mut tot) = (0, 0);
                    for i in 0..d.len().saturating_sub(nn) {
                        tot += 1;
                        if (d[i] - d[i + nn]).abs() < 0.006 * d[i] {
                            ok += 1;
                        }
                    }
                    if tot >= 8 && ok as f64 >= 0.85 * tot as f64 {
                        stag = nn;
                        break;
                    }
                }
                if stag > 0 {
                    pri = d.iter().sum::<f64>() / d.len() as f64;
                    cls = format!("staggered PRI, {stag} positions");
                    let mut sorted: Vec<f64> = d[..d.len().min(stag)].to_vec();
                    sorted.sort_by(|a, b| a.total_cmp(b));
                    spread = (sorted[sorted.len() - 1] - sorted[0]) / pri;
                } else {
                    let (mut s, mut s2, mut k) = (0f64, 0f64, 0usize);
                    for &v in &d {
                        if v > 0.5 * md && v < 1.5 * md {
                            s += v;
                            s2 += v * v;
                            k += 1;
                        }
                    }
                    if k as f64 >= 0.7 * d.len() as f64 {
                        let m = s / k as f64;
                        let sd = (s2 / k as f64 - m * m).max(0.0).sqrt();
                        pri = m;
                        spread = sd / m;
                        cls = if sd / m < 0.12 {
                            "jittered PRI"
                        } else {
                            "irregular PRI"
                        }
                        .into();
                    }
                }
            }
            if cls == "constant PRI" {
                spread = 0.0;
            }
            if !cls.is_empty() {
                self.stag_us = if stag > 0 {
                    stagger_means(&d, stag)
                } else {
                    Vec::new()
                };
                self.spacings = d;
            } else {
                self.stag_us.clear();
            }
        }
        if cls.is_empty() {
            self.cnt = 0;
            self.cand.clear();
            if !self.cls.is_empty() && t - self.last_pulse_t > 3.0 {
                self.cls.clear();
                out.row("Emitter", "gone", "no pulses for 3 s", self.level_db);
            }
            return;
        }
        let ws: Vec<f64> = w.iter().map(|p| p.w).collect();
        let fs: Vec<f64> = w.iter().filter(|p| !p.f.is_nan()).map(|p| p.f).collect();
        let amp = w.iter().map(|p| p.amp).sum::<f64>() / w.len() as f64;
        self.pw = median(ws);
        self.if_hz = if fs.len() >= 5 { median(fs) } else { f64::NAN };
        self.level_db = 20.0 * ((amp.max(1e-12)) as f32 / self.mean.max(1e-12)).log10();
        self.pri = pri;
        self.prf_hz = 1.0 / pri;
        self.spread = spread;
        self.scan = self.scan_period();
        self.beam_deg = if self.scan > 0.0 {
            self.beamwidth_deg()
        } else {
            0.0
        };
        let fq = if self.if_hz.is_nan() { 0.0 } else { self.if_hz };
        let same = !self.cls.is_empty()
            && cls == self.cls
            && (pri - self.last_pri).abs() < 0.02 * self.last_pri;
        if same {
            self.last_pri += 0.2 * (pri - self.last_pri);
            self.cnt = 0;
            self.cand.clear();
            out.good(self.level_db, fq);
        } else {
            if self.cand == cls && (pri - self.cand_pri).abs() < 0.02 * self.cand_pri {
                self.cnt += 1;
            } else {
                self.cand = cls.clone();
                self.cand_pri = pri;
                self.cnt = 1;
            }
            if self.cnt >= 2 {
                self.cls = cls.clone();
                self.last_pri = pri;
                self.cnt = 0;
                self.cand.clear();
                out.good(self.level_db, fq);
                let inside = if self.if_hz.is_nan() {
                    "carrier inside the pulse not measurable".to_owned()
                } else {
                    format!("{:+.0} kHz from the tuned frequency", self.if_hz / 1000.0)
                };
                let sc = if self.scan > 0.0 {
                    format!(", antenna turn {:.2} s", self.scan)
                } else {
                    String::new()
                };
                out.row(
                    "Emitter",
                    format!("{:.0} Hz", self.prf_hz),
                    format!(
                        "{}, PRI {:.2} us (PRF {:.1} Hz), pulse width {:.3} us, {}{}",
                        cls,
                        pri * 1e6,
                        self.prf_hz,
                        self.pw * 1e6,
                        inside,
                        sc
                    ),
                    self.level_db,
                );
            }
        }
    }

    fn beamwidth_deg(&self) -> f64 {
        let p = &self.pul;
        if p.len() < 3 || self.scan <= 0.0 {
            return 0.0;
        }
        let peak = p.iter().map(|q| q.amp).fold(0.0, f64::max);
        let half = peak * std::f64::consts::FRAC_1_SQRT_2;
        let cross = |a: usize, b: usize| {
            let d = p[b].amp - p[a].amp;
            let f = if d.abs() > 1e-12 {
                ((half - p[a].amp) / d).clamp(0.0, 1.0)
            } else {
                0.5
            };
            p[a].t + f * (p[b].t - p[a].t)
        };
        let mut runs = Vec::new();
        let (mut inr, mut t_start, mut cnt) = (false, 0f64, 0usize);
        for k in 0..p.len() {
            let above = p[k].amp >= half;
            if above && !inr {
                inr = true;
                cnt = 0;
                t_start = if k > 0 { cross(k - 1, k) } else { p[k].t };
            }
            if above {
                cnt += 1;
            } else if inr {
                inr = false;
                if cnt >= 3 {
                    runs.push(cross(k - 1, k) - t_start);
                }
            }
        }
        if runs.is_empty() {
            return 0.0;
        }
        let dwell = median(runs);
        if dwell > 0.5 * self.scan {
            return 0.0;
        }
        dwell * 360.0 / self.scan
    }

    fn scan_period(&self) -> f64 {
        let p = &self.pul;
        if p.len() < 100 {
            return 0.0;
        }
        let t0 = p[0].t;
        let t1 = p[p.len() - 1].t;
        if t1 - t0 < 6.0 {
            return 0.0;
        }
        let dt = 0.02;
        let m = ((t1 - t0) / dt) as usize;
        if m < 200 {
            return 0.0;
        }
        let mut s = vec![0f64; m];
        let mut c = vec![0u32; m];
        for q in p {
            let i = ((q.t - t0) / dt) as usize;
            if i < m {
                s[i] = s[i].max(q.amp);
                c[i] += 1;
            }
        }
        let mut floor_amp = f64::MAX;
        for i in 0..m {
            if c[i] > 0 {
                floor_amp = floor_amp.min(s[i]);
            }
        }
        if floor_amp == f64::MAX {
            return 0.0;
        }
        for i in 0..m {
            s[i] = (if c[i] > 0 { s[i] } else { floor_amp }).max(1e-9).ln();
        }
        let mu = s.iter().sum::<f64>() / m as f64;
        for v in s.iter_mut() {
            *v -= mu;
        }
        let e0: f64 = s.iter().map(|v| v * v).sum();
        if e0 < 1e-9 {
            return 0.0;
        }
        let lmin = (0.8 / dt) as usize;
        let lmax = (m / 2).min((12.0 / dt) as usize);
        if lmax <= lmin {
            return 0.0;
        }
        let mut r = vec![0f64; lmax + 1];
        let (mut best, mut bl) = (0f64, 0usize);
        for l in lmin - 1..=lmax {
            let mut a = 0.0;
            for i in 0..m - l {
                a += s[i] * s[i + l];
            }
            r[l] = a / e0 * m as f64 / (m - l) as f64;
            if l >= lmin && r[l] > best {
                best = r[l];
                bl = l;
            }
        }
        let mn = s.iter().copied().fold(f64::MAX, f64::min);
        let mx = s.iter().copied().fold(f64::MIN, f64::max);
        if best < 0.5 || (mx - mn) * 8.686 < 4.0 {
            return 0.0;
        }
        for l in lmin..=bl {
            if r[l] >= 0.85 * best && r[l] >= r[l - 1] && r[l] >= r[lmax.min(l + 1)] {
                bl = l;
                break;
            }
        }
        bl as f64 * dt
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

/// A pulse train plan.
#[derive(Clone)]
pub struct RadarPlan {
    pub pri: Vec<f64>,
    pub jitter: f64,
    pub pw: f64,
    pub offset_hz: f64,
    pub scan_sec: f64,
    pub lobe_sec: f64,
    pub side_db: f64,
    pub noise_sigma: f64,
    pub snr_db: f64,
}

impl Default for RadarPlan {
    fn default() -> Self {
        RadarPlan {
            pri: vec![1e-3],
            jitter: 0.0,
            pw: 1e-6,
            offset_hz: 0.0,
            scan_sec: 0.0,
            lobe_sec: 0.012,
            side_db: -40.0,
            noise_sigma: 1.0,
            snr_db: 25.0,
        }
    }
}

/// Streams a pulse train with noise.
pub struct RadarGen {
    plan: RadarPlan,
    fs: f64,
    i: u64,
    next_t: f64,
    k: usize,
    cur: Option<(f64, f64)>,
    rng: Rng,
    jr: Rng,
}

impl RadarGen {
    pub fn new(plan: RadarPlan, fs: f64, seed: u64) -> Self {
        RadarGen {
            plan,
            fs,
            i: 0,
            next_t: 0.05,
            k: 0,
            cur: None,
            rng: Rng::new(seed),
            jr: Rng::new(seed + 100),
        }
    }
    pub fn sample(&mut self) -> C32 {
        let t = self.i as f64 / self.fs;
        self.i += 1;
        let p = &self.plan;
        if t >= self.next_t {
            let a0 = p.noise_sigma * 10f64.powf(p.snr_db / 20.0);
            let mut amp = a0;
            if p.scan_sec > 0.0 {
                let ph = self.next_t % p.scan_sec - p.scan_sec / 2.0;
                amp = a0
                    * (10f64.powf(p.side_db / 20.0))
                        .max((-0.5 * ph * ph / (p.lobe_sec * p.lobe_sec)).exp());
            }
            self.cur = Some((self.next_t, amp));
            let pri = p.pri[self.k % p.pri.len()];
            self.k += 1;
            self.next_t += pri * (1.0 + p.jitter * self.jr.gauss() * 0.5);
        }
        let mut v = self.rng.cnoise(p.noise_sigma);
        if let Some((t0, amp)) = self.cur {
            let tt = t - t0;
            if tt > p.pw + 2.0 / self.fs {
                self.cur = None;
            } else if tt >= 0.0 {
                let edge = (tt.min(p.pw - tt) * self.fs / 1.5).min(1.0);
                let g = (0.5 + edge).clamp(0.0, 1.0);
                let ph = 2.0 * PI * p.offset_hz * tt;
                v += C32::new((amp * g * ph.cos()) as f32, (amp * g * ph.sin()) as f32);
            }
        }
        v
    }
}

pub fn generator() -> Box<dyn Generator> {
    let plan = RadarPlan {
        pri: vec![1.1e-3],
        pw: 3e-6,
        offset_hz: 150e3,
        scan_sec: 2.4,
        lobe_sec: 0.02,
        noise_sigma: 0.05,
        ..RadarPlan::default()
    };
    let mut g = RadarGen::new(plan, RATE, 4);
    Box::new(FnGen {
        id: ID,
        f: move || g.sample(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    fn run_plan(plan: RadarPlan, sec: f64, block: usize) -> onair_core::RxOutput {
        let mut g = RadarGen::new(plan, RATE, 5);
        let mut rx = receiver();
        let mut all = onair_core::RxOutput::default();
        let n = (RATE * sec) as usize;
        let mut done = 0;
        let mut buf = vec![C32::default(); block];
        while done < n {
            let m = block.min(n - done);
            for v in buf[..m].iter_mut() {
                *v = g.sample();
            }
            let mut o = onair_core::RxOutput::default();
            rx.process(&buf[..m], &mut o);
            all.tables.append(&mut o.tables);
            all.text.append(&mut o.text);
            done += m;
        }
        all
    }

    #[test]
    fn constant_and_stagger() {
        let o = run_plan(
            RadarPlan {
                offset_hz: 120e3,
                pw: 3e-6,
                ..RadarPlan::default()
            },
            5.0,
            8192,
        );
        assert_eq!(fact(&o, "PRI type"), "constant PRI");
        let pri = fact_num(&o, "PRI");
        assert!((pri - 1000.0).abs() < 2.0, "{pri}");
        let pw = fact_num(&o, "pulse width (half power)");
        assert!((pw - 3.0).abs() < 0.4, "{pw}");
        let f = fact_num(&o, "frequency inside the pulse");
        assert!((f - 120.0).abs() < 15.0, "{f}");
        let o = run_plan(
            RadarPlan {
                pri: vec![900e-6, 1000e-6, 1150e-6],
                ..RadarPlan::default()
            },
            5.0,
            8192,
        );
        assert_eq!(fact(&o, "PRI type"), "staggered PRI, 3 positions");
        let o = run_plan(
            RadarPlan {
                jitter: 0.08,
                ..RadarPlan::default()
            },
            5.0,
            8192,
        );
        assert_eq!(fact(&o, "PRI type"), "jittered PRI");
    }

    #[test]
    fn scan_period() {
        let o = run_plan(
            RadarPlan {
                pri: vec![500e-6],
                scan_sec: 2.4,
                lobe_sec: 0.05,
                snr_db: 30.0,
                ..RadarPlan::default()
            },
            16.0,
            8192,
        );
        let s = fact_num(&o, "antenna scan");
        assert!((s - 2.4).abs() < 0.1, "{s}: {}", fact(&o, "antenna scan"));
    }

    #[test]
    fn blocks_noise_robust() {
        let a = run_plan(RadarPlan::default(), 4.0, 37);
        let b = run_plan(RadarPlan::default(), 4.0, 4096);
        assert_eq!(fact(&a, "PRI"), fact(&b, "PRI"));
        assert_eq!(events(&a), events(&b));
        let o = run_plan(
            RadarPlan {
                snr_db: -100.0,
                ..RadarPlan::default()
            },
            6.0,
            8192,
        );
        assert!(o.text.is_empty(), "{:?}", o.text);
        robustness(receiver(), RATE);
    }
}
