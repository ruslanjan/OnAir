// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! HF beacon detection. Port of core/src/hfbeacon/hfbeacon_dsp.cpp.
//!
//! Stage 1 is a Hann-windowed FFT of N samples without overlap (N the largest power of two <= rate / 1500): bin k of
//! successive frames is the signal around fc + k * rate / N at 1500 .. 3000 Hz. Stage 2 takes 32 of those samples per
//! watched bin, hops 16, and makes a 32 point spectrum. For each beacon the power of the three bins at its frequency is
//! compared with a low quantile of the other bins (the local noise floor): x = (S3 - 3 Nb) / Nb, and
//! SNR(100 Hz) = x * gain / 32 * rate1 / 100, gain = 1.5 / (the Hann passband shape at the tone's place in the bin).
//! Beacons of one kind are then told from random carriers by their keying:
//!  - NCDXF/IARU: the 10 s slot of the band gives the beacon; the callsign must be keyed and the first dash (100 W) seen;
//!    the four dash windows give the power steps.
//!  - single letters: the on/off runs are fitted to the Morse of the marker (unit from the short gaps), two clean repeats.
//!  - Long Dashes: runs of 2.2 .. 3.6 s repeating at the 27 s cycle (or in step with another frequency's dash).
//!  - carriers (user entries): steady energy.

use super::list::{
    BAND_NAMES, Beacon, Kind, NCDXF_SLOT_SEC, band_index_of, morse_of, ncdxf_beacon_at, search_of,
};
use crate::common::{FftPlan, clean, great_circle};
use onair_core::Complex32;
use std::collections::{HashMap, VecDeque};

const KM: usize = 32;
const KHOP: usize = 16;
const RING_CAP: usize = 4096;
const SNR_DASH: f64 = 1.0;
const DAY: f64 = 86_400.0;

/// The mean of n unit exponentials over the expected value of their r-th smallest (1-based).
fn rank_to_mean(n: usize, r: usize) -> f64 {
    let e: f64 = (0..r).map(|i| 1.0 / (n - i) as f64).sum();
    1.0 / e
}

/// Stage 1 passband of a Hann window at a fraction `d` of a bin from the bin centre, power relative to the centre.
fn hann_shape(d: f64) -> f64 {
    let pd = std::f64::consts::PI * d;
    let r = (if d.abs() < 1e-9 { 1.0 } else { pd.sin() / pd }) / (1.0 - d * d);
    r * r
}
fn gain_at(d: f64) -> f64 {
    1.5 / hann_shape(d)
}

/// SNR in 100 Hz from the mean excess x (in noise bins) at the stage 2 settings.
pub fn snr_from_excess(x: f64, rate1: f64, gain: f64) -> f64 {
    let v = x.max(1e-3) * gain / KM as f64 * rate1 / 100.0;
    10.0 * v.log10()
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct HistPt {
    pub t: f64,
    pub snr: f32,
    pub heard: bool,
}

#[derive(Debug, Clone, Copy, Default)]
struct Run {
    t0: f64,
    dur: f64,
    on: bool,
    mean: f32,
}

#[derive(Debug, Clone, Copy)]
struct DashEv {
    t0: f64,
    snr: f32,
}

#[derive(Debug, Clone)]
struct Stat {
    last_heard: f64,
    last_energy: f64,
    snr: f32,
    conf: i32,
    steps: i32,
    step_snr: [f32; 4],
    hist: VecDeque<HistPt>,
    minute: f64,
    min_snr: f32,
    min_heard: bool,
    dash: VecDeque<DashEv>,
    note: String,
}

impl Default for Stat {
    fn default() -> Self {
        Stat {
            last_heard: 0.0,
            last_energy: 0.0,
            snr: f32::NAN,
            conf: 0,
            steps: 0,
            step_snr: [f32::NAN; 4],
            hist: VecDeque::new(),
            minute: -1.0,
            min_snr: f32::NAN,
            min_heard: false,
            dash: VecDeque::new(),
            note: String::new(),
        }
    }
}

#[derive(Debug, Clone)]
struct Meas {
    wide: bool,
    j0: usize,
    w: i32,
    kind: Kind,
    band: i32,
    bs: Vec<usize>,
    xr: Vec<f32>,
    nb: f64,
    nb_count: u64,
    on_thr: f32,
    off_thr: f32,
    on: bool,
    streak: i32,
    streak_t: f64,
    on_t0: f64,
    last_end: f64,
    on_sum: f64,
    on_cnt: i32,
    runs: VecDeque<Run>,
    first_fi: u64,
    gain: f64,
    slot_done: f64,
    carrier_t: f64,
    jlock: i32,
    x1: f32,
    x2: f32,
}

#[derive(Debug, Clone)]
struct Group {
    k: usize,
    y: [Complex32; KM],
    wr: usize,
    count: usize,
    since: usize,
    meas: Vec<usize>,
}

/// What the analyser knows of one beacon.
#[derive(Debug, Clone, Default)]
pub struct HfbState {
    pub in_span: bool,
    pub heard: bool,
    /// 0 nothing, 1 energy or a partial match, 2 identified by its keying.
    pub conf: i32,
    pub snr: f32,
    pub steps: i32,
    pub step_snr: [f32; 4],
    pub last_heard: f64,
    pub best1h: f32,
    pub best24h: f32,
    pub spark: Vec<f32>,
    pub note: String,
    pub dist_km: f64,
    pub bearing: f64,
}

#[derive(Debug, Clone, Default)]
pub struct HfbBand {
    pub name: &'static str,
    pub total: i32,
    pub in_span: i32,
    pub heard: i32,
    pub best_km: f64,
}

/// A snapshot of the analyser.
#[derive(Debug, Clone, Default)]
pub struct HfbTelemetry {
    pub configured: bool,
    pub now_utc: f64,
    pub span_lo_hz: f64,
    pub span_hi_hz: f64,
    pub channels: usize,
    pub power_db: f64,
    pub heard_now: i32,
    pub beacons: Vec<HfbState>,
    pub bands: Vec<HfbBand>,
    pub history: Vec<HistPt>,
}

/// The HF beacon analyser (usable on its own: the tests drive it directly).
pub struct Analyzer {
    list: Vec<Beacon>,
    stat: Vec<Stat>,
    meas: Vec<Meas>,
    groups: Vec<Group>,
    rate: f64,
    center: f64,
    t_start: f64,
    ppm: f64,
    clock_off: f64,
    dt: f64,
    r1: f64,
    clock_valid: bool,
    obs: Option<(f64, f64)>,
    sel: Option<usize>,
    n: usize,
    fi: u64,
    frames: u64,
    false_runs: u64,
    power_db: f64,
    w1: Vec<f32>,
    w2: [f32; KM],
    fft1: Option<FftPlan>,
    fft2: FftPlan,
    fbuf: Vec<Complex32>,
    tmp2: Vec<Complex32>,
    fpos: usize,
    configured: bool,
    all_dash: VecDeque<(usize, DashEv)>,
}

impl Default for Analyzer {
    fn default() -> Self {
        Self::new()
    }
}

impl Analyzer {
    pub fn new() -> Analyzer {
        let mut w2 = [0f32; KM];
        for (i, w) in w2.iter_mut().enumerate() {
            *w =
                (0.5 * (1.0 - (std::f64::consts::TAU * (i as f64 + 0.5) / KM as f64).cos())) as f32;
        }
        Analyzer {
            list: Vec::new(),
            stat: Vec::new(),
            meas: Vec::new(),
            groups: Vec::new(),
            rate: 0.0,
            center: 0.0,
            t_start: 0.0,
            ppm: 0.0,
            clock_off: 0.0,
            dt: 0.0,
            r1: 0.0,
            clock_valid: false,
            obs: None,
            sel: None,
            n: 0,
            fi: 0,
            frames: 0,
            false_runs: 0,
            power_db: -200.0,
            w1: Vec::new(),
            w2,
            fft1: None,
            fft2: FftPlan::new(KM),
            fbuf: Vec::new(),
            tmp2: vec![Complex32::default(); KM],
            fpos: 0,
            configured: false,
            all_dash: VecDeque::new(),
        }
    }

    /// A new list; the stats of beacons that stay (same name and frequency) are kept.
    pub fn set_beacons(&mut self, b: Vec<Beacon>) {
        let mut old: HashMap<(String, i64), Stat> = HashMap::new();
        for (i, x) in self.list.iter().enumerate() {
            old.insert(
                (x.name.clone(), (x.khz * 1000.0).round() as i64),
                std::mem::take(&mut self.stat[i]),
            );
        }
        self.list = b;
        self.stat = self
            .list
            .iter()
            .map(|x| {
                old.remove(&(x.name.clone(), (x.khz * 1000.0).round() as i64))
                    .unwrap_or_default()
            })
            .collect();
        self.all_dash.clear();
        self.rebuild();
    }

    /// Restart the signal processing (a retune, a new rate): the stats, histories and the clock settings stay.
    pub fn configure(&mut self, rate: f64, center: f64, origin_utc: f64, clock_valid: bool) {
        let ok = rate.is_finite()
            && rate > 0.0
            && rate < 1e9
            && center.is_finite()
            && origin_utc.is_finite();
        self.rate = if ok { rate } else { 0.0 };
        self.center = if center.is_finite() { center } else { 0.0 };
        self.t_start = if origin_utc.is_finite() {
            origin_utc
        } else {
            0.0
        };
        self.clock_valid = clock_valid;
        self.configured = ok;
        self.fi = 0;
        self.all_dash.clear();
        self.rebuild();
    }
    /// A signal at f is looked for at f * (1 + ppm * 1e-6).
    pub fn set_ppm(&mut self, ppm: f64) {
        if ppm.is_finite() && ppm != self.ppm {
            self.ppm = ppm;
            self.rebuild();
        }
    }
    /// The computer clock is `s` seconds ahead of true UTC.
    pub fn set_clock_offset(&mut self, s: f64) {
        if s.is_finite() {
            self.clock_off = s;
            for m in &mut self.meas {
                m.slot_done = -1.0;
            }
        }
    }
    pub fn set_observer(&mut self, obs: Option<(f64, f64)>) {
        self.obs = obs;
    }
    pub fn set_selected(&mut self, i: Option<usize>) {
        self.sel = i;
    }
    pub fn beacons(&self) -> &[Beacon] {
        &self.list
    }
    pub fn rate1(&self) -> f64 {
        self.r1
    }
    /// Runs started in all channels (tests: noise must start few).
    pub fn false_runs(&self) -> u64 {
        self.false_runs
    }
    /// The stats and histories.
    pub fn clear(&mut self) {
        for s in &mut self.stat {
            *s = Stat::default();
        }
        self.all_dash.clear();
    }

    fn rebuild(&mut self) {
        self.meas.clear();
        self.groups.clear();
        if !self.configured || self.rate <= 0.0 {
            return;
        }
        let mut n = 8usize;
        while (n * 2) as f64 <= self.rate / 1500.0 && n < 16384 {
            n *= 2;
        }
        self.n = n;
        self.r1 = self.rate / n as f64;
        self.dt = KHOP as f64 / self.r1;
        if self.fft1.as_ref().is_none_or(|f| f.len() != n) {
            self.fft1 = Some(FftPlan::new(n));
        }
        self.w1 = (0..n)
            .map(|i| {
                (0.5 * (1.0 - (std::f64::consts::TAU * (i as f64 + 0.5) / n as f64).cos())) as f32
            })
            .collect();
        self.fbuf = vec![Complex32::default(); n];
        self.fpos = 0;
        let b1 = self.r1;
        let mut by_key: HashMap<(i64, i64, bool, bool), usize> = HashMap::new();
        let mut by_bin: HashMap<usize, usize> = HashMap::new();
        for (bi, b) in self.list.iter().enumerate() {
            let f = b.khz * 1e3 * (1.0 + self.ppm * 1e-6);
            let d = f - self.center;
            let search = search_of(b);
            if !d.is_finite() || d.abs() > 0.4 * self.rate - 3000.0 || d.abs() < 3.2 * b1 {
                continue;
            }
            let wide = search > 300.0;
            let key = (
                (f * 10.0).round() as i64,
                search as i64,
                wide,
                b.kind == Kind::Ncdxf,
            );
            let mi = if let Some(&mi) = by_key.get(&key) {
                mi
            } else {
                let k = (d / b1).round() as i64;
                let e = d - k as f64 * b1;
                let bin_hz = self.r1 / KM as f64;
                let j0 = ((e / bin_hz).round() as i64).rem_euclid(KM as i64) as usize;
                let w = if wide {
                    ((KM / 2 - 2) as i32).min((search / bin_hz).ceil() as i32)
                } else {
                    0
                };
                let on_thr = if wide { 14.0 } else { 9.0 };
                let gk = k.rem_euclid(n as i64) as usize;
                let g = *by_bin.entry(gk).or_insert_with(|| {
                    self.groups.push(Group {
                        k: gk,
                        y: [Complex32::default(); KM],
                        wr: 0,
                        count: 0,
                        since: 0,
                        meas: Vec::new(),
                    });
                    self.groups.len() - 1
                });
                self.meas.push(Meas {
                    wide,
                    j0,
                    w,
                    kind: b.kind,
                    band: if b.kind == Kind::Ncdxf {
                        b.ncdxf_band
                    } else {
                        -1
                    },
                    bs: Vec::new(),
                    xr: vec![0.0; RING_CAP],
                    nb: 0.0,
                    nb_count: 0,
                    on_thr,
                    off_thr: on_thr * 0.4,
                    on: false,
                    streak: 0,
                    streak_t: 0.0,
                    on_t0: 0.0,
                    last_end: 0.0,
                    on_sum: 0.0,
                    on_cnt: 0,
                    runs: VecDeque::new(),
                    first_fi: self.fi,
                    gain: gain_at(e / b1),
                    slot_done: -1.0,
                    carrier_t: 0.0,
                    jlock: -1,
                    x1: 0.0,
                    x2: 0.0,
                });
                let mi = self.meas.len() - 1;
                self.groups[g].meas.push(mi);
                by_key.insert(key, mi);
                mi
            };
            self.meas[mi].bs.push(bi);
        }
    }

    fn t_of(&self, i: u64) -> f64 {
        self.t_start + (i + 1) as f64 * self.dt
    }
    fn true_of(&self, t: f64) -> f64 {
        t - self.clock_off
    }

    fn mean_x(&self, m: &Meas, ta: f64, tb: f64) -> f32 {
        if self.fi == 0 || self.dt <= 0.0 {
            return f32::NAN;
        }
        let mut i0 = ((ta - self.t_start) / self.dt).ceil() as i64 - 1;
        let mut i1 = ((tb - self.t_start) / self.dt).floor() as i64 - 1;
        let fi = self.fi as i64;
        let floor = if fi > RING_CAP as i64 {
            fi - RING_CAP as i64 + 1
        } else {
            0
        };
        i0 = i0.max((m.first_fi as i64).max(floor));
        i1 = i1.min(fi - 1);
        if i1 < i0 {
            return f32::NAN;
        }
        let s: f64 = (i0..=i1).map(|i| m.xr[i as usize % RING_CAP] as f64).sum();
        (s / (i1 - i0 + 1) as f64) as f32
    }

    fn flush_minute(s: &mut Stat, minute: f64) {
        if s.minute >= 0.0 {
            let p = HistPt {
                t: s.minute + 30.0,
                snr: if s.min_heard { s.min_snr } else { f32::NAN },
                heard: s.min_heard,
            };
            s.hist.push_back(p);
            while s.hist.front().is_some_and(|f| f.t < p.t - DAY) {
                s.hist.pop_front();
            }
        }
        s.minute = minute;
        s.min_snr = f32::NAN;
        s.min_heard = false;
    }

    fn mark_heard(&mut self, bi: usize, t: f64, snr: f32, conf: i32) {
        let ncdxf = self.list[bi].kind == Kind::Ncdxf;
        let s = &mut self.stat[bi];
        s.last_heard = t;
        s.snr = snr;
        s.conf = conf;
        if !ncdxf {
            let mn = (t / 60.0).floor() * 60.0;
            if mn != s.minute {
                Self::flush_minute(s, mn);
            }
            s.min_heard = true;
            if s.min_snr.is_nan() || snr > s.min_snr {
                s.min_snr = snr;
            }
        }
    }

    /// Fits the last runs to the Morse of `letter`: (matching, non-matching complete letters, the unit).
    fn letter_match(m: &Meas, letter: char) -> (i32, i32, f64) {
        let n = m.runs.len();
        let r: Vec<Run> = m.runs.iter().skip(n.saturating_sub(60)).copied().collect();
        let mut offs: Vec<f64> = r.iter().filter(|x| !x.on).map(|x| x.dur).collect();
        if offs.len() < 3 {
            return (0, 0, 0.0);
        }
        offs.sort_by(f64::total_cmp);
        let short: Vec<f64> = offs
            .iter()
            .copied()
            .filter(|&o| o <= 1.6 * offs[0])
            .collect();
        let u = short.iter().sum::<f64>() / short.len().max(1) as f64;
        if !(0.03..=0.7).contains(&u) {
            return (0, 0, u);
        }
        let mut g: Vec<String> = Vec::new();
        let mut cur = String::new();
        let mut started = false;
        for x in &r {
            if x.on {
                cur.push(if x.dur < 2.0 * u { '.' } else { '-' });
            } else if x.dur > 2.0 * u {
                if started {
                    g.push(std::mem::take(&mut cur));
                }
                cur.clear();
                started = true;
            }
        }
        let want = morse_of(letter);
        let from = g.len().saturating_sub(8);
        let (mut ok, mut bad) = (0, 0);
        for x in &g[from..] {
            if x == want {
                ok += 1;
            } else {
                bad += 1;
            }
        }
        (ok, bad, u)
    }

    fn eval_letter(&mut self, mi: usize, t: f64) {
        let bs = self.meas[mi].bs.clone();
        for bi in bs {
            let letter = self.list[bi].letter;
            let (ok, bad, u) = Self::letter_match(&self.meas[mi], letter);
            if ok >= 2 && bad * 3 <= ok {
                let m = &self.meas[mi];
                let on: Vec<f32> = m
                    .runs
                    .iter()
                    .rev()
                    .filter(|r| r.on)
                    .take(12)
                    .map(|r| r.mean)
                    .collect();
                let mean = if on.is_empty() {
                    0.0
                } else {
                    on.iter().map(|&v| v as f64).sum::<f64>() / on.len() as f64
                };
                let snr = snr_from_excess(mean, self.r1, m.gain) as f32;
                self.mark_heard(bi, t, snr, 2);
                self.stat[bi].note = format!("'{}' keyed, unit {:.0} ms", letter, u * 1000.0);
            } else if !self.meas[mi].runs.is_empty() {
                let s = &mut self.stat[bi];
                s.last_energy = t;
                if !s.note.starts_with('e') {
                    s.note = "energy, keying not matched".into();
                }
            }
        }
    }

    fn eval_dash(&mut self, mi: usize, run: Run) {
        if !(2.2..=3.6).contains(&run.dur) {
            return;
        }
        fn circ_diff(a: f64, b: f64) -> f64 {
            let d = (a - b).rem_euclid(27.0);
            d.min(27.0 - d)
        }
        fn phases(idx0: i32, t0: f64) -> Vec<f64> {
            let mut ph = vec![(t0 - 3.0 * idx0 as f64 + 54.0).rem_euclid(27.0)];
            if idx0 == 0 {
                ph.push((t0 - 3.0 + 54.0).rem_euclid(27.0));
            }
            ph
        }
        let bs = self.meas[mi].bs.clone();
        let gain = self.meas[mi].gain;
        for bi in bs {
            let dash_idx = self.list[bi].dash_idx;
            let ev = DashEv {
                t0: run.t0,
                snr: snr_from_excess(run.mean as f64, self.r1, gain) as f32,
            };
            let mut confirm = false;
            for o in &self.stat[bi].dash {
                let d = ev.t0 - o.t0;
                if (1..=4).any(|k| (d - 27.0 * k as f64).abs() < 0.9) {
                    confirm = true;
                }
                if dash_idx == 0 && ((d - 3.0).abs() < 0.5 || (d - 24.0).abs() < 0.9) {
                    confirm = true;
                }
            }
            let mine = phases(dash_idx, ev.t0);
            let mut cross = false;
            let others: Vec<(usize, DashEv)> = self.all_dash.iter().copied().collect();
            for (ob, oe) in others {
                if ob == bi || ev.t0 - oe.t0 > 100.0 || ev.t0 - oe.t0 < -1.0 {
                    continue;
                }
                let theirs = phases(self.list[ob].dash_idx, oe.t0);
                if mine
                    .iter()
                    .any(|&a| theirs.iter().any(|&c| circ_diff(a, c) < 0.6))
                {
                    cross = true;
                }
                if cross {
                    self.mark_heard(ob, run.t0 + run.dur, oe.snr, 2);
                    self.stat[ob].note = "dash in step with another frequency".into();
                }
            }
            let s = &mut self.stat[bi];
            s.dash.push_back(ev);
            while s.dash.front().is_some_and(|f| ev.t0 - f.t0 > 130.0) {
                s.dash.pop_front();
            }
            self.all_dash.push_back((bi, ev));
            while self
                .all_dash
                .front()
                .is_some_and(|f| ev.t0 - f.1.t0 > 120.0)
            {
                self.all_dash.pop_front();
            }
            if confirm || cross {
                self.mark_heard(bi, run.t0 + run.dur, ev.snr, 2);
                self.stat[bi].note = if confirm {
                    "dash repeats on the 27 s cycle".into()
                } else {
                    "dash in step with another frequency".into()
                };
            } else {
                let s = &mut self.stat[bi];
                s.last_energy = run.t0 + run.dur;
                s.note = "dash seen, waiting for the next cycle".into();
            }
        }
    }

    fn eval_carrier(&mut self, mi: usize, t: f64) {
        if t - self.meas[mi].carrier_t < 1.0 {
            return;
        }
        self.meas[mi].carrier_t = t;
        let x = self.mean_x(&self.meas[mi], t - 3.0, t);
        let gain = self.meas[mi].gain;
        for bi in self.meas[mi].bs.clone() {
            if !x.is_nan() && x >= 1.5 {
                let snr = snr_from_excess(x as f64, self.r1, gain) as f32;
                self.mark_heard(bi, t, snr, 2);
            }
        }
    }

    fn eval_slot(&mut self, mi: usize, slot_start: f64) {
        let slot_end = slot_start + NCDXF_SLOT_SEC;
        let m = &self.meas[mi];
        if self.t_of(m.first_fi) > slot_start {
            return;
        }
        let mut t4 = slot_start + 4.4;
        let mut found100 = false;
        let mut call_runs = 0;
        for r in m.runs.iter().filter(|r| r.on) {
            if r.t0 >= slot_start + 0.05
                && r.t0 < slot_start + 3.6
                && r.t0 + r.dur < slot_start + 4.6
            {
                call_runs += 1;
            }
            if !found100
                && r.t0 >= slot_start + 2.8
                && r.t0 < slot_start + 7.0
                && (0.75..=4.6).contains(&r.dur)
            {
                found100 = true;
                t4 = r.t0;
            }
        }
        if found100 {
            // the dash edge: the first frame near the dash's own level, not the threshold crossing
            let lv = self.mean_x(m, t4 + 0.15, t4 + 0.5);
            let i0 = ((t4 - 0.25 - self.t_start) / self.dt).floor() as i64 - 1;
            let i1 = ((t4 + 0.3 - self.t_start) / self.dt).floor() as i64 - 1;
            let mut sm = 0f32;
            let mut i = i0.max(m.first_fi as i64);
            while i <= i1 && i < self.fi as i64 {
                let v = m.xr[i as usize % RING_CAP];
                let w = (v + sm) * 0.5;
                sm = v;
                if lv > 0.0 && w >= 0.5 * lv {
                    t4 = self.t_of(i as u64) - 0.5 * self.dt;
                    break;
                }
                i += 1;
            }
        } else {
            // too weak for a run: the 1 s stretch of highest level after the callsign (the plateau of windows at its top, centred)
            let mut best = -1e9f32;
            let (mut sum, mut n) = (0.0, 0);
            for pass in 0..2 {
                sum = 0.0;
                n = 0;
                let mut tau = slot_start + 2.8;
                while tau <= slot_start + 6.0 {
                    let v = self.mean_x(m, tau + 0.1, tau + 0.9);
                    if !v.is_nan() {
                        if pass == 0 {
                            best = best.max(v);
                        } else if v >= 0.9 * best {
                            sum += tau;
                            n += 1;
                        }
                    }
                    tau += 0.05;
                }
            }
            if n > 0 && best > 0.0 {
                t4 = sum / n as f64;
            }
        }
        let mut mk = [0f32; 4];
        let mut steps = 0;
        let mut contiguous = true;
        for (k, v) in mk.iter_mut().enumerate() {
            *v = self.mean_x(m, t4 + k as f64 + 0.15, t4 + k as f64 + 0.85);
            if contiguous && *v as f64 >= SNR_DASH {
                steps += 1;
            } else {
                contiguous = false;
            }
        }
        let call_ok = call_runs >= 4;
        // too weak to key the on / off detector: the shape of the slot instead (the first dash well above the noise, the
        // callsign before it carrying energy, the quiet after the last dash: a steady carrier fails the last)
        let call_mean = self.mean_x(m, slot_start + 0.1, t4 - 0.3);
        let tail = self.mean_x(m, t4 + 4.3, t4 + 5.7);
        let weak_shape = mk[0] >= 1.4
            && !call_mean.is_nan()
            && !tail.is_nan()
            && call_mean >= 0.3 * mk[0]
            && tail <= 0.4 * mk[0];
        let heard = steps >= 1 && (found100 || call_ok || weak_shape);
        let who = ncdxf_beacon_at(m.band, self.true_of(slot_start) + 1.0);
        let gain = m.gain;
        let r1 = self.r1;
        for bi in m.bs.clone() {
            if self.list[bi].ncdxf_idx != who {
                continue;
            }
            let s = &mut self.stat[bi];
            let mut p = HistPt {
                t: slot_start + 5.0,
                snr: f32::NAN,
                heard: false,
            };
            if heard {
                p.snr = snr_from_excess(mk[0] as f64, r1, gain) as f32;
                p.heard = true;
                s.last_heard = slot_end;
                s.snr = p.snr;
                s.conf = if found100 && call_ok { 2 } else { 1 };
                s.steps = steps;
                for (o, &v) in s.step_snr.iter_mut().zip(&mk) {
                    *o = if v as f64 >= SNR_DASH {
                        snr_from_excess(v as f64, r1, gain) as f32
                    } else {
                        f32::NAN
                    };
                }
                let what = match steps {
                    4.. => "100 W to 0.1 W",
                    3 => "to 1 W",
                    2 => "to 10 W",
                    _ => "100 W only",
                };
                s.note = format!(
                    "{steps} of 4 power steps ({what}){}",
                    if call_ok { ", callsign keyed" } else { "" }
                );
            } else {
                s.steps = 0;
                s.step_snr = [f32::NAN; 4];
                s.note = "slot listened, nothing heard".into();
            }
            s.hist.push_back(p);
            while s.hist.front().is_some_and(|f| f.t < p.t - DAY) {
                s.hist.pop_front();
            }
        }
    }

    fn end_run(&mut self, mi: usize, r0: Run) {
        let mut r = r0;
        if r.on {
            // the level of the run: the middle half (the edges are ramps of the window and the smoothing)
            let c = if r.dur > 0.06 {
                self.mean_x(&self.meas[mi], r.t0 + 0.25 * r.dur, r.t0 + 0.75 * r.dur)
            } else {
                f32::NAN
            };
            if !c.is_nan() {
                r.mean = c;
            }
            self.false_runs += 1;
        }
        let m = &mut self.meas[mi];
        m.runs.push_back(r);
        while m.runs.len() > 90 {
            m.runs.pop_front();
        }
        let kind = m.kind;
        if kind == Kind::Dashes && r.on {
            self.eval_dash(mi, r);
        }
        if kind == Kind::Letter {
            self.eval_letter(mi, r.t0 + r.dur);
        }
    }

    fn spectrum(&mut self, gi: usize) {
        let mut p = [0f64; KM];
        {
            let g = &self.groups[gi];
            for i in 0..KM {
                self.tmp2[i] = g.y[(g.wr + i) % KM] * self.w2[i];
            }
        }
        self.fft2.run(&mut self.tmp2);
        for (j, v) in p.iter_mut().enumerate() {
            *v = self.tmp2[j].norm_sqr() as f64;
        }
        let i = self.fi;
        let t = self.t_of(i);
        let half = 0.5 * self.dt;
        let dt = self.dt;
        for mi in self.groups[gi].meas.clone() {
            let x = {
                let m = &mut self.meas[mi];
                let mut jc = m.j0;
                let s3 = if !m.wide {
                    p[(m.j0 + KM - 1) % KM] + p[m.j0] + p[(m.j0 + 1) % KM]
                } else {
                    let locked = m.on && m.jlock >= 0;
                    let (lo, hi, base) = if locked {
                        (-1, 1, m.jlock)
                    } else {
                        (-m.w, m.w, m.j0 as i32)
                    };
                    let mut s3 = 0.0;
                    for d in lo..=hi {
                        let j = (base + d).rem_euclid(KM as i32) as usize;
                        let sj = p[(j + KM - 1) % KM] + p[j] + p[(j + 1) % KM];
                        if sj > s3 {
                            s3 = sj;
                            jc = j;
                        }
                    }
                    m.jlock = jc as i32;
                    m.gain = gain_at(((jc + KM / 2) % KM) as f64 / KM as f64 - 0.5);
                    s3
                };
                // the noise floor: the 25 % point of the other bins, scaled to a mean
                let mut v: Vec<f64> = (0..KM)
                    .filter(|&j| {
                        let dj = (j as i32 - jc as i32).unsigned_abs() as usize;
                        dj.min(KM - dj) > 2
                    })
                    .map(|j| p[j])
                    .collect();
                let nv = v.len();
                let rk = ((nv + 2) / 4).max(1);
                v.select_nth_unstable_by(rk - 1, f64::total_cmp);
                let nb_inst = v[rk - 1] * rank_to_mean(nv, rk);
                let a = (1.0 - (-dt / 3.0).exp()).max(1.0 / (m.nb_count + 1) as f64);
                m.nb = if m.nb_count == 0 {
                    nb_inst
                } else {
                    m.nb + a * (nb_inst - m.nb)
                };
                m.nb_count += 1;
                let x = if m.nb > 0.0 {
                    ((s3 - 3.0 * m.nb) / m.nb) as f32
                } else {
                    0.0
                };
                let x = if x.is_finite() { x } else { 0.0 };
                m.xr[(i % RING_CAP as u64) as usize] = x;
                x
            };
            let (xs, settled) = {
                let m = &mut self.meas[mi];
                let xs = (x + m.x1 + m.x2) / 3.0;
                m.x2 = m.x1;
                m.x1 = x;
                (xs, m.nb_count >= 20)
            };
            if !settled {
                continue;
            }
            let te = t - dt;
            // on / off runs
            let mut ended: Vec<Run> = Vec::new();
            {
                let m = &mut self.meas[mi];
                if !m.on {
                    if xs > m.on_thr {
                        m.streak += 1;
                        if m.streak == 1 {
                            m.streak_t = te;
                        }
                        if m.streak >= 2 {
                            m.on = true;
                            m.streak = 0;
                            m.on_t0 = m.streak_t - half;
                            m.on_sum = 0.0;
                            m.on_cnt = 0;
                            if m.last_end > 0.0 && m.on_t0 > m.last_end {
                                ended.push(Run {
                                    t0: m.last_end,
                                    dur: m.on_t0 - m.last_end,
                                    on: false,
                                    mean: 0.0,
                                });
                            }
                        }
                    } else {
                        m.streak = 0;
                    }
                }
            }
            for r in ended.drain(..) {
                self.end_run(mi, r);
            }
            {
                let m = &mut self.meas[mi];
                if m.on {
                    m.on_sum += x as f64;
                    m.on_cnt += 1;
                    if xs < m.off_thr {
                        m.streak += 1;
                        if m.streak == 1 {
                            m.streak_t = te;
                        }
                        if m.streak >= 3 {
                            let r = Run {
                                t0: m.on_t0,
                                dur: m.streak_t - half - m.on_t0,
                                on: true,
                                mean: if m.on_cnt > 0 {
                                    (m.on_sum / m.on_cnt as f64) as f32
                                } else {
                                    0.0
                                },
                            };
                            m.on = false;
                            m.streak = 0;
                            m.last_end = r.t0 + r.dur;
                            ended.push(r);
                        }
                    } else {
                        m.streak = 0;
                    }
                }
            }
            for r in ended.drain(..) {
                self.end_run(mi, r);
            }
            // per kind
            let kind = self.meas[mi].kind;
            if kind == Kind::Ncdxf && self.clock_valid {
                // the latest slot that ended 0.5 s ago
                let tt = self.true_of(t) - 0.5;
                let slot_true = (tt / NCDXF_SLOT_SEC).floor() * NCDXF_SLOT_SEC - NCDXF_SLOT_SEC;
                let slot_stream = slot_true + self.clock_off;
                if slot_stream > self.meas[mi].slot_done {
                    self.meas[mi].slot_done = slot_stream;
                    self.eval_slot(mi, slot_stream);
                }
            } else if kind == Kind::Carrier {
                self.eval_carrier(mi, t);
            }
        }
    }

    fn frame(&mut self) {
        let Some(fft) = self.fft1.as_mut() else {
            return;
        };
        for (v, w) in self.fbuf.iter_mut().zip(&self.w1) {
            *v *= *w;
        }
        fft.run(&mut self.fbuf);
        for g in &mut self.groups {
            g.y[g.wr] = self.fbuf[g.k];
            g.wr = (g.wr + 1) % KM;
            if g.count < KM {
                g.count += 1;
            }
            g.since += 1;
        }
        let any = self.groups.iter().any(|g| g.count >= KM && g.since >= KHOP);
        if any {
            for gi in 0..self.groups.len() {
                if self.groups[gi].count >= KM {
                    self.spectrum(gi);
                    self.groups[gi].since = 0;
                }
            }
            self.fi += 1;
            self.frames += 1;
        }
    }

    pub fn feed(&mut self, x: &[Complex32]) {
        if x.is_empty() {
            return;
        }
        if !self.configured || self.groups.is_empty() {
            let mut s = 0.0;
            let mut c = 0usize;
            for v in x.iter().step_by(7) {
                s += clean(*v).norm_sqr() as f64;
                c += 1;
            }
            self.power_db = 10.0 * (s / c.max(1) as f64).max(1e-20).log10();
            return;
        }
        let mut e = 0.0;
        let mut ne = 0usize;
        let mut i = 0;
        while i < x.len() {
            let take = (x.len() - i).min(self.n - self.fpos);
            for k in 0..take {
                let v = clean(x[i + k]);
                self.fbuf[self.fpos + k] = v;
                if k % 5 == 0 {
                    e += v.norm_sqr() as f64;
                    ne += 1;
                }
            }
            self.fpos += take;
            i += take;
            if self.fpos == self.n {
                self.frame();
                self.fpos = 0;
            }
        }
        self.power_db =
            0.9 * self.power_db + 0.1 * 10.0 * (e / ne.max(1) as f64).max(1e-20).log10();
    }

    pub fn fill(&self) -> HfbTelemetry {
        let mut t = HfbTelemetry {
            configured: self.configured,
            now_utc: if self.fi > 0 {
                self.t_of(self.fi - 1)
            } else {
                self.t_start
            },
            span_lo_hz: self.center - 0.4 * self.rate,
            span_hi_hz: self.center + 0.4 * self.rate,
            channels: self.meas.len(),
            power_db: self.power_db,
            ..HfbTelemetry::default()
        };
        let now = t.now_utc;
        let mut in_span = vec![false; self.list.len()];
        for m in &self.meas {
            for &bi in &m.bs {
                in_span[bi] = true;
            }
        }
        t.bands = BAND_NAMES
            .iter()
            .map(|n| HfbBand {
                name: n,
                best_km: f64::NAN,
                ..HfbBand::default()
            })
            .collect();
        for (i, b) in self.list.iter().enumerate() {
            let s = &self.stat[i];
            let hold = match b.kind {
                Kind::Ncdxf => 200.0,
                Kind::Letter => 60.0,
                Kind::Dashes => 90.0,
                Kind::Carrier => 20.0,
            };
            let heard = s.last_heard > 0.0 && now - s.last_heard < hold && s.conf > 0;
            let mut o = HfbState {
                in_span: in_span[i],
                heard,
                last_heard: s.last_heard,
                conf: if heard {
                    s.conf
                } else if s.last_energy > 0.0 && now - s.last_energy < 20.0 {
                    1
                } else {
                    0
                },
                snr: s.snr,
                steps: if heard { s.steps } else { 0 },
                step_snr: if heard { s.step_snr } else { [f32::NAN; 4] },
                note: s.note.clone(),
                dist_km: f64::NAN,
                bearing: f64::NAN,
                ..HfbState::default()
            };
            let (mut b1, mut b24) = (f32::NAN, f32::NAN);
            for p in s.hist.iter().filter(|p| p.heard) {
                if b24.is_nan() || p.snr > b24 {
                    b24 = p.snr;
                }
                if now - p.t < 3600.0 && (b1.is_nan() || p.snr > b1) {
                    b1 = p.snr;
                }
            }
            if heard {
                if b1.is_nan() || s.snr > b1 {
                    b1 = s.snr;
                }
                if b24.is_nan() || s.snr > b24 {
                    b24 = s.snr;
                }
            }
            o.best1h = b1;
            o.best24h = b24;
            o.spark = s
                .hist
                .iter()
                .skip(s.hist.len().saturating_sub(48))
                .map(|p| p.snr)
                .collect();
            if let Some((la, lo)) = self.obs {
                let (km, br) = great_circle(la, lo, b.lat, b.lon);
                o.dist_km = km;
                o.bearing = br;
            }
            let bd = &mut t.bands[band_index_of(b.khz)];
            bd.total += 1;
            if o.in_span {
                bd.in_span += 1;
            }
            if o.heard {
                bd.heard += 1;
                t.heard_now += 1;
                if o.dist_km.is_finite() && (bd.best_km.is_nan() || o.dist_km > bd.best_km) {
                    bd.best_km = o.dist_km;
                }
            }
            t.beacons.push(o);
        }
        if let Some(s) = self.sel.and_then(|i| self.stat.get(i)) {
            t.history = s.hist.iter().copied().collect();
        }
        t
    }
}
