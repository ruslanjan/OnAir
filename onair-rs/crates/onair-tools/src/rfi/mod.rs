// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Interference (RFI) hunter: watches the noise floor and the spurs of
//! repeated spectra, tells new interference from the baseline, guesses the
//! kind of source from the shape of the spectrum, and turns spectra into a
//! loud / quiet reading for a walk, with a log of readings by time and
//! (optional) position.
//!
//! The input is a [`Sweep`]: one dB value per bin. [`sweep_from_clip`] makes
//! one from captured IQ; a sweep of the `scan` package fits too. The
//! classification is a set of rules of thumb, not a measurement: it names
//! the likeliest kind with a confidence.

use crate::util::{Cf, psd};
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;

/// A spectrum: dB per bin from `start_hz` with a spacing of `bin_hz`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Sweep {
    pub start_hz: f64,
    pub bin_hz: f64,
    /// Seconds since 1970 at the start.
    pub time_sec: f64,
    pub db: Vec<f32>,
    /// Noise floor per bin (may be empty: then `floor_overall_db`).
    pub floor_db: Vec<f32>,
    pub floor_overall_db: f32,
}

impl Sweep {
    pub fn bins(&self) -> usize {
        self.db.len()
    }
    pub fn freq_of(&self, i: usize) -> f64 {
        self.start_hz + i as f64 * self.bin_hz
    }
}

/// A sweep from a clip: Welch spectrum with `nfft` bins, the floor is the
/// median bin.
pub fn sweep_from_clip(x: &[Cf], rate: f64, center: f64, nfft: usize, time_sec: f64) -> Sweep {
    let p = psd(&crate::util::sanitise(x), nfft);
    let n = p.len();
    let db: Vec<f32> = p
        .iter()
        .map(|v| (10.0 * v.max(1e-30).log10()) as f32)
        .collect();
    let mut s = db.clone();
    s.sort_by(f32::total_cmp);
    let floor = s.get(n / 2).copied().unwrap_or(-150.0);
    let bin = if rate > 0.0 { rate / n as f64 } else { 1.0 };
    Sweep {
        start_hz: center - rate / 2.0,
        bin_hz: bin,
        time_sec,
        floor_db: vec![floor; n],
        floor_overall_db: floor,
        db,
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum Kind {
    #[default]
    Unknown,
    SwitchingSupply,
    LedLamp,
    Powerline,
    LoLeak,
}

impl Kind {
    pub fn name(self) -> &'static str {
        match self {
            Kind::SwitchingSupply => "Switching power supply",
            Kind::LedLamp => "LED lamp or driver",
            Kind::Powerline => "Powerline (PLC)",
            Kind::LoLeak => "Local oscillator or clock leak",
            Kind::Unknown => "Unknown",
        }
    }
}

/// A narrow signal and its level above its surroundings.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Spur {
    pub freq_hz: f64,
    pub bw_hz: f64,
    pub level_db: f32,
}

/// A wide raised region (broadband noise).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Hump {
    pub start_hz: f64,
    pub stop_hz: f64,
    pub rise_db: f32,
    pub notches: usize,
    pub ham_notches: usize,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct SpurConfig {
    pub threshold_db: f64,
    pub max_bw_hz: f64,
    pub local_window_hz: f64,
}

impl Default for SpurConfig {
    fn default() -> Self {
        SpurConfig {
            threshold_db: 8.0,
            max_bw_hz: 100e3,
            local_window_hz: 400e3,
        }
    }
}

fn median_of(v: &mut [f32]) -> f32 {
    if v.is_empty() {
        return 0.0;
    }
    let m = v.len() / 2;
    v.select_nth_unstable_by(m, f32::total_cmp);
    v[m]
}

fn running_quantile(v: &[f32], w: usize, frac: f64) -> Vec<f32> {
    let n = v.len();
    let h = w / 2;
    let mut out = vec![0.0; n];
    let mut win = Vec::with_capacity(w);
    for i in 0..n {
        win.clear();
        win.extend_from_slice(&v[i.saturating_sub(h)..(i + h + 1).min(n)]);
        let k = ((frac * (win.len() - 1) as f64 + 0.5) as usize).min(win.len() - 1);
        win.select_nth_unstable_by(k, f32::total_cmp);
        out[i] = win[k];
    }
    out
}

fn odd_bins(width_hz: f64, bin_hz: f64, lo: usize, hi: usize) -> usize {
    let w = (width_hz / bin_hz.max(1.0)).round();
    let w = if w.is_finite() { w as usize } else { lo };
    w.clamp(lo, hi) | 1
}

const HAM: [(f64, f64); 9] = [
    (1.8e6, 2.0e6),
    (3.5e6, 4.0e6),
    (7.0e6, 7.3e6),
    (10.1e6, 10.15e6),
    (14.0e6, 14.35e6),
    (18.068e6, 18.168e6),
    (21.0e6, 21.45e6),
    (24.89e6, 24.99e6),
    (28.0e6, 29.7e6),
];

fn overlaps_ham(lo: f64, hi: f64) -> bool {
    HAM.iter().any(|b| lo < b.1 && hi > b.0)
}

/// Common reference clocks (MHz) whose harmonics leak from radios and
/// digital boards.
const CLOCKS_MHZ: [f64; 17] = [
    10.0, 12.0, 16.0, 19.2, 20.0, 24.0, 25.0, 26.0, 27.0, 30.0, 32.0, 38.4, 40.0, 48.0, 50.0,
    100.0, 125.0,
];

fn near_clock(f: f64, bin_hz: f64) -> f64 {
    let (mut best, mut best_res) = (0.0, f64::INFINITY);
    for cm in CLOCKS_MHZ {
        let c = cm * 1e6;
        if f < c - 1.0 {
            continue;
        }
        let k = (f / c).round();
        if !(1.0..=60.0).contains(&k) {
            continue;
        }
        let res = (f - k * c).abs();
        let tol = (1.5 * bin_hz).max(20e-6 * f);
        if res <= tol && res < best_res {
            best_res = res;
            best = c;
        }
    }
    best
}

fn ok_sweep(s: &Sweep, min: usize) -> bool {
    s.bins() >= min && s.bin_hz > 0.0 && s.bin_hz.is_finite() && s.db.iter().all(|v| v.is_finite())
}

/// The spurs of a sweep.
pub fn find_spurs(s: &Sweep, c: &SpurConfig) -> Vec<Spur> {
    let mut out = Vec::new();
    let n = s.bins();
    if !ok_sweep(s, 5) {
        return out;
    }
    let w = odd_bins(c.local_window_hz, s.bin_hz, 9, 201);
    // A low quantile: a comb with a tooth every few bins must not lift its
    // own reference.
    let loc = running_quantile(&s.db, w, 0.2);
    let th = c.threshold_db as f32;
    let up: Vec<bool> = (0..n)
        .map(|i| {
            let fl = s.floor_db.get(i).copied().unwrap_or(s.floor_overall_db);
            s.db[i] >= loc[i] + th && s.db[i] >= fl + th
        })
        .collect();
    let d = &s.db;
    let mut i = 0;
    while i < n {
        if !up[i] {
            i += 1;
            continue;
        }
        let a = i;
        let mut b = i;
        while b + 2 < n && (up[b + 1] || up[b + 2]) {
            b += 1;
        }
        while b > a && !up[b] {
            b -= 1;
        }
        i = b + 1;
        let peaks: Vec<usize> = (a..=b)
            .filter(|&j| (j == a || d[j] > d[j - 1]) && (j == b || d[j] >= d[j + 1]))
            .collect();
        let mut kept: Vec<usize> = Vec::new();
        for q in peaks {
            let Some(&p0) = kept.last() else {
                kept.push(q);
                continue;
            };
            let valley = d[p0..=q].iter().copied().fold(d[p0], f32::min);
            if valley < d[p0].min(d[q]) - 3.0 {
                kept.push(q);
            } else if d[q] > d[p0] {
                *kept.last_mut().unwrap() = q;
            }
        }
        if (b - a + 1) as f64 * s.bin_hz > c.max_bw_hz && kept.len() < 3 {
            continue; // a wide signal, not a spur
        }
        for (ki, &pk) in kept.iter().enumerate() {
            let (mut lo, mut hi) = (pk, pk);
            let edge = d[pk] - 10.0;
            while lo > a
                && up[lo - 1]
                && d[lo - 1] >= edge
                && d[lo - 1] <= d[lo]
                && (ki == 0 || lo - 1 > kept[ki - 1])
            {
                lo -= 1;
            }
            while hi < b
                && up[hi + 1]
                && d[hi + 1] >= edge
                && d[hi + 1] <= d[hi]
                && (ki + 1 == kept.len() || hi + 1 < kept[ki + 1])
            {
                hi += 1;
            }
            let width = (hi - lo + 1) as f64 * s.bin_hz;
            if width > c.max_bw_hz {
                continue;
            }
            let mut off = 0.0;
            if pk > 0 && pk + 1 < n {
                let (y0, y1, y2) = (d[pk - 1] as f64, d[pk] as f64, d[pk + 1] as f64);
                let den = y0 - 2.0 * y1 + y2;
                if den < -1e-6 {
                    off = (0.5 * (y0 - y2) / den).clamp(-0.5, 0.5);
                }
            }
            out.push(Spur {
                freq_hz: s.freq_of(pk) + off * s.bin_hz,
                bw_hz: width.max(s.bin_hz),
                level_db: d[pk] - loc[pk],
            });
        }
    }
    // A weak peak within four bins of a much stronger one is its side lobe.
    (0..out.len())
        .filter(|&i| {
            !out.iter().enumerate().any(|(j, y)| {
                j != i
                    && (out[i].freq_hz - y.freq_hz).abs() <= 4.0 * s.bin_hz
                    && y.level_db >= out[i].level_db + 8.0
            })
        })
        .map(|i| out[i])
        .collect()
}

/// Wide regions raised by `min_rise_db` over `reference` (dB per bin, the
/// baseline) or, when it is empty, over the noise floor of the sweep.
pub fn find_humps(s: &Sweep, reference: &[f32], min_rise_db: f64, min_width_hz: f64) -> Vec<Hump> {
    let mut out = Vec::new();
    let n = s.bins();
    if !ok_sweep(s, 9) {
        return out;
    }
    let use_ref = reference.len() == n;
    let d: Vec<f32> = (0..n)
        .map(|i| {
            s.db[i]
                - if use_ref {
                    reference[i]
                } else {
                    s.floor_overall_db
                }
        })
        .collect();
    let w = odd_bins(min_width_hz / 2.0, s.bin_hz, 5, 201);
    let sm = running_quantile(&d, w, 0.3);
    let mr = min_rise_db as f32;
    let mut runs = Vec::new();
    let mut i = 0;
    while i < n {
        if sm[i] < mr {
            i += 1;
            continue;
        }
        let mut j = i;
        while j + 1 < n && sm[j + 1] >= mr {
            j += 1;
        }
        runs.push((i, j));
        i = j + 1;
    }
    // Runs with a short gap are one hump with a notch (powerline adapters
    // leave the amateur bands out).
    let gap_max = (1.0e6 / s.bin_hz).max(1.0) as usize;
    let mut k = 0;
    while k < runs.len() {
        let (a, mut b) = runs[k];
        let (mut notches, mut ham) = (0, 0);
        let mut m = k + 1;
        while m < runs.len() && runs[m].0 - b <= gap_max {
            notches += 1;
            if overlaps_ham(s.freq_of(b + 1), s.freq_of(runs[m].0 - 1)) {
                ham += 1;
            }
            b = runs[m].1;
            m += 1;
        }
        k = m;
        if ((b - a + 1) as f64 * s.bin_hz) < 0.5 * min_width_hz {
            continue;
        }
        let mut v = d[a..=b].to_vec();
        let med = median_of(&mut v);
        let near = d[a..=b].iter().filter(|x| (*x - med).abs() <= 5.0).count();
        if (near as f64) < 0.6 * (b - a + 1) as f64 {
            continue;
        }
        out.push(Hump {
            start_hz: s.freq_of(a),
            stop_hz: s.freq_of(b),
            rise_db: med,
            notches,
            ham_notches: ham,
        });
    }
    out
}

/// Spurs on a regular grid.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Comb {
    pub spacing_hz: f64,
    pub start_hz: f64,
    pub hits: usize,
    pub expected: usize,
    /// Indices into the given spurs.
    pub members: Vec<usize>,
}

impl Comb {
    pub fn ok(&self) -> bool {
        self.hits >= 4
    }
}

/// The largest regular comb among the spurs.
pub fn find_comb(spurs: &[Spur], bin_hz: f64) -> Comb {
    let mut idx: Vec<usize> = (0..spurs.len())
        .filter(|&i| spurs[i].freq_hz.is_finite())
        .collect();
    idx.sort_by(|&x, &y| spurs[x].freq_hz.total_cmp(&spurs[y].freq_hz));
    if idx.len() < 4 {
        return Comb::default();
    }
    let f = |i: usize| spurs[idx[i]].freq_hz;
    let m = idx.len().min(80);
    let min_s = (5.0 * bin_hz).max(5e3);
    struct Fit {
        s: f64,
        pos: Vec<usize>,
        k: Vec<i64>,
    }
    let evaluate = |anchor: f64, s: f64| -> Fit {
        let tol = (0.2 * s).min(bin_hz.max(0.004 * s));
        let mut hit: Vec<(i64, usize)> = Vec::new();
        for p in 0..idx.len() {
            let kk = ((f(p) - anchor) / s).round() as i64;
            if (f(p) - (anchor + kk as f64 * s)).abs() <= tol {
                hit.push((kk, p));
            }
        }
        hit.sort();
        let (mut best_a, mut best_n) = (0, 0);
        let mut a = 0;
        while a < hit.len() {
            let mut b = a;
            while b + 1 < hit.len() && hit[b + 1].0 - hit[b].0 <= 2 {
                b += 1;
            }
            if b - a + 1 > best_n {
                best_n = b - a + 1;
                best_a = a;
            }
            a = b + 1;
        }
        let sel = &hit[best_a..best_a + best_n];
        Fit {
            s,
            pos: sel.iter().map(|h| h.1).collect(),
            k: sel.iter().map(|h| h.0).collect(),
        }
    };
    let mut best = Fit {
        s: 0.0,
        pos: Vec::new(),
        k: Vec::new(),
    };
    for i in 0..m {
        for j in i + 1..m.min(i + 4) {
            for div in 1..=4 {
                let s = (f(j) - f(i)) / div as f64;
                if s < min_s || s > 5e6 {
                    continue;
                }
                let fit = evaluate(f(i), s);
                if fit.pos.len() < 4 {
                    continue;
                }
                let expected = fit.k[fit.k.len() - 1] - fit.k[0] + 1;
                if (fit.pos.len() as f64) < 0.6 * expected as f64 {
                    continue;
                }
                if fit.pos.len() > best.pos.len() || (fit.pos.len() == best.pos.len() && s > best.s)
                {
                    best = fit;
                }
            }
        }
    }
    if best.pos.len() < 4 {
        return Comb::default();
    }
    let kmin = best.k[0];
    let nn = best.pos.len() as f64;
    let (mut sk, mut sf, mut skk, mut skf) = (0.0, 0.0, 0.0, 0.0);
    let mut c = Comb::default();
    for q in 0..best.pos.len() {
        let k = (best.k[q] - kmin) as f64;
        let fr = f(best.pos[q]);
        sk += k;
        sf += fr;
        skk += k * k;
        skf += k * fr;
        c.members.push(idx[best.pos[q]]);
    }
    let den = nn * skk - sk * sk;
    c.spacing_hz = if den > 1e-9 {
        (nn * skf - sk * sf) / den
    } else {
        best.s
    };
    c.start_hz = (sf - c.spacing_hz * sk) / nn;
    c.hits = best.pos.len();
    c.expected = (best.k[best.k.len() - 1] - kmin + 1) as usize;
    c
}

/// One guess of a source.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Finding {
    pub kind: Kind,
    pub confidence: f32,
    pub start_hz: f64,
    pub stop_hz: f64,
    pub spacing_hz: f64,
    pub count: usize,
    pub level_db: f32,
    /// LO leak: the common clock it is a harmonic of (0: none).
    pub clock_hz: f64,
    pub ham_notches: usize,
    pub members: Vec<f64>,
}

/// Name the likely sources of the spurs and humps.
pub fn classify(spurs: &[Spur], humps: &[Hump], bin_hz: f64) -> Vec<Finding> {
    let mut out = Vec::new();
    let mut used = vec![false; spurs.len()];
    let cap = |v: f32| v.min(0.95);
    // 1. Wide humps: LED lamps, powerline adapters.
    for h in humps {
        let inside: Vec<usize> = (0..spurs.len())
            .filter(|&i| {
                !used[i] && spurs[i].freq_hz >= h.start_hz && spurs[i].freq_hz <= h.stop_hz
            })
            .collect();
        let sub: Vec<Spur> = inside.iter().map(|&i| spurs[i]).collect();
        let cb = find_comb(&sub, bin_hz);
        let width = h.stop_hz - h.start_hz;
        let mut f = Finding {
            start_hz: h.start_hz,
            stop_hz: h.stop_hz,
            level_db: h.rise_db,
            ham_notches: h.ham_notches,
            ..Default::default()
        };
        if h.stop_hz < 500e3 && width <= 200e3 {
            f.kind = Kind::Powerline;
            f.confidence = 0.6;
        } else if width >= 1e6 && h.start_hz >= 1.6e6 && h.start_hz < 30e6 {
            if h.ham_notches >= 1 {
                f.kind = Kind::Powerline;
                f.confidence = cap(0.5 + 0.1 * h.ham_notches.min(4) as f32);
            } else {
                f.kind = Kind::LedLamp;
                f.confidence = if cb.ok() { 0.55 } else { 0.35 };
            }
        } else {
            f.kind = Kind::LedLamp;
            let comb_bonus = if cb.ok() {
                if (20e3..=300e3).contains(&cb.spacing_hz) {
                    0.25
                } else {
                    0.1
                }
            } else {
                0.0
            };
            f.confidence = cap(0.5 + comb_bonus + if h.rise_db >= 8.0 { 0.05 } else { 0.0 });
        }
        if cb.ok() {
            f.spacing_hz = cb.spacing_hz;
            f.count = cb.hits;
            for &m in &cb.members {
                used[inside[m]] = true;
                f.members.push(sub[m].freq_hz);
            }
        }
        out.push(f);
    }
    // 2. Combs of narrow spurs: switching supplies.
    for _ in 0..4 {
        let rest: Vec<usize> = (0..spurs.len()).filter(|&i| !used[i]).collect();
        let sub: Vec<Spur> = rest.iter().map(|&i| spurs[i]).collect();
        let cb = find_comb(&sub, bin_hz);
        if !cb.ok() {
            break;
        }
        let mut f = Finding {
            kind: Kind::SwitchingSupply,
            spacing_hz: cb.spacing_hz,
            count: cb.hits,
            confidence: cap(0.5
                + 0.08 * (cb.hits - 4).min(5) as f32
                + if (20e3..=1e6).contains(&cb.spacing_hz) {
                    0.05
                } else {
                    0.0
                }),
            start_hz: f64::INFINITY,
            ..Default::default()
        };
        for &m in &cb.members {
            let sp = sub[m];
            used[rest[m]] = true;
            f.members.push(sp.freq_hz);
            f.start_hz = f.start_hz.min(sp.freq_hz);
            f.stop_hz = f.stop_hz.max(sp.freq_hz);
            f.level_db = f.level_db.max(sp.level_db);
        }
        out.push(f);
    }
    // 3. Lone spurs: powerline carriers under 500 kHz, clock leaks.
    for (i, sp) in spurs.iter().enumerate() {
        if used[i] {
            continue;
        }
        let mut f = Finding {
            start_hz: sp.freq_hz,
            stop_hz: sp.freq_hz,
            level_db: sp.level_db,
            members: vec![sp.freq_hz],
            count: 1,
            ..Default::default()
        };
        if sp.freq_hz < 500e3 {
            f.kind = Kind::Powerline;
            f.confidence = if sp.bw_hz >= 4e3 { 0.55 } else { 0.4 };
        } else if sp.level_db >= 12.0 && sp.bw_hz <= 3.0 * bin_hz + 1.0 {
            f.kind = Kind::LoLeak;
            f.clock_hz = near_clock(sp.freq_hz, bin_hz);
            f.confidence = 0.4
                + if f.clock_hz > 0.0 { 0.25 } else { 0.0 }
                + if sp.level_db >= 25.0 { 0.1 } else { 0.0 };
        } else {
            continue;
        }
        out.push(f);
    }
    out
}

// ------------------------------------------------------------------ monitor

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct MonitorConfig {
    pub learn_sweeps: usize,
    pub confirm_sweeps: usize,
    pub clear_sweeps: usize,
    pub floor_rise_db: f64,
    pub hump_rise_db: f64,
    pub hump_min_width_hz: f64,
    pub max_history: usize,
    pub spur: SpurConfig,
}

impl Default for MonitorConfig {
    fn default() -> Self {
        MonitorConfig {
            learn_sweeps: 5,
            confirm_sweeps: 2,
            clear_sweeps: 3,
            floor_rise_db: 3.0,
            hump_rise_db: 4.0,
            hump_min_width_hz: 400e3,
            max_history: 20_000,
            spur: SpurConfig::default(),
        }
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FloorPoint {
    pub time: f64,
    pub floor_db: f32,
    pub delta_db: f32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum AlertType {
    #[default]
    NewSpur,
    FloorRise,
    NewHump,
    Cleared,
}

impl AlertType {
    pub fn name(self) -> &'static str {
        match self {
            AlertType::NewSpur => "new spur",
            AlertType::FloorRise => "floor rise",
            AlertType::NewHump => "new broadband",
            AlertType::Cleared => "cleared",
        }
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Alert {
    pub kind_of_alert: AlertType,
    pub time: f64,
    pub freq_hz: f64,
    pub bw_hz: f64,
    /// dB above the baseline (floor rise: the rise).
    pub level_db: f32,
    pub kind: Kind,
    pub confidence: f32,
    pub spacing_hz: f64,
    pub count: usize,
}

#[derive(Debug, Clone, Default)]
struct Cand {
    hump: bool,
    freq_hz: f64,
    bw_hz: f64,
    level_db: f32,
    hits: usize,
    miss: usize,
    alerted: bool,
    kind: Kind,
    conf: f32,
    spacing: f64,
    count: usize,
    ham: usize,
    notch: usize,
}

/// Learns a baseline from the first sweeps, then raises alerts for new
/// spurs, new humps and a rise of the noise floor.
#[derive(Debug, Clone, Default)]
pub struct Monitor {
    cfg: MonitorConfig,
    ready: bool,
    learn: Vec<Sweep>,
    base_sweep: Sweep,
    base: Vec<f32>,
    base_spurs: Vec<Spur>,
    floor_base: f32,
    cands: Vec<Cand>,
    floor_hits: usize,
    floor_clear: usize,
    floor_alerted: bool,
    hist: VecDeque<FloorPoint>,
    log: Vec<Alert>,
    active: Vec<Finding>,
    last: Sweep,
}

impl Monitor {
    pub fn new(cfg: MonitorConfig) -> Monitor {
        Monitor {
            cfg,
            ..Default::default()
        }
    }
    pub fn learning(&self) -> bool {
        !self.ready
    }
    pub fn learned(&self) -> usize {
        self.learn.len()
    }
    pub fn config(&self) -> &MonitorConfig {
        &self.cfg
    }
    pub fn baseline(&self) -> &[f32] {
        &self.base
    }
    pub fn baseline_floor_db(&self) -> f32 {
        self.floor_base
    }
    pub fn baseline_spurs(&self) -> &[Spur] {
        &self.base_spurs
    }
    pub fn history(&self) -> &VecDeque<FloorPoint> {
        &self.hist
    }
    pub fn log(&self) -> &[Alert] {
        &self.log
    }
    /// The confirmed new interference, classified.
    pub fn active(&self) -> &[Finding] {
        &self.active
    }

    fn same_grid(&self, s: &Sweep) -> bool {
        let r = if self.ready {
            &self.base_sweep
        } else {
            self.learn.first().unwrap_or(s)
        };
        r.bins() == s.bins()
            && (r.start_hz - s.start_hz).abs() < 0.5 * s.bin_hz
            && (r.bin_hz - s.bin_hz).abs() < 1e-6 * s.bin_hz + 1e-9
    }

    /// Forget the baseline and learn it again.
    pub fn relearn(&mut self) {
        self.ready = false;
        self.learn.clear();
        self.cands.clear();
        self.active.clear();
        self.base.clear();
        self.base_spurs.clear();
        self.floor_hits = 0;
        self.floor_clear = 0;
        self.floor_alerted = false;
    }

    /// What is there now becomes normal.
    pub fn accept(&mut self) {
        if !self.ready || self.last.bins() != self.base.len() {
            return;
        }
        for c in &self.cands {
            if !c.alerted {
                continue;
            }
            if !c.hump {
                self.base_spurs.push(Spur {
                    freq_hz: c.freq_hz,
                    bw_hz: c.bw_hz,
                    level_db: c.level_db,
                });
            } else {
                for i in 0..self.base.len() {
                    let f = self.last.freq_of(i);
                    if f >= c.freq_hz && f <= c.freq_hz + c.bw_hz {
                        self.base[i] = self.last.db[i];
                    }
                }
            }
        }
        if self.floor_alerted {
            self.floor_base = self.last.floor_overall_db;
        }
        self.floor_alerted = false;
        self.floor_hits = 0;
        self.floor_clear = 0;
        self.cands.clear();
        self.active.clear();
        self.base_sweep.db = self.base.clone();
    }

    /// Add a sweep; returns the alerts it raises. A sweep of another range
    /// or bin width starts the baseline again.
    pub fn add(&mut self, s: &Sweep) -> Vec<Alert> {
        let mut alerts = Vec::new();
        if !ok_sweep(s, 9) || !s.floor_overall_db.is_finite() {
            return alerts;
        }
        if !self.same_grid(s) {
            self.relearn();
        }
        self.last = s.clone();
        let mut fp = FloorPoint {
            time: s.time_sec,
            floor_db: s.floor_overall_db,
            delta_db: 0.0,
        };
        if !self.ready {
            self.learn.push(s.clone());
            self.push_hist(fp);
            if self.learn.len() >= self.cfg.learn_sweeps.max(1) {
                let n = s.bins();
                let mut col = vec![0.0; self.learn.len()];
                self.base = (0..n)
                    .map(|i| {
                        for (k, l) in self.learn.iter().enumerate() {
                            col[k] = l.db[i];
                        }
                        median_of(&mut col)
                    })
                    .collect();
                let mut fl: Vec<f32> = self.learn.iter().map(|l| l.floor_overall_db).collect();
                self.floor_base = median_of(&mut fl);
                self.base_sweep = s.clone();
                self.base_sweep.db = self.base.clone();
                self.base_sweep.floor_db = vec![self.floor_base; n];
                self.base_sweep.floor_overall_db = self.floor_base;
                self.base_spurs = find_spurs(&self.base_sweep, &self.cfg.spur);
                self.ready = true;
                self.learn.clear();
            }
            return alerts;
        }
        let delta = (s.floor_overall_db - self.floor_base) as f64;
        fp.delta_db = delta as f32;
        self.push_hist(fp);
        let bin = s.bin_hz;
        let tol = 2.0 * bin;
        let fresh: Vec<Spur> = find_spurs(s, &self.cfg.spur)
            .into_iter()
            .filter(|sp| {
                !self.base_spurs.iter().any(|b| {
                    (b.freq_hz - sp.freq_hz).abs() <= tol && sp.level_db < b.level_db + 8.0
                })
            })
            .collect();
        let humps = find_humps(
            s,
            &self.base,
            self.cfg.hump_rise_db,
            self.cfg.hump_min_width_hz,
        );
        let mut seen = vec![false; self.cands.len()];
        for sp in &fresh {
            let hit = (0..self.cands.len()).find(|&i| {
                !self.cands[i].hump && !seen[i] && (self.cands[i].freq_hz - sp.freq_hz).abs() <= tol
            });
            match hit {
                Some(h) => {
                    let c = &mut self.cands[h];
                    seen[h] = true;
                    c.hits += 1;
                    c.miss = 0;
                    c.freq_hz = sp.freq_hz;
                    c.bw_hz = sp.bw_hz;
                    c.level_db = sp.level_db;
                }
                None => {
                    self.cands.push(Cand {
                        freq_hz: sp.freq_hz,
                        bw_hz: sp.bw_hz,
                        level_db: sp.level_db,
                        hits: 1,
                        ..Default::default()
                    });
                    seen.push(true);
                }
            }
        }
        for h in &humps {
            let hit = (0..self.cands.len()).find(|&i| {
                let c = &self.cands[i];
                if !c.hump || seen[i] {
                    return false;
                }
                let lo = c.freq_hz.max(h.start_hz);
                let hi = (c.freq_hz + c.bw_hz).min(h.stop_hz);
                hi - lo >= 0.5 * c.bw_hz.min(h.stop_hz - h.start_hz)
            });
            let i = match hit {
                Some(i) => {
                    seen[i] = true;
                    self.cands[i].hits += 1;
                    self.cands[i].miss = 0;
                    i
                }
                None => {
                    self.cands.push(Cand {
                        hump: true,
                        hits: 1,
                        ..Default::default()
                    });
                    seen.push(true);
                    self.cands.len() - 1
                }
            };
            let c = &mut self.cands[i];
            c.freq_hz = h.start_hz;
            c.bw_hz = h.stop_hz - h.start_hz;
            c.level_db = h.rise_db;
            c.ham = h.ham_notches;
            c.notch = h.notches;
        }
        let mut keep = Vec::new();
        for (i, mut c) in std::mem::take(&mut self.cands).into_iter().enumerate() {
            if !seen[i] {
                c.miss += 1;
                if !c.alerted {
                    continue;
                }
                if c.miss >= self.cfg.clear_sweeps {
                    alerts.push(Alert {
                        kind_of_alert: AlertType::Cleared,
                        time: s.time_sec,
                        freq_hz: c.freq_hz,
                        bw_hz: c.bw_hz,
                        level_db: c.level_db,
                        kind: c.kind,
                        confidence: c.conf,
                        spacing_hz: c.spacing,
                        count: c.count,
                    });
                    continue;
                }
            }
            keep.push(c);
        }
        self.cands = keep;
        let (mut cs, mut ch) = (Vec::new(), Vec::new());
        let mut newly = false;
        for c in self
            .cands
            .iter()
            .filter(|c| c.hits >= self.cfg.confirm_sweeps)
        {
            newly |= !c.alerted;
            if !c.hump {
                cs.push(Spur {
                    freq_hz: c.freq_hz,
                    bw_hz: c.bw_hz,
                    level_db: c.level_db,
                });
            } else {
                ch.push(Hump {
                    start_hz: c.freq_hz,
                    stop_hz: c.freq_hz + c.bw_hz,
                    rise_db: c.level_db,
                    ham_notches: c.ham,
                    notches: c.notch,
                });
            }
        }
        if newly || cs.len() + ch.len() != self.active.len() {
            self.active = classify(&cs, &ch, bin);
        }
        for c in self
            .cands
            .iter_mut()
            .filter(|c| c.hits >= self.cfg.confirm_sweeps)
        {
            let mut fnd: Option<&Finding> = None;
            for f in &self.active {
                let inside = if !c.hump {
                    f.members.iter().any(|m| (m - c.freq_hz).abs() <= tol)
                } else {
                    f.kind != Kind::SwitchingSupply
                        && f.kind != Kind::LoLeak
                        && f.start_hz < c.freq_hz + c.bw_hz
                        && f.stop_hz > c.freq_hz
                };
                if inside && fnd.is_none_or(|g| f.confidence > g.confidence) {
                    fnd = Some(f);
                }
            }
            if let Some(f) = fnd {
                c.kind = f.kind;
                c.conf = f.confidence;
                c.spacing = f.spacing_hz;
                c.count = f.count;
            }
            if c.alerted {
                continue;
            }
            c.alerted = true;
            alerts.push(Alert {
                kind_of_alert: if c.hump {
                    AlertType::NewHump
                } else {
                    AlertType::NewSpur
                },
                time: s.time_sec,
                freq_hz: c.freq_hz,
                bw_hz: c.bw_hz,
                level_db: c.level_db,
                kind: c.kind,
                confidence: c.conf,
                spacing_hz: c.spacing,
                count: c.count,
            });
        }
        if delta >= self.cfg.floor_rise_db {
            self.floor_hits += 1;
            self.floor_clear = 0;
            if self.floor_hits >= self.cfg.confirm_sweeps && !self.floor_alerted {
                self.floor_alerted = true;
                let mut a = Alert {
                    kind_of_alert: AlertType::FloorRise,
                    time: s.time_sec,
                    level_db: delta as f32,
                    ..Default::default()
                };
                if let Some(f) = self
                    .active
                    .iter()
                    .find(|f| matches!(f.kind, Kind::LedLamp | Kind::Powerline))
                {
                    a.kind = f.kind;
                    a.confidence = f.confidence;
                    a.freq_hz = f.start_hz;
                    a.bw_hz = f.stop_hz - f.start_hz;
                }
                alerts.push(a);
            }
        } else {
            self.floor_hits = 0;
            if self.floor_alerted && delta < self.cfg.floor_rise_db / 2.0 {
                self.floor_clear += 1;
                if self.floor_clear >= self.cfg.clear_sweeps {
                    self.floor_alerted = false;
                    self.floor_clear = 0;
                    alerts.push(Alert {
                        kind_of_alert: AlertType::Cleared,
                        time: s.time_sec,
                        level_db: delta as f32,
                        ..Default::default()
                    });
                }
            }
            if !self.floor_alerted {
                // The baseline floor follows slow drift, not interference.
                self.floor_base += (0.02 * delta) as f32;
            }
        }
        self.log.extend_from_slice(&alerts);
        if self.log.len() > self.cfg.max_history {
            let extra = self.log.len() - self.cfg.max_history;
            self.log.drain(..extra);
        }
        alerts
    }

    fn push_hist(&mut self, fp: FloorPoint) {
        self.hist.push_back(fp);
        while self.hist.len() > self.cfg.max_history.max(1) {
            self.hist.pop_front();
        }
    }

    /// The alert log as CSV text.
    pub fn log_csv(&self) -> String {
        let mut s = String::from(
            "unix_time,event,freq_hz,bandwidth_hz,level_db,source,confidence,comb_spacing_hz,comb_teeth\n",
        );
        for a in &self.log {
            s.push_str(&format!(
                "{:.0},{},{:.0},{:.0},{:.1},{},{:.2},{:.0},{}\n",
                a.time,
                a.kind_of_alert.name(),
                a.freq_hz,
                a.bw_hz,
                a.level_db,
                a.kind.name(),
                a.confidence,
                a.spacing_hz,
                a.count
            ));
        }
        s
    }

    /// The floor history as CSV text.
    pub fn floor_csv(&self) -> String {
        let mut s = String::from("unix_time,floor_dbfs,change_vs_baseline_db\n");
        for p in &self.hist {
            s.push_str(&format!(
                "{:.0},{:.2},{:.2}\n",
                p.time, p.floor_db, p.delta_db
            ));
        }
        s
    }
}

// ------------------------------------------------------------------ walk

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Reading {
    pub time: f64,
    pub pos: Option<(f64, f64)>,
    /// Band power (dBFS, without the ignored signals).
    pub power_db: f32,
    /// Above the reference.
    pub level_db: f32,
    pub floor_db: f32,
    pub peak_hz: f64,
    pub peak_db: f32,
    pub kind: Kind,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct WalkConfig {
    /// The meter is full at this many dB above the reference.
    pub range_db: f64,
    pub attack: f64,
    pub decay: f64,
    pub spur: SpurConfig,
}

impl Default for WalkConfig {
    fn default() -> Self {
        WalkConfig {
            range_db: 25.0,
            attack: 0.6,
            decay: 0.2,
            spur: SpurConfig::default(),
        }
    }
}

/// Turns sweeps into a loud / quiet meter while you walk, and logs them.
#[derive(Debug, Clone, Default)]
pub struct Walk {
    cfg: WalkConfig,
    rd: Vec<Reading>,
    ignore: Vec<Spur>,
    recent: VecDeque<f32>,
    smoothed: f32,
    min_smoothed: f32,
    reference: f32,
    meter: f32,
    manual_ref: bool,
    have: bool,
    last: Sweep,
}

/// The most readings that a walk keeps.
pub const MAX_READINGS: usize = 100_000;

impl Walk {
    pub fn new(cfg: WalkConfig) -> Walk {
        Walk {
            cfg,
            ..Default::default()
        }
    }

    fn ignored(&self, f: f64, bin: f64) -> bool {
        self.ignore
            .iter()
            .any(|g| (f - g.freq_hz).abs() <= g.bw_hz.max(2.0 * bin))
    }

    pub fn add(&mut self, s: &Sweep, pos: Option<(f64, f64)>) -> Reading {
        self.last = s.clone();
        let mut r = Reading {
            time: s.time_sec,
            floor_db: s.floor_overall_db,
            pos,
            ..Default::default()
        };
        let (mut p, mut cnt) = (0.0, 0usize);
        for i in 0..s.bins() {
            if !self.ignored(s.freq_of(i), s.bin_hz) && s.db[i].is_finite() {
                p += 10f64.powf(s.db[i] as f64 / 10.0);
                cnt += 1;
            }
        }
        r.power_db = if cnt > 0 {
            (10.0 * (p / cnt as f64).max(1e-30).log10()) as f32
        } else {
            -150.0
        };
        if !self.have {
            self.smoothed = r.power_db;
            self.min_smoothed = r.power_db;
            self.have = true;
        } else {
            let a = if r.power_db > self.smoothed {
                self.cfg.attack
            } else {
                self.cfg.decay
            };
            self.smoothed += (a * (r.power_db - self.smoothed) as f64) as f32;
            self.min_smoothed = self.min_smoothed.min(self.smoothed);
        }
        r.level_db = r.power_db - self.reference_db();
        self.meter = (((self.smoothed - self.reference_db()) as f64) / self.cfg.range_db.max(1.0))
            .clamp(0.0, 1.0) as f32;
        let use_: Vec<Spur> = find_spurs(s, &self.cfg.spur)
            .into_iter()
            .filter(|x| !self.ignored(x.freq_hz, s.bin_hz))
            .collect();
        for x in &use_ {
            if x.level_db > r.peak_db {
                r.peak_db = x.level_db;
                r.peak_hz = x.freq_hz;
            }
        }
        let mut bc = 0.0;
        for f in classify(&use_, &find_humps(s, &[], 4.0, 400e3), s.bin_hz) {
            if f.confidence > bc {
                bc = f.confidence;
                r.kind = f.kind;
            }
        }
        self.recent.push_back(r.power_db);
        if self.recent.len() > 6 {
            self.recent.pop_front();
        }
        if self.rd.len() >= MAX_READINGS {
            self.rd.remove(0);
        }
        self.rd.push(r);
        r
    }

    /// The quiet level: the smoothed power now is 0 dB.
    pub fn set_reference_now(&mut self) {
        if self.have {
            self.reference = self.smoothed;
            self.manual_ref = true;
        }
    }
    pub fn clear_reference(&mut self) {
        self.manual_ref = false;
    }
    /// The spurs seen now are normal: left out of the power from now on.
    pub fn ignore_now(&mut self) {
        self.ignore = find_spurs(&self.last, &self.cfg.spur);
        self.recent.clear();
        self.have = false;
        self.manual_ref = false;
    }
    pub fn clear_ignore(&mut self) {
        self.ignore.clear();
    }
    pub fn clear(&mut self) {
        self.rd.clear();
        self.recent.clear();
        self.have = false;
        self.manual_ref = false;
        self.meter = 0.0;
        self.smoothed = 0.0;
        self.min_smoothed = 0.0;
    }
    /// 0 (quiet) .. 1 (loud).
    pub fn meter(&self) -> f32 {
        self.meter
    }
    pub fn smoothed_db(&self) -> f32 {
        self.smoothed
    }
    pub fn reference_db(&self) -> f32 {
        if self.manual_ref {
            self.reference
        } else {
            self.min_smoothed
        }
    }
    /// +1 louder, -1 quieter, 0 steady.
    pub fn trend(&self) -> i32 {
        if self.recent.len() < 6 {
            return 0;
        }
        let r = &self.recent;
        let a = (r[3] + r[4] + r[5]) / 3.0;
        let b = (r[0] + r[1] + r[2]) / 3.0;
        if a - b > 1.0 {
            1
        } else if a - b < -1.0 {
            -1
        } else {
            0
        }
    }
    pub fn readings(&self) -> &[Reading] {
        &self.rd
    }
    pub fn loudest(&self) -> Option<usize> {
        (0..self.rd.len()).max_by(|&a, &b| self.rd[a].power_db.total_cmp(&self.rd[b].power_db))
    }

    pub fn csv(&self) -> String {
        let mut s = String::from(
            "time_utc,unix_time,latitude,longitude,power_dbfs,level_db,floor_dbfs,strongest_spur_hz,strongest_spur_db,source\n",
        );
        for r in &self.rd {
            let pos = r
                .pos
                .map(|(la, lo)| format!("{la:.6},{lo:.6}"))
                .unwrap_or_else(|| ",".into());
            s.push_str(&format!(
                "{},{:.0},{},{:.2},{:.2},{:.2},{:.0},{:.1},{}\n",
                iso_time(r.time),
                r.time,
                pos,
                r.power_db,
                r.level_db,
                r.floor_db,
                r.peak_hz,
                r.peak_db,
                r.kind.name()
            ));
        }
        s
    }

    /// One waypoint per reading with a position.
    pub fn gpx(&self) -> String {
        let mut s = String::from(
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<gpx version=\"1.1\" creator=\"OnAir interference hunter\" xmlns=\"http://www.topografix.com/GPX/1/1\">\n",
        );
        for r in &self.rd {
            if let Some((la, lo)) = r.pos {
                s.push_str(&format!("<wpt lat=\"{la:.6}\" lon=\"{lo:.6}\"><time>{}</time><name>{:+.1} dB</name><desc>{}, strongest spur {:.4} MHz</desc></wpt>\n", iso_time(r.time), r.level_db, r.kind.name(), r.peak_hz / 1e6));
            }
        }
        s.push_str("</gpx>\n");
        s
    }
}

/// UTC time as ISO 8601 (seconds).
pub fn iso_time(t: f64) -> String {
    let secs = if t.is_finite() { t.floor() as i64 } else { 0 };
    let days = secs.div_euclid(86_400);
    let rem = secs.rem_euclid(86_400);
    // Civil from days (H. Hinnant's algorithm).
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = if m <= 2 { y + 1 } else { y };
    format!(
        "{y:04}-{m:02}-{d:02}T{:02}:{:02}:{:02}Z",
        rem / 3600,
        rem / 60 % 60,
        rem % 60
    )
}

/// A position from an NMEA 0183 sentence.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct GpsFix {
    pub valid: bool,
    pub lat: f64,
    pub lon: f64,
    pub sats: u32,
    /// Seconds of the UTC day (-1: none).
    pub utc_sec: f64,
}

fn nmea_angle(v: &str, hemi: &str, deg_digits: usize) -> Option<f64> {
    if v.len() < deg_digits + 2 || hemi.is_empty() || !v.is_char_boundary(deg_digits) {
        return None;
    }
    let deg: f64 = v[..deg_digits].parse().ok()?;
    let min: f64 = v[deg_digits..].parse().ok()?;
    let r = deg + min / 60.0;
    Some(if hemi.starts_with(['S', 'W']) { -r } else { r })
}

/// GGA or RMC of any talker; the checksum is checked when there is one.
pub fn parse_nmea(line: &str) -> Option<GpsFix> {
    let line = line.trim_end_matches(['\r', '\n', ' ']);
    if line.len() < 8 || !line.starts_with('$') {
        return None;
    }
    let (body, sum) = match line.find('*') {
        Some(st) => (&line[1..st], Some(&line[st + 1..])),
        None => (&line[1..], None),
    };
    if let Some(sum) = sum {
        let x = body.bytes().fold(0u8, |a, b| a ^ b);
        let want = u8::from_str_radix(sum.get(..2)?, 16).ok()?;
        if want != x {
            return None;
        }
    }
    let f: Vec<&str> = body.split(',').collect();
    if f[0].len() < 5 {
        return None;
    }
    let ty = &f[0][f[0].len() - 3..];
    let utc = |t: &str| -> f64 {
        if t.len() >= 6 && t.is_char_boundary(2) && t.is_char_boundary(4) {
            let h: f64 = t[..2].parse().unwrap_or(0.0);
            let m: f64 = t[2..4].parse().unwrap_or(0.0);
            let s: f64 = t[4..].parse().unwrap_or(0.0);
            h * 3600.0 + m * 60.0 + s
        } else {
            -1.0
        }
    };
    let mut fix = GpsFix::default();
    if ty == "GGA" && f.len() >= 8 {
        let la = nmea_angle(f[2], f[3], 2);
        let lo = nmea_angle(f[4], f[5], 3);
        fix.utc_sec = utc(f[1]);
        fix.sats = f[7].parse().unwrap_or(0);
        fix.valid = f[6].parse::<u32>().unwrap_or(0) > 0 && la.is_some() && lo.is_some();
        fix.lat = la.unwrap_or(0.0);
        fix.lon = lo.unwrap_or(0.0);
        return Some(fix);
    }
    if ty == "RMC" && f.len() >= 7 {
        let la = nmea_angle(f[3], f[4], 2);
        let lo = nmea_angle(f[5], f[6], 3);
        fix.utc_sec = utc(f[1]);
        fix.valid = f[2] == "A" && la.is_some() && lo.is_some();
        fix.lat = la.unwrap_or(0.0);
        fix.lon = lo.unwrap_or(0.0);
        return Some(fix);
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::Rng;

    /// A flat sweep at -100 dB with noise, 0..30 MHz, 5 kHz bins.
    fn flat(seed: u64) -> Sweep {
        let mut rng = Rng::new(seed);
        let n = 6000;
        let db: Vec<f32> = (0..n).map(|_| -100.0 + rng.gauss() as f32 * 0.7).collect();
        Sweep {
            start_hz: 0.0,
            bin_hz: 5e3,
            time_sec: seed as f64,
            floor_db: vec![-100.0; n],
            floor_overall_db: -100.0,
            db,
        }
    }

    fn add_spur(s: &mut Sweep, hz: f64, db: f32) {
        let i = (hz / s.bin_hz).round() as usize;
        s.db[i] = s.db[i].max(-100.0 + db);
    }

    #[test]
    fn spurs_and_comb_give_a_switching_supply() {
        let mut s = flat(1);
        for k in 0..12 {
            add_spur(&mut s, 2.0e6 + k as f64 * 65e3, 20.0);
        }
        add_spur(&mut s, 25e6, 30.0); // a clock harmonic
        let sp = find_spurs(&s, &SpurConfig::default());
        assert_eq!(sp.len(), 13, "{sp:?}");
        let c = find_comb(&sp, s.bin_hz);
        assert!(c.ok() && (c.spacing_hz - 65e3).abs() < 100.0, "{c:?}");
        let f = classify(&sp, &[], s.bin_hz);
        assert_eq!(f[0].kind, Kind::SwitchingSupply);
        assert_eq!(f[0].count, 12);
        let leak = f.iter().find(|f| f.kind == Kind::LoLeak).unwrap();
        assert_eq!(leak.clock_hz, 25e6);
    }

    #[test]
    fn hump_with_ham_notches_is_powerline() {
        let mut s = flat(2);
        for i in 0..s.bins() {
            let f = s.freq_of(i);
            let in_ham = HAM.iter().any(|b| f >= b.0 && f <= b.1);
            if (2.5e6..25e6).contains(&f) && !in_ham {
                s.db[i] += 12.0;
            }
        }
        let h = find_humps(&s, &[], 4.0, 400e3);
        assert!(!h.is_empty());
        let f = classify(&[], &h, s.bin_hz);
        assert!(
            f.iter()
                .any(|f| f.kind == Kind::Powerline && f.ham_notches >= 2),
            "{f:?} {h:?}"
        );
    }

    #[test]
    fn monitor_learns_alerts_and_clears() {
        let mut m = Monitor::new(MonitorConfig::default());
        for k in 0..5 {
            assert!(m.add(&flat(10 + k)).is_empty());
        }
        assert!(!m.learning());
        let mut s = flat(20);
        add_spur(&mut s, 7.3e6, 25.0);
        assert!(m.add(&s).is_empty()); // seen once
        let mut s = flat(21);
        add_spur(&mut s, 7.3e6, 25.0);
        let a = m.add(&s);
        assert_eq!(a.len(), 1);
        assert_eq!(a[0].kind_of_alert, AlertType::NewSpur);
        assert!((a[0].freq_hz - 7.3e6).abs() < 3e3);
        // Floor rise.
        let mut raised = Vec::new();
        for k in 0..2 {
            let mut s = flat(30 + k);
            s.floor_overall_db = -94.0;
            add_spur(&mut s, 7.3e6, 25.0);
            raised.extend(m.add(&s));
        }
        assert!(
            raised
                .iter()
                .any(|a| a.kind_of_alert == AlertType::FloorRise)
        );
        let mut cleared = Vec::new();
        for k in 0..3 {
            cleared.extend(m.add(&flat(40 + k)));
        }
        assert_eq!(
            cleared
                .iter()
                .filter(|a| a.kind_of_alert == AlertType::Cleared)
                .count(),
            2
        );
        assert!(m.log_csv().lines().count() >= 5);
        assert!(m.floor_csv().lines().count() > 10);
    }

    #[test]
    fn walk_meter_and_exports() {
        let mut w = Walk::new(WalkConfig::default());
        for k in 0..6 {
            let mut s = flat(50 + k);
            s.db.iter_mut().for_each(|v| *v += 3.0 * k as f32);
            w.add(&s, Some((54.0 + k as f64 * 1e-4, 25.0)));
        }
        assert_eq!(w.trend(), 1);
        assert!(w.meter() > 0.3);
        assert_eq!(w.loudest(), Some(5));
        assert_eq!(w.gpx().matches("<wpt").count(), 6);
        assert!(w.csv().contains("54.000000,25.000000"));
        w.ignore_now();
        w.clear();
        assert!(w.readings().is_empty());
    }

    #[test]
    fn nmea_and_time() {
        let f = parse_nmea("$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47")
            .unwrap();
        assert!(f.valid && (f.lat - 48.1173).abs() < 1e-4 && (f.lon - 11.516_666).abs() < 1e-4);
        assert_eq!(f.sats, 8);
        assert!(
            parse_nmea("$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*48")
                .is_none()
        );
        let r = parse_nmea("$GPRMC,123519,A,4807.038,S,01131.000,W,022.4,084.4,230394,003.1,W")
            .unwrap();
        assert!(r.valid && r.lat < 0.0 && r.lon < 0.0);
        assert!(parse_nmea("$\u{1F600}\u{1F600}*zz").is_none());
        assert_eq!(iso_time(0.0), "1970-01-01T00:00:00Z");
        assert_eq!(iso_time(1_700_000_000.0), "2023-11-14T22:13:20Z");
    }

    #[test]
    fn sweep_from_iq_and_bad_input() {
        let fs = 1e6;
        let mut x = crate::util::tone(65536, fs, 123e3, 0.5);
        crate::util::add_noise(&mut x, 30.0, &mut Rng::new(4));
        let s = sweep_from_clip(&x, fs, 7e6, 1024, 0.0);
        let sp = find_spurs(&s, &SpurConfig::default());
        assert!(
            sp.iter().any(|p| (p.freq_hz - 7.123e6).abs() < 2e3),
            "{sp:?}"
        );
        let mut bad = flat(1);
        bad.db[5] = f32::NAN;
        assert!(find_spurs(&bad, &SpurConfig::default()).is_empty());
        let mut m = Monitor::default();
        assert!(m.add(&bad).is_empty());
        assert!(find_comb(&[], 1.0) == Comb::default());
    }
}
