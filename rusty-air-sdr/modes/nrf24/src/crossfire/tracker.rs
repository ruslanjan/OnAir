// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// TBS Crossfire identification (868 / 915 MHz long-range RC link). Port of core/src/rclink/rc_crossfire.cpp, the
// Crossfire part of rc_rx.cpp and the test signal of tests/rclink/xf_test_gen.h. Identification and measurement only:
// the over-the-air frame format is not published, so no bit of a Crossfire packet is decoded (see docs/crossfire.md).
//
// Public facts used: the 150 Hz mode is 2-FSK (shift 42.48 kHz, 85.1 kBd) with one hop every 6.666 ms on a 260 kHz
// grid (50 uplink + 50 downlink channels, or 100 shared in the race modes), the downlink answering within 2.6 ms of
// the uplink; bands 860.165 - 885.905 and 902.165 - 927.905 MHz; a CE plan of 112 kHz from 863.093 MHz (g3gg0, "FPV
// analysis of TBS Crossfire"; TBS Crossfire manual). The 50 Hz and 4 Hz modes use LoRa and are not identified.
//
// The bursts come from the burst finder of rusty-air-sdr-mode-halow (`rclink::fsk`); each plausible FSK burst (width, length,
// shift) goes to the tracker, which names Crossfire only when three facts agree over about 0.8 s: the bursts sit on
// a 6.67 ms timing lattice, on a 260 kHz (or 112 kHz) frequency lattice over at least four channels, and each has the
// right width, length and shift.

use super::*;

/// Phases (seconds, modulo `t`) -> the window of width `w` holding the most of them (the first such start in input
/// order, as the C++). The C++ counted every pair (n^2 per trial period); here the phases are sorted and counted by
/// binary search, with the same result.
pub(super) fn best_window(
    ph: &[f64],
    t: f64,
    w: f64,
    skip: &[bool],
    sorted: &mut Vec<f64>,
) -> Cluster {
    sorted.clear();
    sorted.extend(ph.iter().zip(skip).filter(|(_, s)| !**s).map(|(p, _)| *p));
    sorted.sort_by(|a, b| a.total_cmp(b));
    let below = |x: f64| sorted.partition_point(|&p| p < x);
    let mut best = Cluster::default();
    for (i, &p) in ph.iter().enumerate() {
        if skip[i] {
            continue;
        }
        let mut c = below(p + w) - below(p);
        if p + w > t {
            c += below(p + w - t);
        }
        if c > best.count {
            best = Cluster {
                count: c,
                centre: p + 0.5 * w,
            };
        }
    }
    best
}

pub(super) fn members(ph: &[f64], t: f64, w: f64, skip: &[bool], c: Cluster, out: &mut Vec<usize>) {
    out.clear();
    if c.count == 0 {
        return;
    }
    for (j, &p) in ph.iter().enumerate() {
        if skip[j] {
            continue;
        }
        let d = (p - (c.centre - 0.5 * w)).rem_euclid(t);
        if d < w {
            out.push(j);
        }
    }
}

#[derive(Default)]
pub struct Tracker {
    pub(super) q: VecDeque<XfBurst>,
    pub(super) centre: f64,
}

impl Tracker {
    pub fn set_centre_hz(&mut self, hz: f64) {
        self.centre = hz;
    }
    pub fn reset(&mut self) {
        self.q.clear();
    }

    /// False: the burst does not look like a Crossfire FSK burst at all (width, length, shift).
    pub fn plausible(b: &XfBurst) -> bool {
        (60e3..=400e3).contains(&b.bw_hz)
            && (0.6e-3..=6e-3).contains(&b.dur_sec)
            && (32e3..=54e3).contains(&b.dev_hz)
    }

    pub fn add(&mut self, b: XfBurst) -> bool {
        if !Self::plausible(&b) || !b.t.is_finite() || !b.freq_hz.is_finite() {
            return false;
        }
        self.q.push_back(b);
        if self.q.len() > 150 {
            self.q.pop_front();
        }
        while self.q.front().is_some_and(|f| b.t - f.t > 0.8) {
            self.q.pop_front();
        }
        true
    }

    /// The best explanation of the last 0.8 s.
    pub fn evaluate(&self) -> XfLink {
        let mut out = XfLink::default();
        let n = self.q.len();
        if n < 12 {
            return out;
        }
        let w = 160e-6;
        let none = vec![false; n];
        let mut sorted = Vec::with_capacity(n);
        let mut ph = vec![0f64; n];
        let phases = |t: f64, ph: &mut [f64]| {
            for (i, b) in self.q.iter().enumerate() {
                ph[i] = b.t - t * (b.t / t).floor();
            }
        };
        let mut best_score = 0;
        let mut best_t = 0.0;
        // one train is enough to score; the second is added below
        let mut k = 0;
        loop {
            let t = 6.45e-3 + k as f64 * 0.5e-6;
            if t > 6.90e-3 {
                break;
            }
            k += 1;
            phases(t, &mut ph);
            let c = best_window(&ph, t, w, &none, &mut sorted);
            if c.count > best_score {
                best_score = c.count;
                best_t = t;
            }
        }
        if best_t == 0.0 {
            return out;
        }
        // refine around the best period
        let t0 = best_t;
        for k in 0..=20 {
            let t = t0 - 1e-6 + k as f64 * 0.1e-6;
            phases(t, &mut ph);
            let c = best_window(&ph, t, w, &none, &mut sorted);
            if c.count > best_score {
                best_score = c.count;
                best_t = t;
            }
        }
        let t = best_t;
        phases(t, &mut ph);
        let (mut in1, mut in2) = (Vec::new(), Vec::new());
        let c1 = best_window(&ph, t, w, &none, &mut sorted);
        members(&ph, t, w, &none, c1, &mut in1);
        // the second train (uplink / downlink): not within 2 windows of the first
        let mut skip = vec![false; n];
        for &i in &in1 {
            skip[i] = true;
        }
        for j in 0..n {
            let mut d = ph[j] - c1.centre;
            d -= t * ((d + 0.5 * t) / t).floor();
            if d.abs() < 2.0 * w {
                skip[j] = true;
            }
        }
        let c2 = best_window(&ph, t, w, &skip, &mut sorted);
        members(&ph, t, w, &skip, c2, &mut in2);
        let mut all = in1.clone();
        if c2.count >= 4 {
            all.extend_from_slice(&in2);
        }
        let m = all.len();
        // most of what was heard
        if m < 12 || m * 10 < n * 6 {
            return out;
        }
        // a clock error beyond 2.5 %: not a 150 Hz link
        if !(PERIOD_SEC * 0.975..=PERIOD_SEC * 1.025).contains(&t) {
            return out;
        }
        // the period must be the fundamental: some members exactly one period apart (a 50 Hz hopper on the same grid
        // would also fit every third slot)
        let mut one_apart = 0;
        for &a in &all {
            for &b in &all {
                let dt = self.q[b].t - self.q[a].t;
                if dt > 0.0 && (dt - t).abs() < w {
                    one_apart += 1;
                }
            }
        }
        if one_apart < 2 {
            return out;
        }
        let (mut dev_sum, mut dur_sum, mut snr_max) = (0.0, 0.0, -1e9f64);
        let (mut fmin, mut fmax) = (f64::MAX, f64::MIN);
        for &i in &all {
            let b = &self.q[i];
            dev_sum += b.dev_hz;
            dur_sum += b.dur_sec;
            snr_max = snr_max.max(b.snr_db as f64);
            fmin = fmin.min(b.freq_hz);
            fmax = fmax.max(b.freq_hz);
        }
        // the frequency lattice: the 260 kHz grid (or the 112 kHz grid of the CE plan)
        let (mut r, mut grid, mut phi0) = (0.0, 0.0, 0.0);
        for g in [GRID_HZ, GRID_CE_HZ] {
            let (mut sc, mut ss) = (0.0, 0.0);
            for &i in &all {
                let a = 2.0 * PI * (self.q[i].freq_hz / g).rem_euclid(1.0);
                sc += a.cos();
                ss += a.sin();
            }
            let rr = (sc * sc + ss * ss).sqrt() / m as f64;
            if rr > r {
                r = rr;
                grid = g;
                phi0 = ss.atan2(sc) / (2.0 * PI) * g;
            }
        }
        if r < 0.8 {
            return out;
        }
        let mut cells: Vec<i64> = all
            .iter()
            .map(|&i| ((self.q[i].freq_hz - phi0) / grid).round() as i64)
            .collect();
        cells.sort_unstable();
        cells.dedup();
        if cells.len() < 4 {
            return out;
        }
        out = XfLink {
            ok: true,
            period_sec: t,
            rate_hz: 1.0 / t,
            dev_hz: dev_sum / m as f64,
            mean_dur_sec: dur_sum / m as f64,
            snr_db: snr_max,
            bursts: m,
            channels: cells.len(),
            span_hz: fmax - fmin,
            grid_hz: grid,
            lattice_r: r,
            paired: false,
            band: 0,
        };
        if c2.count >= 4 {
            let d = (c2.centre - c1.centre).rem_euclid(t);
            out.paired = (d > 0.5e-3 && d < 4.5e-3) || (t - d > 0.5e-3 && t - d < 4.5e-3);
        }
        if self.centre > 0.0 {
            let f = 0.5 * (fmin + fmax);
            if f > 855e6 && f < 890e6 {
                out.band = 868;
            } else if f > 898e6 && f < 932e6 {
                out.band = 915;
            }
        }
        out
    }
}
