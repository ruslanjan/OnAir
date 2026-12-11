// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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

impl Kind {
    pub fn name(self) -> &'static str {
        match self {
            Kind::SwitchingSupply => "Switching power supply",
            Kind::LedLamp => "LED lamp or driver",
            Kind::Powerline => "Powerline (PLC)",
            Kind::LoLeak => "Local oscillator or clock leak",
            Kind::Broadcast => "FM broadcast station",
            Kind::Unknown => "Unknown",
        }
    }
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

pub(super) fn median_of(v: &mut [f32]) -> f32 {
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

fn overlaps_ham(lo: f64, hi: f64) -> bool {
    HAM.iter().any(|b| lo < b.1 && hi > b.0)
}

pub(super) fn near_clock(f: f64, bin_hz: f64) -> f64 {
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

pub(super) fn ok_sweep(s: &Sweep, min: usize) -> bool {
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
