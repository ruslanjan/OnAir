// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Markers, traces and the removal of the LO spur.

use super::*;

/// A marker: the frequency of its bin (offset, Hz) and the level there.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Point {
    pub hz: f64,
    pub db: f32,
}

/// The highest bin within `radius` bins of the bin nearest to `want_hz` (NaN
/// bins skipped, a tie goes to the nearer bin). None outside the trace.
pub fn snap_to_peak(
    bins: &[f32],
    lo_hz: f64,
    bin_hz: f64,
    want_hz: f64,
    radius: i64,
) -> Option<Point> {
    if bins.is_empty() || !(bin_hz > 0.0) || !want_hz.is_finite() {
        return None;
    }
    let n = bins.len() as i64;
    let c = ((want_hz - lo_hz) / bin_hz).round();
    if !(c >= 0.0 && c < n as f64) {
        return None;
    }
    let c = c as i64;
    let mut best: Option<i64> = None;
    for d in 0..=radius.max(0) {
        for k in [c - d, c + d] {
            if k < 0 || k >= n || bins[k as usize].is_nan() {
                continue;
            }
            if best.is_none_or(|b| bins[k as usize] > bins[b as usize]) {
                best = Some(k);
            }
        }
    }
    best.map(|k| Point {
        hz: lo_hz + k as f64 * bin_hz,
        db: bins[k as usize],
    })
}

/// Live, peak-hold and averaged traces (the average is in linear power over
/// the last `avg_n` sweeps, exponential after the first ones).
#[derive(Clone, Debug, Default)]
pub struct Traces {
    pub live: Vec<f32>,
    pub peak: Vec<f32>,
    pub avg: Vec<f32>,
    pub(super) avg_pow: Vec<f64>,
    pub sweeps: u64,
    pub avg_n: u32,
}

impl Traces {
    pub fn update(&mut self, d: &[f32]) {
        if d.len() != self.live.len() {
            self.peak = d.to_vec();
            self.avg = d.to_vec();
            self.avg_pow = d.iter().map(|&v| lin(v as f64)).collect();
            self.sweeps = 0;
        }
        self.live = d.to_vec();
        self.sweeps += 1;
        let k = 1.0 / self.sweeps.min(self.avg_n.max(1) as u64) as f64;
        for i in 0..d.len() {
            self.peak[i] = self.peak[i].max(d[i]);
            if self.sweeps > 1 {
                self.avg_pow[i] += (lin(d[i] as f64) - self.avg_pow[i]) * k;
            }
            self.avg[i] = db(self.avg_pow[i]) as f32;
        }
    }

    pub fn reset_peak(&mut self) {
        self.peak = self.live.clone();
    }
}

/// Replace bins round `centre` (±`w` bins) that stand more than `thr` dB over
/// the median of their neighbours by that median (the LO leak at DC).
pub fn remove_spur(d: &mut [f32], centre: usize, w: usize, thr: f32) -> usize {
    let n = d.len() as i64;
    let (c, w) = (centre as i64, w.max(1) as i64);
    let mut nb: Vec<f32> = (c - 2 * w - 2..=c + 2 * w + 2)
        .filter(|&j| j >= 0 && j < n && (j - c).abs() > w && d[j as usize] > -199.0)
        .map(|j| d[j as usize])
        .collect();
    if nb.len() < 2 {
        return 0;
    }
    let med = percentile(&mut nb, 0.5);
    let mut changed = 0;
    for j in (c - w).max(0)..=(c + w).min(n - 1) {
        if d[j as usize] > med + thr {
            d[j as usize] = med;
            changed += 1;
        }
    }
    changed
}
impl Default for Point {
    fn default() -> Self {
        Point {
            hz: 0.0,
            db: -200.0,
        }
    }
}
