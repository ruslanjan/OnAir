// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The step plan of a scan (C++ `fastscan/plan.cpp`, `planFast`): the FFT
//! size from the wanted bin width, the usable bins per step, the step
//! centres over the bands on one bin grid, the excluded bins, the priority
//! steps put in between the others, and the estimated time of a pass.

use super::profile::FastScanConfig;
use super::radio::RadioProfile;
use super::ranges::{FreqRange, span_of};

/// Most bins of the joined trace.
pub const MAX_BINS: usize = 8 << 20;
/// Most steps of a plan.
pub const MAX_HOPS: usize = 50_000;

/// One step (one centre frequency).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Hop {
    pub center_hz: f64,
    /// The usable span of the step.
    pub lo_hz: f64,
    pub hi_hz: f64,
    /// The radio has a DC spike at the centre of this step.
    pub dc_bin: bool,
    /// Its place on the joined grid.
    pub first_bin: usize,
    pub n_bins: usize,
    pub priority: bool,
}

/// See the module text.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct FastPlan {
    /// Frequency of bin 0 and the bin width.
    pub start_hz: f64,
    pub bin_hz: f64,
    pub rate_hz: f64,
    pub fft_size: usize,
    /// FFTs averaged per step (50 % overlap).
    pub averages: usize,
    pub bins_per_hop: usize,
    pub total_bins: usize,
    pub samples_per_hop: usize,
    pub settle_s: f64,
    pub dwell_s: f64,
    pub hops: Vec<Hop>,
    /// Step indexes of one pass, priority steps put in between.
    pub order: Vec<usize>,
    /// True: excluded bin.
    pub mask: Vec<bool>,
    /// Estimated time of one pass.
    pub pass_s: f64,
    /// Width really scanned (exclusions taken out).
    pub covered_hz: f64,
    pub mhz_per_s: f64,
}

impl FastPlan {
    pub fn freq_of(&self, bin: usize) -> f64 {
        self.start_hz + bin as f64 * self.bin_hz
    }
    /// The grid bin of a frequency; None outside.
    pub fn bin_of(&self, hz: f64) -> Option<usize> {
        let f = ((hz - self.start_hz) / self.bin_hz + 0.5).floor();
        (f >= 0.0 && f < self.total_bins as f64).then_some(f as usize)
    }
    /// The whole range of the plan.
    pub fn span(&self) -> FreqRange {
        FreqRange::new(
            self.start_hz,
            self.freq_of(self.total_bins.saturating_sub(1)),
        )
    }
}

/// The plan of `c` on radio `r` (at `r.rate_hz`). No steps when the bands
/// are empty, wholly excluded or too wide.
pub fn plan_fast(c: &FastScanConfig, r: &RadioProfile) -> FastPlan {
    let rate = r.rate_hz.max(1.0);
    let l = (rate / c.bin_hz.max(1.0))
        .max(16.0)
        .log2()
        .round()
        .clamp(4.0, 18.0) as u32;
    let fft = 1usize << l;
    let mut p = FastPlan {
        rate_hz: rate,
        fft_size: fft,
        bin_hz: rate / fft as f64,
        ..FastPlan::default()
    };
    let usable = if c.crop_frac >= 0.0 {
        1.0 - 2.0 * c.crop_frac.min(0.45)
    } else {
        r.usable_frac
    };
    p.bins_per_hop = (((fft as f64 * usable).floor() as usize) & !1).max(2);
    p.settle_s = if c.settle_s >= 0.0 {
        c.settle_s
    } else {
        r.settle_s
    };
    p.dwell_s = c.dwell_s.max(r.min_dwell_s);
    let step = fft / 2;
    p.averages =
        (((p.dwell_s * rate - fft as f64) / step as f64).floor() as i64 + 1).max(1) as usize;
    p.samples_per_hop = fft + (p.averages - 1) * step;
    let bands: Vec<FreqRange> = c
        .bands
        .iter()
        .copied()
        .filter(|b| b.hi_hz > b.lo_hz)
        .collect();
    let Some(all) = span_of(&bands) else {
        return p;
    };
    let total = ((all.hi_hz - all.lo_hz) / p.bin_hz).floor() as usize + 1;
    if total > MAX_BINS || total / p.bins_per_hop > MAX_HOPS {
        return p;
    }
    p.start_hz = all.lo_hz;
    p.total_bins = total;
    p.mask = vec![false; total];
    for e in &c.exclusions {
        let a = ((e.lo_hz - all.lo_hz) / p.bin_hz).ceil().max(0.0) as usize;
        let b = ((e.hi_hz - all.lo_hz) / p.bin_hz).floor();
        if b < 0.0 {
            continue;
        }
        for m in p.mask.iter_mut().take((b as usize + 1).min(total)).skip(a) {
            *m = true;
        }
    }
    let bph = p.bins_per_hop;
    for b in &bands {
        let b0 = ((b.lo_hz - all.lo_hz) / p.bin_hz + 0.5).floor().max(0.0) as usize;
        let b1 = (((b.hi_hz - all.lo_hz) / p.bin_hz).floor() as usize + 1).min(total);
        let mut first = b0;
        while first < b1 {
            let n = bph.min(b1 - first);
            let lo = p.freq_of(first);
            let hi = p.freq_of(first + n - 1);
            first += bph;
            if c.exclusions.iter().any(|e| lo >= e.lo_hz && hi <= e.hi_hz) {
                continue;
            }
            p.hops.push(Hop {
                center_hz: p.freq_of(first - bph + bph / 2),
                lo_hz: lo,
                hi_hz: hi,
                dc_bin: r.dc_frac > 0.0,
                first_bin: first - bph,
                n_bins: n,
                priority: c.priority.iter().any(|q| hi >= q.lo_hz && lo <= q.hi_hz),
            });
        }
    }
    p.hops.sort_by_key(|h| h.first_bin);
    p.hops.dedup_by_key(|h| h.first_bin);
    let prio: Vec<usize> = (0..p.hops.len()).filter(|&i| p.hops[i].priority).collect();
    let (mut pi, mut since) = (0, 0);
    for i in 0..p.hops.len() {
        p.order.push(i);
        since += 1;
        if !prio.is_empty() && c.priority_every > 0 && since >= c.priority_every {
            p.order.push(prio[pi % prio.len()]);
            pi += 1;
            since = 0;
        }
    }
    let per = p.settle_s + p.samples_per_hop as f64 / rate;
    p.pass_s = per * p.order.len() as f64;
    p.covered_hz = p
        .hops
        .iter()
        .map(|h| (0..h.n_bins).filter(|&i| !p.mask[h.first_bin + i]).count() as f64 * p.bin_hz)
        .sum();
    p.mhz_per_s = if p.pass_s > 0.0 {
        p.covered_hz / 1e6 / p.pass_s
    } else {
        0.0
    };
    p
}
