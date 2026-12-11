// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The scan core (C++ `FastScanner::configure` and `processHop`): one block
//! of samples of one step goes in; the averaged FFT of the block, the step
//! shape correction, the floor, the detector, the hit tracker, the channel
//! qualifier and the traces of the whole range (current, average, max-hold,
//! min-hold, floor, coverage) are updated. No radio and no thread: the
//! engine tap ([`super::FastScanTap`]) feeds it.

use rusty_air_sdr_core::Complex32;
use rustfft::{Fft, FftPlanner};
use std::sync::Arc;

use super::floor::{DynamicFloor, HopCalibration};
use super::hits::{HitEvent, HitTracker, find_candidates};
use super::plan::{FastPlan, plan_fast};
use super::profile::FastScanConfig;
use super::qualify::{ChannelInfo, Qualifier};
use super::radio::RadioProfile;

/// The power traces of the whole range, one value per bin of the grid.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Traces {
    /// Frequency of bin 0 and the bin width.
    pub start_hz: f64,
    pub bin_hz: f64,
    /// Goes up at each step.
    pub seq: u64,
    /// The newest look (dBFS).
    pub cur: Vec<f32>,
    /// Running average of the looks.
    pub avg: Vec<f32>,
    /// Highest look (max-hold).
    pub max: Vec<f32>,
    /// Lowest look (min-hold).
    pub min: Vec<f32>,
    /// The noise floor.
    pub floor: Vec<f32>,
    /// 1: looked at in this pass, 0.5: in an earlier pass only, 0: never.
    pub coverage: Vec<f32>,
    /// True: excluded bin.
    pub mask: Vec<bool>,
}

impl Traces {
    pub fn bins(&self) -> usize {
        self.cur.len()
    }
    pub fn freq_of(&self, i: usize) -> f64 {
        self.start_hz + i as f64 * self.bin_hz
    }
}

/// No value yet.
pub const NO_DB: f32 = -150.0;

/// See the module text.
pub struct FastScanner {
    cfg: FastScanConfig,
    plan: FastPlan,
    fft: Arc<dyn Fft<f32>>,
    win: Vec<f32>,
    win_sum: f32,
    buf: Vec<Complex32>,
    pw: Vec<f32>,
    cal: HopCalibration,
    floor: DynamicFloor,
    tracker: HitTracker,
    qual: Qualifier,
    traces: Traces,
    last_t: Vec<f64>,
    pass: u64,
    visited: Vec<u64>,
    dc_frac: f64,
}

/// The fewest steps for the step-shape calibration (a signal must be at one
/// position of a minority of the steps).
const MIN_CAL_HOPS: usize = 5;

impl FastScanner {
    /// A scanner for `c` on radio `r` (at `r.rate_hz`, the source's rate).
    pub fn new(c: &FastScanConfig, r: &RadioProfile) -> Result<FastScanner, String> {
        let plan = plan_fast(c, r);
        if plan.hops.is_empty() || plan.total_bins == 0 {
            return Err("nothing to scan: the bands are empty, excluded or too wide".into());
        }
        let n = plan.fft_size;
        let win: Vec<f32> = (0..n)
            .map(|i| (0.5 - 0.5 * (std::f64::consts::TAU * i as f64 / n as f64).cos()) as f32)
            .collect();
        let win_sum = win.iter().sum();
        let mut cal = HopCalibration::default();
        cal.configure(plan.bins_per_hop);
        let mut floor = DynamicFloor::default();
        floor.configure(plan.total_bins, c.floor);
        let tb = plan.total_bins;
        let traces = Traces {
            start_hz: plan.start_hz,
            bin_hz: plan.bin_hz,
            seq: 0,
            cur: vec![NO_DB; tb],
            avg: vec![NO_DB; tb],
            max: vec![NO_DB; tb],
            min: vec![NO_DB; tb],
            floor: vec![NO_DB; tb],
            coverage: vec![0.0; tb],
            mask: plan.mask.clone(),
        };
        Ok(FastScanner {
            cfg: c.clone(),
            fft: FftPlanner::new().plan_fft_forward(n),
            win,
            win_sum,
            buf: vec![Complex32::default(); n],
            pw: vec![0.0; n],
            cal,
            floor,
            tracker: HitTracker::new(c.hits),
            qual: Qualifier::new(c.qualify),
            traces,
            last_t: vec![0.0; plan.hops.len()],
            pass: 0,
            visited: vec![0; tb],
            dc_frac: r.dc_frac,
            plan,
        })
    }

    pub fn plan(&self) -> &FastPlan {
        &self.plan
    }
    pub fn config(&self) -> &FastScanConfig {
        &self.cfg
    }
    pub fn traces(&self) -> &Traces {
        &self.traces
    }
    pub fn tracker(&self) -> &HitTracker {
        &self.tracker
    }
    pub fn tracker_mut(&mut self) -> &mut HitTracker {
        &mut self.tracker
    }
    /// The number of the pass now (from 1 after [`Self::begin_pass`]).
    pub fn pass(&self) -> u64 {
        self.pass
    }

    /// A new pass over the range begins.
    pub fn begin_pass(&mut self) {
        self.pass += 1;
        for (c, &v) in self.traces.coverage.iter_mut().zip(&self.visited) {
            *c = if v > 0 { 0.5 } else { 0.0 };
        }
    }

    /// The channel list (see [`Qualifier::channels`]).
    pub fn channels(&self, reliable_only: bool) -> Vec<ChannelInfo> {
        self.qual.channels(self.tracker.hits(), reliable_only)
    }

    pub fn remove_hit(&mut self, id: u64) {
        self.tracker.remove(id);
        self.qual.forget(id);
    }

    /// Clear the average, max-hold and min-hold traces (not the floor).
    pub fn reset_traces(&mut self) {
        let t = &mut self.traces;
        for v in [&mut t.avg, &mut t.max, &mut t.min] {
            v.fill(NO_DB);
        }
        t.seq += 1;
    }

    /// Averaged power of the block into `pw`, DC in the middle (a full
    /// scale tone reads 1.0 on its bin). False when the block is too short.
    fn psd(&mut self, x: &[Complex32]) -> bool {
        let n = self.plan.fft_size;
        if x.len() < n {
            return false;
        }
        let step = (n / 2).max(1);
        let k = (x.len() - n) / step + 1;
        let mut acc = vec![0.0f32; n];
        for b in 0..k {
            for (o, (s, w)) in self.buf.iter_mut().zip(x[b * step..].iter().zip(&self.win)) {
                *o = s * *w;
            }
            self.fft.process(&mut self.buf);
            for (a, v) in acc.iter_mut().zip(&self.buf) {
                *a += v.norm_sqr();
            }
        }
        let norm = 1.0 / (k as f32 * self.win_sum * self.win_sum);
        for (i, a) in acc.iter().enumerate() {
            self.pw[(i + n / 2) % n] = (a * norm).max(1e-14).log10() * 10.0;
        }
        true
    }

    /// One block of step `hop`, taken at `centre_hz` (the step's own
    /// centre on a radio that retunes; the fixed centre of a file) at time
    /// `t`. Bins of the step outside the good part of the capture are
    /// left as they are. Returns the hit events.
    pub fn process_hop(
        &mut self,
        hop: usize,
        x: &[Complex32],
        centre_hz: f64,
        t: f64,
    ) -> Vec<HitEvent> {
        let mut ev = Vec::new();
        let Some(h) = self.plan.hops.get(hop).copied() else {
            return ev;
        };
        if !self.psd(x) {
            return ev;
        }
        let n = self.plan.fft_size as i64;
        let u = self.plan.bins_per_hop as i64;
        let bin = self.plan.bin_hz;
        // the DC spot of the capture is interpolated from the bins next to it
        let dc_frac = if h.dc_bin { self.dc_frac } else { 0.0 };
        if dc_frac > 0.0 && n > 32 {
            let d = (n / 2) as usize;
            let w = ((dc_frac * n as f64 * 0.5).ceil() as usize).max(2);
            let (a, b) = (self.pw[d - w - 1], self.pw[d + w + 1]);
            for k in 0..=2 * w {
                self.pw[d - w + k] = a + (b - a) * (k + 1) as f32 / (2 * w + 2) as f32;
            }
        }
        let Some((j0, j1, base)) = self.hop_window(hop, centre_hz) else {
            return ev;
        };
        let (j0, j1, off) = (j0 as i64, j1 as i64, base - (n / 2 - u / 2));
        let mut step: Vec<f32> = (0..u)
            .map(|j| self.pw[(base + j).clamp(0, n - 1) as usize])
            .collect();
        // The shape of the step is learned as the median over the steps: with
        // few steps it learns the signals themselves and takes away a steady
        // carrier (or makes a wide one flat), so it is not used then.
        if off == 0 && j0 == 0 && j1 == h.n_bins as i64 && self.plan.hops.len() >= MIN_CAL_HOPS {
            self.cal.apply(&mut step);
        }
        let (j0, j1) = (j0 as usize, j1 as usize);
        let part = &step[j0..j1];
        let g0 = h.first_bin + j0;
        let mut tmp = part.to_vec();
        let mid = tmp.len() / 2;
        let med = *tmp.select_nth_unstable_by(mid, f32::total_cmp).1;
        self.floor.update(g0, part, t, med - 1.0);
        let nb = part.len();
        let fl = &self.floor.floors()[g0..g0 + nb];
        let det = self.tracker.detect_db();
        let cands = find_candidates(
            part,
            fl,
            self.plan.freq_of(g0),
            bin,
            det,
            det.min(4.0),
            1,
            Some(&self.plan.mask[g0..g0 + nb]),
        );
        let lo = self.plan.freq_of(g0) - bin * 0.5;
        let hi = self.plan.freq_of(g0 + nb - 1) + bin * 0.5;
        self.tracker.observe(t, lo, hi, &cands, &mut ev);
        self.qual.look(&h, bin, self.pass, t, self.tracker.hits());
        let dt = if self.last_t[hop] > 0.0 {
            (t - self.last_t[hop]).max(0.0)
        } else {
            0.0
        };
        self.last_t[hop] = t;
        let fall = self.cfg.maxhold_fall_db_per_s * dt as f32;
        let al = self.cfg.avg_alpha;
        let tr = &mut self.traces;
        for (j, &v) in part.iter().enumerate() {
            let b = g0 + j;
            tr.cur[b] = v;
            tr.avg[b] = if tr.avg[b] <= NO_DB {
                v
            } else {
                tr.avg[b] + al * (v - tr.avg[b])
            };
            tr.max[b] = if tr.max[b] <= NO_DB {
                v
            } else {
                v.max(tr.max[b] - fall)
            };
            tr.min[b] = if tr.min[b] <= NO_DB {
                v
            } else {
                v.min(tr.min[b])
            };
            tr.floor[b] = fl[j];
            tr.coverage[b] = 1.0;
            self.visited[b] = self.pass.max(1);
        }
        tr.seq += 1;
        ev
    }

    /// The bins [j0, j1) of step `hop` that a capture at `centre_hz` holds
    /// in its good part (5 % of the rate at each edge is not used), and
    /// the FFT index of bin 0 of the step. None: fewer than two bins.
    pub fn hop_window(&self, hop: usize, centre_hz: f64) -> Option<(usize, usize, i64)> {
        let h = self.plan.hops.get(hop)?;
        let n = self.plan.fft_size as i64;
        let u = self.plan.bins_per_hop as i64;
        let off = ((h.center_hz - centre_hz) / self.plan.bin_hz).round() as i64;
        let base = n / 2 - u / 2 + off;
        let edge = n / 20;
        let j0 = (edge - base).max(0);
        let j1 = (n - edge - base).min(h.n_bins as i64);
        (j1 - j0 >= 2).then_some((j0 as usize, j1 as usize, base))
    }

    /// Stop: every active hit ends.
    pub fn end_all(&mut self) -> Vec<HitEvent> {
        let mut ev = Vec::new();
        self.tracker.end_all(&mut ev);
        ev
    }
}
