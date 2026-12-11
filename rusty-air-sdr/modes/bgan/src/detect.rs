// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Carrier detector of a wide capture (port of the C++ Inmarsat all-carriers detector): averaged
//! spectrum, median floor, regions over a threshold; a new carrier must show in two searches in a row.

use rusty_air_sdr_core::Complex32;
use rustfft::{Fft, FftPlanner};
use std::sync::Arc;

#[derive(Clone, Debug)]
pub struct DetectorConfig {
    pub rate: f64,
    pub bin_hz: f64,
    pub search_sec: f64,
    pub slices: usize,
    pub threshold_db: f64,
    pub hold_sec: f64,
    pub dc_exclude_hz: f64,
    pub edge_fraction: f64,
    pub max_width_hz: f64,
}

#[derive(Clone, Debug)]
pub struct DetectedCarrier {
    pub id: i32,
    pub offset_hz: f64,
    pub width_hz: f64,
    pub snr_db: f32,
    pub last_seen: f64,
    pub seen: u32,
    pub confirmed: bool,
}

struct Region {
    freq: f64,
    width: f64,
    peak: f32,
}

pub struct CarrierDetector {
    cfg: DetectorConfig,
    nfft: usize,
    bin: f64,
    fft: Arc<dyn Fft<f32>>,
    win: Vec<f32>,
    fbuf: Vec<Complex32>,
    acc: Vec<f32>,
    acc_prev: Vec<f32>,
    fpos: usize,
    slices_done: usize,
    period_len: u64,
    period_pos: u64,
    slice_gap: u64,
    total: u64,
    searches: u64,
    next_id: i32,
    cars: Vec<DetectedCarrier>,
    floor_db: f64,
}

impl CarrierDetector {
    pub fn new(cfg: DetectorConfig) -> Self {
        let mut nfft = 1024usize;
        while cfg.rate / nfft as f64 > cfg.bin_hz && nfft < (1 << 18) {
            nfft *= 2;
        }
        let period_len = ((cfg.search_sec * cfg.rate) as u64).max(nfft as u64);
        let slice_gap = (nfft as u64).max(period_len / cfg.slices.max(1) as u64);
        let win = (0..nfft)
            .map(|i| {
                0.5 - 0.5 * (2.0 * std::f32::consts::PI * (i as f32 + 0.5) / nfft as f32).cos()
            })
            .collect();
        CarrierDetector {
            bin: cfg.rate / nfft as f64,
            fft: FftPlanner::new().plan_fft_forward(nfft),
            win,
            fbuf: vec![Complex32::default(); nfft],
            acc: vec![0.0; nfft],
            acc_prev: vec![0.0; nfft],
            fpos: 0,
            slices_done: 0,
            period_len,
            period_pos: 0,
            slice_gap,
            total: 0,
            searches: 0,
            next_id: 1,
            cars: Vec::new(),
            floor_db: -200.0,
            nfft,
            cfg,
        }
    }

    pub fn reset(&mut self) {
        self.acc.fill(0.0);
        self.acc_prev.fill(0.0);
        self.fpos = 0;
        self.slices_done = 0;
        self.period_pos = 0;
        self.total = 0;
        self.searches = 0;
        self.next_id = 1;
        self.cars.clear();
    }

    pub fn now(&self) -> f64 {
        self.total as f64 / self.cfg.rate
    }
    pub fn floor_db(&self) -> f64 {
        self.floor_db
    }
    pub fn carriers(&self) -> &[DetectedCarrier] {
        &self.cars
    }

    /// Samples until the end of the current search period (where an evaluation can happen).
    pub fn to_period_end(&self) -> usize {
        (self.period_len - self.period_pos) as usize
    }

    fn slices_per_period(&self) -> usize {
        (self.cfg.slices.max(1) as u64)
            .min(self.period_len / self.nfft as u64)
            .max(1) as usize
    }

    /// Feed samples; true when a search was evaluated (only ever at the end of the input when the input
    /// does not run past the period end, see [`Self::to_period_end`]).
    pub fn feed(&mut self, x: &[Complex32]) -> bool {
        let slices = self.slices_per_period();
        let nfft = self.nfft as u64;
        let mut evaluated = false;
        let mut i = 0usize;
        while i < x.len() {
            let in_slice = self.period_pos % self.slice_gap;
            if self.slices_done < slices && in_slice < nfft {
                let take = ((nfft - in_slice) as usize).min(x.len() - i);
                for k in 0..take {
                    let v = x[i + k];
                    let v = if v.re.is_finite() && v.im.is_finite() {
                        v
                    } else {
                        Complex32::default()
                    };
                    self.fbuf[self.fpos + k] = v * self.win[self.fpos + k];
                }
                self.fpos += take;
                i += take;
                self.period_pos += take as u64;
                self.total += take as u64;
                if self.fpos == self.nfft {
                    self.fft.process(&mut self.fbuf);
                    for (a, v) in self.acc.iter_mut().zip(&self.fbuf) {
                        *a += v.norm_sqr();
                    }
                    self.fpos = 0;
                    self.slices_done += 1;
                }
            } else {
                let to_next = if self.slices_done < slices {
                    self.slice_gap - in_slice
                } else {
                    self.period_len - self.period_pos
                };
                let skip = to_next.min((x.len() - i) as u64);
                i += skip as usize;
                self.period_pos += skip;
                self.total += skip;
            }
            if self.period_pos >= self.period_len {
                if self.slices_done == slices {
                    self.evaluate();
                    evaluated = true;
                }
                self.period_pos = 0;
                self.fpos = 0;
                self.slices_done = 0;
            }
        }
        evaluated
    }

    fn evaluate(&mut self) {
        self.searches += 1;
        let nfft = self.nfft;
        let p: Vec<f32> = self
            .acc
            .iter()
            .zip(&self.acc_prev)
            .map(|(a, b)| a + b)
            .collect();
        std::mem::swap(&mut self.acc, &mut self.acc_prev);
        self.acc.fill(0.0);
        // frequency order (j = 0 is -fs/2), smoothed over 3 bins
        let s: Vec<f32> = (0..nfft)
            .map(|j| {
                let k = (j + nfft / 2) % nfft;
                (p[(k + nfft - 1) % nfft] + p[k] + p[(k + 1) % nfft]) / 3.0
            })
            .collect();
        let bin = self.bin;
        let f_of = |j: usize| (j as f64 - (nfft / 2) as f64) * bin;
        let mut ok = vec![false; nfft];
        let mut used = Vec::with_capacity(nfft);
        for j in 0..nfft {
            let f = f_of(j);
            if f.abs() > self.cfg.edge_fraction * self.cfg.rate
                || f.abs() < self.cfg.dc_exclude_hz
                || !s[j].is_finite()
            {
                continue;
            }
            ok[j] = true;
            used.push(s[j]);
        }
        if used.len() < 16 {
            return;
        }
        let mid = used.len() / 2;
        used.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
        let floor_p = used[mid].max(1e-30);
        self.floor_db = 10.0 * f64::from(floor_p).log10();
        let thr = floor_p * 10f32.powf(self.cfg.threshold_db as f32 / 10.0);
        let spec_db: Vec<f32> = s
            .iter()
            .map(|&v| 10.0 * (v.max(1e-30) / floor_p).log10())
            .collect();
        let gap_max = ((1500.0 / bin).round() as usize).max(2);
        let mut regs: Vec<Region> = Vec::new();
        let mut j = 0;
        while j < nfft {
            if !ok[j] || s[j] <= thr {
                j += 1;
                continue;
            }
            let (a, mut b, mut gap, mut k) = (j, j, 0usize, j + 1);
            while k < nfft && ok[k] && (s[k] > thr || gap < gap_max) {
                if s[k] > thr {
                    b = k;
                    gap = 0;
                } else {
                    gap += 1;
                }
                k += 1;
            }
            // neighbouring carriers whose skirts meet: cut at every valley 5 dB below the peaks around it
            let mut cuts = Vec::new();
            {
                let min_sep = ((2500.0 / bin).round() as usize).max(2);
                let db = |q: usize| {
                    let (mut v, mut n) = (0f32, 0f32);
                    for qq in q.saturating_sub(1)..=q + 1 {
                        if qq >= a && qq <= b {
                            v += spec_db[qq];
                            n += 1.0;
                        }
                    }
                    v / n.max(1.0)
                };
                let mut last_peak: Option<usize> = None;
                for q in a + 1..b {
                    if !(db(q) > db(q - 1) && db(q) >= db(q + 1)) {
                        continue;
                    }
                    match last_peak {
                        Some(lp) if q - lp >= min_sep => {
                            let (mut v, mut vmin) = (lp, db(lp));
                            for u in lp + 1..q {
                                if db(u) < vmin {
                                    vmin = db(u);
                                    v = u;
                                }
                            }
                            let lid = db(lp).min(db(q)) - 5.0;
                            let (mut lo, mut hi) = (v, v);
                            while lo > lp && db(lo - 1) <= lid {
                                lo -= 1;
                            }
                            while hi < q && db(hi + 1) <= lid {
                                hi += 1;
                            }
                            if vmin <= lid && (hi - lo + 1) as f64 * bin >= 1000.0 {
                                cuts.push(v);
                                last_peak = Some(q);
                            } else if db(q) > db(lp) {
                                last_peak = Some(q);
                            }
                        }
                        Some(lp) if db(q) <= db(lp) => {}
                        _ => last_peak = Some(q),
                    }
                }
            }
            cuts.push(b + 1);
            let mut seg_a = a;
            for cut in cuts {
                let seg_b = cut - 1;
                let (mut wsum, mut fsum, mut peak) = (0f64, 0f64, 0f64);
                for q in seg_a..=seg_b {
                    let w = (f64::from(s[q]) - f64::from(floor_p)).max(0.0);
                    wsum += w;
                    fsum += w * f_of(q);
                    peak = peak.max(f64::from(s[q]));
                }
                // the width is measured 10 dB under the peak (never below the floor threshold)
                let lvl = f64::from(thr).max(peak * 0.1);
                let (mut wa, mut wb) = (seg_a, seg_b);
                while wa < seg_b && f64::from(s[wa]) <= lvl {
                    wa += 1;
                }
                while wb > wa && f64::from(s[wb]) <= lvl {
                    wb -= 1;
                }
                let width = (wb - wa + 1) as f64 * bin;
                if wsum > 0.0 && width <= self.cfg.max_width_hz && width >= bin {
                    regs.push(Region {
                        freq: fsum / wsum,
                        width,
                        peak: (10.0 * (peak / f64::from(floor_p)).log10()) as f32,
                    });
                }
                seg_a = cut;
            }
            j = b + 1;
        }
        regs.sort_by(|x, y| y.peak.total_cmp(&x.peak));
        let mut hit = vec![false; self.cars.len()];
        let t = self.now();
        for r in &regs {
            let mut m = self.cars.iter().position(|c| {
                let reach = 1500f64.max(r.width.max(c.width_hz) / 2.0);
                (r.freq - c.offset_hz).abs() < reach
            });
            if let Some(mm) = m
                && hit[mm]
                && (r.freq - self.cars[mm].offset_hz).abs() > 2000.0
            {
                m = None; // a second region this far from the centre is a neighbour
            }
            match m {
                Some(mm) => {
                    if hit[mm] {
                        continue;
                    }
                    hit[mm] = true;
                    let c = &mut self.cars[mm];
                    c.offset_hz = 0.5 * c.offset_hz + 0.5 * r.freq;
                    c.width_hz = 0.7 * c.width_hz + 0.3 * r.width;
                    c.snr_db = r.peak;
                    c.last_seen = t;
                    c.seen += 1;
                    if c.seen >= 2 {
                        c.confirmed = true;
                    }
                }
                None => {
                    if self.cars.len() >= 256 {
                        continue;
                    }
                    self.cars.push(DetectedCarrier {
                        id: self.next_id,
                        offset_hz: r.freq,
                        width_hz: r.width,
                        snr_db: r.peak,
                        last_seen: t,
                        seen: 1,
                        confirmed: false,
                    });
                    self.next_id += 1;
                    hit.push(true);
                }
            }
        }
        let hold = self.cfg.hold_sec;
        let mut q = 0;
        self.cars.retain(|c| {
            let h = hit[q];
            q += 1;
            !((!c.confirmed && !h) || (c.confirmed && t - c.last_seen > hold))
        });
        self.cars.sort_by(|x, y| y.snr_db.total_cmp(&x.snr_db));
    }
}
