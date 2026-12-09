// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Carrier finder for "decode the whole span". Port of the C++
//! `dsp/carrierfind.cpp` (the `CarrierFinder`; the C++ `Channelizer` is
//! [`crate::channel::ChannelPath`] here).
//!
//! From the power spectrum of the span, the finder finds the carriers that
//! are on a channel raster (12.5 kHz, 25 kHz, 6.25 kHz or any step). It
//! keeps each carrier while it is on the air and for a hold time after it
//! stops. Nothing here knows a protocol.
//!
//! ```text
//! span samples -> windowed FFT, averaged -> power in each raster cell
//! -> noise floor per cell (a low percentile of the cells near it, kept
//!    near the floor of the span, smoothed over time)
//! -> threshold with hysteresis (on above floor + on_db, stays above
//!    floor + off_db; a known channel gets prior_db off)
//! -> not a carrier: the skirt of a strong neighbour, a line (reject_tones)
//! -> one signal on two adjacent cells is one carrier (merge_split)
//! -> tracked carriers: a carrier that drifts into the next cell keeps its
//!    id; a new one must stay above the threshold for debounce_sec
//! -> at most max_carriers (active and strong first)
//! ```
//!
//! Frequencies are in Hz from the centre of the span. The raster is
//! `grid_origin_hz + k * step_hz`.

use onair_core::Complex32;
use rustfft::{Fft, FftPlanner};
use std::sync::Arc;

/// Settings of the finder (the C++ `CarrierCfg`).
#[derive(Debug, Clone, PartialEq)]
pub struct CarrierCfg {
    /// Channel raster, Hz.
    pub step_hz: f64,
    /// A channel centre is at `grid_origin_hz + k * step_hz`.
    pub grid_origin_hz: f64,
    /// A cell must be this far above the noise floor to be a carrier.
    pub on_db: f64,
    /// It is quiet only below this (hysteresis).
    pub off_db: f64,
    /// A carrier stays tracked this long after it stops.
    pub hold_sec: f64,
    /// It must stay above the threshold this long before it is reported.
    pub debounce_sec: f64,
    /// And reach this SNR at least once in that time.
    pub min_snr_db: f64,
    /// Most carriers at the same time.
    pub max_carriers: usize,
    /// One spectrum estimate covers this much signal.
    pub avg_sec: f64,
    /// A cell this far below a neighbour is the skirt of the neighbour.
    pub skirt_db: f64,
    /// The outer part of the span (filter roll-off) is not searched.
    pub edge_frac: f64,
    /// The noise floor of a cell comes from this many cells on each side (0: one floor).
    pub local_cells: usize,
    /// Time constant of the noise floor.
    pub floor_sec: f64,
    /// One signal on two adjacent cells is one carrier.
    pub merge_split: bool,
    /// A carrier that moved into the next cell keeps its id.
    pub track_drift: bool,
    /// A line without modulation is not a carrier.
    pub reject_tones: bool,
    /// Known channels, Hz from the span centre.
    pub prior_hz: Vec<f64>,
    /// Their threshold is this much lower.
    pub prior_db: f64,
    /// Search only the known channels.
    pub prior_only: bool,
}

impl Default for CarrierCfg {
    fn default() -> Self {
        CarrierCfg {
            step_hz: 12_500.0,
            grid_origin_hz: 0.0,
            on_db: 9.0,
            off_db: 5.0,
            hold_sec: 8.0,
            debounce_sec: 0.3,
            min_snr_db: 0.0,
            max_carriers: 8,
            avg_sec: 0.1,
            skirt_db: 30.0,
            edge_frac: 0.04,
            local_cells: 12,
            floor_sec: 1.0,
            merge_split: true,
            track_drift: true,
            reject_tones: false,
            prior_hz: Vec::new(),
            prior_db: 3.0,
            prior_only: false,
        }
    }
}

/// One tracked carrier.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Carrier {
    /// Stays the same while it is tracked; never used again.
    pub id: u32,
    /// Centre, Hz from the span centre (the measured centroid).
    pub hz: f64,
    /// The raster cell centre.
    pub cell_hz: f64,
    /// Power in the cell, dB full scale.
    pub level_db: f64,
    /// Above the noise floor in the same width.
    pub snr_db: f64,
    /// Occupied width (bins more than 6 dB above the floor).
    pub width_hz: f64,
    /// Above the threshold now.
    pub active: bool,
    /// On a known channel.
    pub prior: bool,
    /// Seconds since it was first reported.
    pub age_sec: f64,
    /// Seconds since it was last active.
    pub idle_sec: f64,
}

#[derive(Debug, Clone)]
struct Track {
    c: Carrier,
    above_sec: f64,
    peak_snr: f64,
    reported: bool,
}

/// The carrier finder (see the module text).
pub struct CarrierFinder {
    cfg: CarrierCfg,
    rate: f64,
    noise_db: f64,
    nfft: usize,
    fill: usize,
    n_avg: usize,
    avg_target: usize,
    win: Vec<f32>,
    acc: Vec<f64>,
    buf: Vec<Complex32>,
    work: Vec<Complex32>,
    fft: Option<Arc<dyn Fft<f32>>>,
    trk: Vec<Track>,
    cars: Vec<Carrier>,
    removed: Vec<u32>,
    floor_db: Vec<f64>,
    floor_kmin: i64,
    excl: Vec<(f64, f64)>,
    next_id: u32,
    cap: usize,
    keep: u32,
    updates: u64,
    noise_init: bool,
}

impl Default for CarrierFinder {
    fn default() -> Self {
        CarrierFinder {
            cfg: CarrierCfg::default(),
            rate: 0.0,
            noise_db: -200.0,
            nfft: 0,
            fill: 0,
            n_avg: 0,
            avg_target: 1,
            win: Vec::new(),
            acc: Vec::new(),
            buf: Vec::new(),
            work: Vec::new(),
            fft: None,
            trk: Vec::new(),
            cars: Vec::new(),
            removed: Vec::new(),
            floor_db: Vec::new(),
            floor_kmin: 0,
            excl: Vec::new(),
            next_id: 1,
            cap: 0,
            keep: 0,
            updates: 0,
            noise_init: false,
        }
    }
}

fn db(p: f64) -> f64 {
    10.0 * p.max(1e-20).log10()
}

fn lin(d: f64) -> f64 {
    10f64.powf(d / 10.0)
}

impl CarrierFinder {
    pub fn new(span_rate: f64, cfg: CarrierCfg) -> CarrierFinder {
        let mut f = CarrierFinder::default();
        f.configure(span_rate, cfg);
        f
    }

    pub fn configure(&mut self, span_rate: f64, cfg: CarrierCfg) {
        self.rate = if span_rate.is_finite() && span_rate > 0.0 {
            span_rate
        } else {
            0.0
        };
        self.cfg = cfg;
        self.cfg.step_hz = if self.cfg.step_hz.is_finite() && self.cfg.step_hz > 1.0 {
            self.cfg.step_hz
        } else {
            12_500.0
        };
        if self.rate <= 0.0 {
            self.nfft = 0;
            self.fft = None;
            self.reset();
            return;
        }
        // about 24 bins across a raster cell
        let want = self.rate / (self.cfg.step_hz / 24.0).max(1.0);
        let mut n = 256;
        while (n as f64) < want && n < 65_536 {
            n <<= 1;
        }
        self.nfft = n;
        self.win = (0..n)
            .map(|i| 0.5 - 0.5 * (std::f64::consts::TAU * (i as f64 + 0.5) / n as f64).cos() as f32)
            .collect();
        self.fft = Some(FftPlanner::new().plan_fft_forward(n));
        self.avg_target = ((self.cfg.avg_sec * self.rate / n as f64).round() as usize).max(2);
        self.reset();
    }

    /// Forget the carriers and the averages.
    pub fn reset(&mut self) {
        self.acc = vec![0.0; self.nfft];
        self.buf = vec![Complex32::default(); self.nfft];
        self.work = vec![Complex32::default(); self.nfft];
        self.fill = 0;
        self.n_avg = 0;
        self.trk.clear();
        self.cars.clear();
        self.removed.clear();
        self.noise_db = -200.0;
        self.noise_init = false;
        self.floor_db.clear();
    }

    pub fn cfg(&self) -> &CarrierCfg {
        &self.cfg
    }

    pub fn rate(&self) -> f64 {
        self.rate
    }

    /// The reported carriers, lowest frequency first.
    pub fn carriers(&self) -> &[Carrier] {
        &self.cars
    }

    /// The ids of carriers removed since the last call.
    pub fn take_removed(&mut self) -> Vec<u32> {
        std::mem::take(&mut self.removed)
    }

    /// Noise floor of the span, dB full scale per cell.
    pub fn noise_db(&self) -> f64 {
        self.noise_db
    }

    /// Spectrum estimates so far.
    pub fn updates(&self) -> u64 {
        self.updates
    }

    /// A lower cap than `max_carriers` (0: `max_carriers`).
    pub fn set_cap(&mut self, n: usize) {
        self.cap = n;
    }

    pub fn cap(&self) -> usize {
        if self.cap > 0 && self.cap < self.cfg.max_carriers {
            self.cap
        } else {
            self.cfg.max_carriers
        }
    }

    /// This carrier is never pushed out by the cap (0: none).
    pub fn set_keep(&mut self, id: u32) {
        self.keep = id;
    }

    pub fn set_priors(&mut self, hz: Vec<f64>, only: bool) {
        self.cfg.prior_hz = hz;
        self.cfg.prior_only = only;
    }

    pub fn set_max_carriers(&mut self, n: usize) {
        self.cfg.max_carriers = n.max(1);
    }

    pub fn set_thresholds(
        &mut self,
        on_db: f64,
        off_db: f64,
        min_snr_db: f64,
        debounce_sec: f64,
        hold_sec: f64,
    ) {
        self.cfg.on_db = on_db;
        self.cfg.off_db = off_db.min(on_db - 0.5);
        self.cfg.min_snr_db = min_snr_db;
        self.cfg.debounce_sec = debounce_sec.max(0.0);
        self.cfg.hold_sec = hold_sec.max(0.0);
    }

    /// Parts of the span with something wide in them (a TV channel), (low,
    /// high) Hz from the centre: not searched, not in the noise floor.
    pub fn set_exclusions(&mut self, zones: Vec<(f64, f64)>) {
        self.excl = zones;
    }

    /// Stop tracking a carrier (no removal report). False if not tracked.
    pub fn forget(&mut self, id: u32) -> bool {
        if let Some(i) = self.trk.iter().position(|t| t.reported && t.c.id == id) {
            self.trk.remove(i);
            self.cars.retain(|c| c.id != id);
            true
        } else {
            false
        }
    }

    /// The radio moved by `delta_hz`: every tracked carrier moves by
    /// `-delta_hz` (same id); the ones that left the span are removed. The
    /// averages and the noise floor start again.
    pub fn shift(&mut self, delta_hz: f64) {
        if self.rate <= 0.0 {
            return;
        }
        let step = self.cfg.step_hz;
        let half = self.rate / 2.0 * (1.0 - self.cfg.edge_frac) - step / 2.0;
        let g = self.cfg.grid_origin_hz;
        let mut i = self.trk.len();
        while i > 0 {
            i -= 1;
            let t = &mut self.trk[i];
            t.c.hz -= delta_hz;
            t.c.cell_hz = g + ((t.c.hz - g) / step).round() * step;
            if t.c.cell_hz.abs() > half {
                if t.reported {
                    self.removed.push(t.c.id);
                }
                self.trk.remove(i);
            }
        }
        // two carriers in one cell: the older one stays
        let mut i = 0;
        while i < self.trk.len() {
            let mut j = self.trk.len();
            while j > i + 1 {
                j -= 1;
                if (self.trk[j].c.cell_hz - self.trk[i].c.cell_hz).abs() < 1.0 {
                    if self.trk[j].reported {
                        self.removed.push(self.trk[j].c.id);
                    }
                    self.trk.remove(j);
                }
            }
            i += 1;
        }
        self.acc.iter_mut().for_each(|v| *v = 0.0);
        self.fill = 0;
        self.n_avg = 0;
        self.floor_db.clear();
        self.noise_init = false;
        self.publish();
    }

    pub fn feed(&mut self, x: &[Complex32]) {
        let Some(fft) = self.fft.clone() else {
            return;
        };
        let n = self.nfft;
        let mut i = 0;
        while i < x.len() {
            let take = (x.len() - i).min(n - self.fill);
            self.buf[self.fill..self.fill + take].copy_from_slice(&x[i..i + take]);
            self.fill += take;
            i += take;
            if self.fill == n {
                for k in 0..n {
                    let v = self.buf[k] * self.win[k];
                    // a NaN or an infinity from the source must not poison the averages
                    self.work[k] = if v.re.is_finite() && v.im.is_finite() {
                        v
                    } else {
                        Complex32::default()
                    };
                }
                fft.process(&mut self.work);
                for (a, w) in self.acc.iter_mut().zip(&self.work) {
                    *a += (w.re * w.re + w.im * w.im) as f64;
                }
                self.fill = 0;
                self.n_avg += 1;
                if self.n_avg >= self.avg_target {
                    self.update();
                    self.acc.iter_mut().for_each(|v| *v = 0.0);
                    self.n_avg = 0;
                }
            }
        }
    }

    fn publish(&mut self) {
        self.cars = self
            .trk
            .iter()
            .filter(|t| t.reported)
            .map(|t| t.c.clone())
            .collect();
        self.cars.sort_by(|a, b| a.hz.total_cmp(&b.hz));
    }

    fn update(&mut self) {
        let nfft = self.nfft as i64;
        let dt = self.nfft as f64 * self.avg_target as f64 / self.rate;
        self.updates += 1;
        let wsum: f64 = self.win.iter().map(|&v| v as f64 * v as f64).sum();
        let norm = 1.0 / (self.n_avg as f64 * wsum * self.nfft as f64);
        let bin_hz = self.rate / self.nfft as f64;
        let step = self.cfg.step_hz;
        let g = self.cfg.grid_origin_hz;
        let acc = &self.acc;
        let bin_pow = |k: i64| acc[(((k % nfft) + nfft) % nfft) as usize] * norm;
        let half = self.rate / 2.0 * (1.0 - self.cfg.edge_frac) - step / 2.0;
        let kmin = ((-half - g) / step).ceil() as i64;
        let kmax = ((half - g) / step).floor() as i64;
        if kmax < kmin {
            return;
        }
        let nc = (kmax - kmin + 1) as usize;
        let mut cell = vec![0.0; nc];
        let mut cen = vec![0.0; nc];
        let mut nbins = vec![1usize; nc];
        for c in 0..nc {
            let f = g + (kmin + c as i64) as f64 * step;
            cen[c] = f;
            let b0 = ((f - step * 0.4) / bin_hz).ceil() as i64;
            let b1 = ((f + step * 0.4) / bin_hz).floor() as i64;
            let mut p = 0.0;
            let mut nb = 0;
            for b in b0..=b1 {
                p += bin_pow(b);
                nb += 1;
            }
            cell[c] = p;
            nbins[c] = nb.max(1);
        }
        // the noise floor: a low percentile of the cells, one for the span and
        // one per cell from the cells near it (kept within -10 / +12 dB of the
        // span's), both smoothed over time
        let mut ex = vec![false; nc];
        for c in 0..nc {
            ex[c] = self
                .excl
                .iter()
                .any(|z| cen[c] >= z.0 - step / 2.0 && cen[c] <= z.1 + step / 2.0);
        }
        let mut srt: Vec<f64> = (0..nc).filter(|&c| !ex[c]).map(|c| cell[c]).collect();
        if srt.is_empty() {
            srt = cell.clone();
        }
        srt.sort_by(f64::total_cmp);
        let g_db = db(srt[srt.len() / 4].max(1e-20) * 1.15);
        let alpha = if self.noise_init {
            (dt / self.cfg.floor_sec.max(1e-3)).min(1.0)
        } else {
            1.0
        };
        let mut raw = vec![g_db; nc];
        let lc = self.cfg.local_cells;
        if lc > 0 && nc > 8 {
            let mut win = Vec::new();
            for c in 0..nc {
                let a = c.saturating_sub(lc);
                let b = (c + lc).min(nc - 1);
                win.clear();
                win.extend((a..=b).filter(|&j| !ex[j]).map(|j| cell[j]));
                if win.is_empty() {
                    continue;
                }
                let q = win.len() / 5;
                win.select_nth_unstable_by(q, f64::total_cmp);
                raw[c] = db(win[q].max(1e-20) * 1.15).clamp(g_db - 10.0, g_db + 12.0);
            }
        }
        if !self.noise_init || self.floor_db.len() != nc || self.floor_kmin != kmin {
            self.floor_db = raw;
            self.floor_kmin = kmin;
        } else {
            for c in 0..nc {
                self.floor_db[c] += alpha * (raw[c] - self.floor_db[c]);
            }
        }
        self.noise_db = if self.noise_init {
            self.noise_db + alpha * (g_db - self.noise_db)
        } else {
            g_db
        };
        self.noise_init = true;
        let floor = &self.floor_db;
        // known channels
        let mut prior = vec![false; nc];
        for &p in &self.cfg.prior_hz {
            let c = ((p - g) / step).round() as i64 - kmin;
            if c >= 0 && (c as usize) < nc && (p - cen[c as usize]).abs() < step / 2.0 {
                prior[c as usize] = true;
            }
        }
        // candidates
        let cell_of = |t: &Track| ((t.c.cell_hz - g) / step).round() as i64 - kmin;
        let in_range = |c: i64| c >= 0 && (c as usize) < nc;
        let mut tracked = vec![false; nc];
        let mut cand = vec![false; nc];
        let mut hi_of: Vec<usize> = (0..nc).collect();
        for t in &self.trk {
            let c = cell_of(t);
            if in_range(c) {
                tracked[c as usize] = true;
            }
        }
        let per_bin = |c: usize| lin(floor[c]) / nbins[c] as f64;
        for c in 0..nc {
            if ex[c] || (self.cfg.prior_only && !prior[c] && !tracked[c]) {
                continue;
            }
            let lvl = db(cell[c]);
            let snr = lvl - floor[c];
            let bonus = if prior[c] { self.cfg.prior_db } else { 0.0 };
            let thr = if tracked[c] {
                self.cfg.off_db
            } else {
                self.cfg.on_db
            };
            if snr < thr - bonus {
                continue;
            }
            let skirt = (-2i64..=2).any(|d| {
                let j = c as i64 + d;
                d != 0
                    && in_range(j)
                    && db(cell[j as usize])
                        > lvl + self.cfg.skirt_db / if d.abs() == 1 { 1.0 } else { 1.6 }
            });
            if skirt {
                continue;
            }
            if self.cfg.reject_tones && !tracked[c] {
                // a new line: the best 3 adjacent bins hold nearly all the
                // power above the floor
                let pb = per_bin(c);
                let b0 = ((cen[c] - step * 0.75) / bin_hz).ceil() as i64;
                let b1 = ((cen[c] + step * 0.75) / bin_hz).floor() as i64;
                let w: Vec<f64> = (b0..=b1).map(|b| (bin_pow(b) - pb).max(0.0)).collect();
                let (mut tot, mut best, mut run) = (0.0, 0.0f64, 0.0);
                for i in 0..w.len() {
                    tot += w[i];
                    run += w[i];
                    if i >= 3 {
                        run -= w[i - 3];
                    }
                    best = best.max(run);
                }
                if tot > 0.0 && best > 0.85 * tot {
                    continue;
                }
            }
            cand[c] = true;
        }
        // one signal over two adjacent cells: no dip at the border
        let mut sig_pow = cell.clone();
        if self.cfg.merge_split {
            let mut c = 0;
            while c + 1 < nc {
                if !cand[c] || !cand[c + 1] || (tracked[c] && tracked[c + 1]) {
                    c += 1;
                    continue;
                }
                let fb = cen[c] + step / 2.0;
                let b0 = ((fb - step * 0.08) / bin_hz).ceil() as i64;
                let b1 = ((fb + step * 0.08) / bin_hz).floor() as i64;
                let mut pb = 0.0;
                let mut nb = 0;
                for b in b0..=b1 {
                    pb += bin_pow(b);
                    nb += 1;
                }
                if nb == 0 {
                    c += 1;
                    continue;
                }
                pb /= nb as f64;
                let ma = cell[c] / nbins[c] as f64;
                let mb = cell[c + 1] / nbins[c + 1] as f64;
                if pb < 0.1 * ma.min(mb) || pb < 4.0 * per_bin(c).min(per_bin(c + 1)) {
                    c += 1;
                    continue;
                }
                let keep_b = if tracked[c + 1] && !tracked[c] {
                    true
                } else if tracked[c] {
                    false
                } else {
                    cell[c + 1] > cell[c]
                };
                let (keep, other) = if keep_b { (c + 1, c) } else { (c, c + 1) };
                cand[other] = false;
                sig_pow[keep] = cell[c] + cell[c + 1];
                hi_of[keep] = other;
                c += 2;
            }
        }
        // a tracked carrier whose cell went quiet while the next cell (the
        // side it drifted to) has a new signal: it moved
        if self.cfg.track_drift {
            for t in &mut self.trk {
                let c = cell_of(t);
                if !in_range(c) || cand[c as usize] {
                    continue;
                }
                let d = if t.c.hz > t.c.cell_hz { 1 } else { -1 };
                let j = c + d;
                if !in_range(j) || !cand[j as usize] || tracked[j as usize] {
                    continue;
                }
                if (t.c.hz - t.c.cell_hz).abs() < 0.15 * step {
                    continue;
                }
                t.c.cell_hz = cen[j as usize];
                tracked[c as usize] = false;
                tracked[j as usize] = true;
            }
        }
        for c in 0..nc {
            if cand[c] && !tracked[c] {
                self.trk.push(Track {
                    c: Carrier {
                        cell_hz: cen[c],
                        hz: cen[c],
                        level_db: -200.0,
                        ..Carrier::default()
                    },
                    above_sec: 0.0,
                    peak_snr: -100.0,
                    reported: false,
                });
                tracked[c] = true;
            }
        }
        for t in &mut self.trk {
            t.c.active = false;
            let c = cell_of(t);
            if !in_range(c) {
                continue;
            }
            let c = c as usize;
            t.c.prior = prior[c];
            if !cand[c] {
                continue;
            }
            t.c.active = true;
            t.c.level_db = db(sig_pow[c]);
            t.c.snr_db = t.c.level_db - floor[c] - if hi_of[c] != c { 3.0 } else { 0.0 };
            t.peak_snr = t.peak_snr.max(t.c.snr_db);
            // the centroid of the power above the floor in the cell (both
            // cells of a merged signal), and the occupied width
            let lo = c.min(hi_of[c]);
            let hi = c.max(hi_of[c]);
            let pb = per_bin(c);
            let (mut sw, mut sf) = (0.0, 0.0);
            let (mut first, mut last) = (i64::MAX, i64::MIN);
            let b0 = ((cen[lo] - step / 2.0) / bin_hz).ceil() as i64;
            let b1 = ((cen[hi] + step / 2.0) / bin_hz).floor() as i64;
            for b in b0..=b1 {
                let p = bin_pow(b);
                let w = (p - 2.0 * pb).max(0.0);
                sw += w;
                sf += w * b as f64 * bin_hz;
                if p > 4.0 * pb {
                    first = first.min(b);
                    last = last.max(b);
                }
            }
            if sw > 0.0 {
                let lim = if lo == hi { step * 0.45 } else { step * 0.5 };
                let cf = (sf / sw).clamp(cen[lo] - lim, cen[hi] + lim);
                t.c.hz = if t.reported {
                    0.6 * t.c.hz + 0.4 * cf
                } else {
                    cf
                };
            }
            if last >= first {
                let w = (last - first + 1) as f64 * bin_hz;
                t.c.width_hz = if t.c.width_hz > 0.0 {
                    0.7 * t.c.width_hz + 0.3 * w
                } else {
                    w
                };
            }
        }
        for t in &mut self.trk {
            if t.c.active {
                t.above_sec += dt;
                t.c.idle_sec = 0.0;
            } else {
                t.c.idle_sec += dt;
                if !t.reported {
                    t.above_sec = 0.0;
                    t.peak_snr = -100.0;
                }
            }
            if !t.reported
                && t.above_sec >= self.cfg.debounce_sec
                && t.peak_snr >= self.cfg.min_snr_db
            {
                t.reported = true;
                t.c.id = self.next_id;
                self.next_id += 1;
            }
            if t.reported {
                t.c.age_sec += dt;
            }
        }
        // drop: never confirmed and quiet, or confirmed and past the hold time
        let hold = self.cfg.hold_sec;
        let removed = &mut self.removed;
        self.trk.retain(|t| {
            if !t.reported && !t.c.active {
                false
            } else if t.reported && t.c.idle_sec > hold {
                removed.push(t.c.id);
                false
            } else {
                true
            }
        });
        // the cap: active and strong first; an old one counts 6 dB stronger
        // (a newcomer must beat it clearly); the kept one always stays
        let cap = self.cap().max(1);
        let mut idx: Vec<usize> = (0..self.trk.len())
            .filter(|&i| self.trk[i].reported)
            .collect();
        if idx.len() > cap {
            let keep = self.keep;
            let score = |t: &Track| {
                (if keep != 0 && t.c.id == keep {
                    1e6
                } else {
                    0.0
                }) + if t.c.active { 1000.0 } else { 0.0 }
                    + t.c.level_db
                    + if t.c.age_sec > 1.0 { 6.0 } else { 0.0 }
                    - t.c.idle_sec.min(100.0) * 0.1
            };
            idx.sort_by(|&a, &b| score(&self.trk[b]).total_cmp(&score(&self.trk[a])));
            let mut drop = vec![false; self.trk.len()];
            for &k in &idx[cap..] {
                drop[k] = true;
            }
            let mut k = 0;
            let removed = &mut self.removed;
            self.trk.retain(|t| {
                let d = drop[k];
                k += 1;
                if d {
                    removed.push(t.c.id);
                }
                !d
            });
        }
        self.publish();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn noise(n: usize, amp: f32, seed: u64) -> Vec<Complex32> {
        let mut s = seed | 1;
        let mut r = || {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            (s >> 40) as f32 / (1u64 << 24) as f32 - 0.5
        };
        (0..n).map(|_| Complex32::new(r(), r()) * amp).collect()
    }

    /// FM-like carriers: a tone of `dev` Hz deviation at `f0`.
    fn add_fm(x: &mut [Complex32], fs: f64, f0: f64, amp: f32, start: usize, end: usize) {
        let mut ph = 0.0f64;
        for (i, v) in x.iter_mut().enumerate().take(end).skip(start) {
            let m = (std::f64::consts::TAU * 1000.0 * i as f64 / fs).sin() * 2500.0;
            ph += std::f64::consts::TAU * (f0 + m) / fs;
            *v += Complex32::new(ph.cos() as f32, ph.sin() as f32) * amp;
        }
    }

    #[test]
    fn finds_carriers_on_the_raster() {
        let fs = 250e3;
        let n = (fs * 2.0) as usize;
        let mut x = noise(n, 0.01, 1);
        add_fm(&mut x, fs, 25e3, 0.2, 0, n);
        add_fm(&mut x, fs, -50e3, 0.1, 0, n);
        add_fm(&mut x, fs, 75e3 + 1200.0, 0.1, 0, n); // off the raster by 1.2 kHz
        let mut f = CarrierFinder::new(fs, CarrierCfg::default());
        for b in x.chunks(10_000) {
            f.feed(b);
        }
        let c = f.carriers();
        assert_eq!(c.len(), 3, "{c:?}");
        assert!((c[0].cell_hz + 50e3).abs() < 1.0);
        assert!((c[1].cell_hz - 25e3).abs() < 1.0);
        assert!((c[2].cell_hz - 75e3).abs() < 1.0);
        assert!((c[2].hz - 76.2e3).abs() < 1500.0, "{}", c[2].hz);
        assert!(
            c.iter()
                .all(|k| k.active && k.snr_db > 15.0 && k.width_hz > 3e3)
        );
        // ids are 1..3 and stay
        let ids: Vec<u32> = c.iter().map(|k| k.id).collect();
        for b in x.chunks(10_000).take(20) {
            f.feed(b);
        }
        let ids2: Vec<u32> = f.carriers().iter().map(|k| k.id).collect();
        assert_eq!(ids, ids2);
        assert!(f.noise_db() < -20.0);
    }

    #[test]
    fn hold_debounce_and_cap() {
        let fs = 200e3;
        let n = (fs * 1.0) as usize;
        let cfg = CarrierCfg {
            hold_sec: 0.5,
            max_carriers: 1,
            ..CarrierCfg::default()
        };
        let mut f = CarrierFinder::new(fs, cfg);
        // a short burst (0.1 s) is not reported
        let mut x = noise(n, 0.01, 2);
        add_fm(&mut x, fs, 25e3, 0.2, 0, n / 10);
        f.feed(&x);
        assert!(f.carriers().is_empty());
        // a long one is; a weaker second one is cut by the cap
        let mut x = noise(n, 0.01, 3);
        add_fm(&mut x, fs, 25e3, 0.2, 0, n);
        add_fm(&mut x, fs, -25e3, 0.05, 0, n);
        f.feed(&x);
        assert_eq!(f.carriers().len(), 1);
        assert!((f.carriers()[0].cell_hz - 25e3).abs() < 1.0);
        let id = f.carriers()[0].id;
        // it stops: held for 0.5 s, then removed
        let x = noise(n, 0.01, 4);
        f.feed(&x[..n / 5]);
        assert_eq!(f.carriers().len(), 1);
        assert!(!f.carriers()[0].active);
        f.feed(&x[n / 5..]);
        assert!(f.carriers().is_empty());
        assert!(f.take_removed().contains(&id));
        assert!(f.take_removed().is_empty());
    }

    #[test]
    fn shift_keeps_ids_and_drops_what_left() {
        let fs = 250e3;
        let n = (fs * 1.0) as usize;
        let mut x = noise(n, 0.01, 5);
        add_fm(&mut x, fs, 25e3, 0.2, 0, n);
        add_fm(&mut x, fs, 100e3, 0.2, 0, n);
        let mut f = CarrierFinder::new(fs, CarrierCfg::default());
        f.feed(&x);
        assert_eq!(f.carriers().len(), 2);
        let id = f.carriers()[0].id;
        // the radio moves 50 kHz down: 100 kHz goes to 150 kHz (out of the span)
        f.shift(-50e3);
        assert_eq!(f.carriers().len(), 1);
        assert_eq!(f.carriers()[0].id, id);
        assert!((f.carriers()[0].cell_hz - 75e3).abs() < 1.0);
        assert_eq!(f.take_removed().len(), 1);
    }

    #[test]
    fn tones_and_bad_input() {
        let fs = 250e3;
        let n = (fs * 1.0) as usize;
        let mut x = noise(n, 0.01, 6);
        for (i, v) in x.iter_mut().enumerate() {
            let p = std::f64::consts::TAU * 50e3 * i as f64 / fs;
            *v += Complex32::new(p.cos() as f32, p.sin() as f32) * 0.2;
        }
        let mut f = CarrierFinder::new(
            fs,
            CarrierCfg {
                reject_tones: true,
                ..CarrierCfg::default()
            },
        );
        f.feed(&x);
        assert!(f.carriers().is_empty(), "{:?}", f.carriers());
        x[100] = Complex32::new(f32::NAN, f32::INFINITY);
        let mut f = CarrierFinder::new(fs, CarrierCfg::default());
        f.feed(&x);
        assert_eq!(f.carriers().len(), 1);
        let mut z = CarrierFinder::new(f64::NAN, CarrierCfg::default());
        z.feed(&x);
        assert!(z.carriers().is_empty());
    }
}
