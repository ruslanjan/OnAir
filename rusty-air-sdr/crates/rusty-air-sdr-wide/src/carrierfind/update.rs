// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl CarrierFinder {
    pub(super) fn update(&mut self) {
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
