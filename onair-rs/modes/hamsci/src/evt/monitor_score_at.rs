// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl EvtMonitor {
    pub(super) fn score_at(&self, r_start: u64, len: usize, kd: i64) -> f64 {
        let nn = self.n as i64;
        let mut s = 0.0;
        for j in 0..len as u64 {
            let row = &self.pring[(r_start + j - self.ring_base) as usize];
            for d in -1..=1 {
                s += f64::from(row[(kd + d).rem_euclid(nn) as usize]);
            }
        }
        s / (3.0 * len as f64)
    }

    pub(super) fn overlaps_tx(&self, a: u64, len: usize) -> bool {
        let b = a + len as u64;
        self.pulses.iter().any(|q| q.r0 <= b && q.r1 + 1 >= a) || (self.tx_on && self.tx_start <= b)
    }

    pub(super) fn eme_search(&mut self, pi: usize) {
        let fs = self.fs;
        let n = self.n;
        let hop_sec = self.hop as f64 / fs;
        let (r0, r1, k0, tx_p) = {
            let p = &self.pulses[pi];
            (p.r0, p.r1, p.k0, p.tx_p)
        };
        let len = 2usize.max((r1 - r0 + 1) as usize).saturating_sub(2).max(2);
        let half = (500.0 / (fs / n as f64)) as i64;
        let row_of = |tau: f64| r0 + (tau / hop_sec).round() as u64;
        let ok_range = |s: &Self, tau: f64| {
            let a = row_of(tau);
            a >= s.ring_base && a + (len as u64) < s.ring_base + s.pring.len() as u64
        };
        let c0 = 3.15 + len as f64 * hop_sec;
        if !ok_range(self, 2.3) || !ok_range(self, c0 + 0.6) {
            return;
        }
        let mut ctrl = Vec::new();
        let mut tau = c0;
        while tau <= c0 + 0.6 {
            if ok_range(self, tau) {
                let a = row_of(tau);
                if !self.overlaps_tx(a, len) {
                    let mut kd = -half;
                    while kd <= half {
                        ctrl.push(self.score_at(a, len, k0 + kd));
                        kd += 3;
                    }
                }
            }
            tau += hop_sec;
        }
        if ctrl.len() < 20 {
            return;
        }
        let mean = ctrl.iter().sum::<f64>() / ctrl.len() as f64;
        let sd =
            (ctrl.iter().map(|c| (c - mean) * (c - mean)).sum::<f64>() / ctrl.len() as f64).sqrt();
        let (mut best, mut best_tau, mut best_kd) = (0.0, 0.0, 0i64);
        let mut tau = 2.3;
        while tau <= 2.85 {
            if ok_range(self, tau) {
                let a = row_of(tau);
                if !self.overlaps_tx(a, len) {
                    for kd in -half..=half {
                        let sc = self.score_at(a, len, k0 + kd);
                        if sc > best {
                            best = sc;
                            best_tau = tau;
                            best_kd = kd;
                        }
                    }
                }
            }
            tau += hop_sec;
        }
        let z = (best - mean) / sd.max(1e-30);
        if z < self.thr(6.0) {
            return;
        }
        let mut tau = best_tau;
        {
            let s_at = |t: f64| {
                if ok_range(self, t) {
                    self.score_at(row_of(t), len, k0 + best_kd)
                } else {
                    best
                }
            };
            let s0 = s_at(best_tau - hop_sec);
            let s2 = s_at(best_tau + hop_sec);
            let dd = s0 - 2.0 * best + s2;
            if dd < 0.0 {
                tau += (0.5 * (s0 - s2) / dd).clamp(-0.5, 0.5) * hop_sec;
            }
        }
        let a = row_of(best_tau);
        let (mut lo, mut hi) = (best_kd, best_kd);
        while lo > -half && self.score_at(a, len, k0 + lo - 1) - mean > 0.5 * (best - mean) {
            lo -= 1;
        }
        while hi < half && self.score_at(a, len, k0 + hi + 1) - mean > 0.5 * (best - mean) {
            hi += 1;
        }
        let bin = fs / n as f64;
        let freq = best_kd as f64 * bin;
        let width = (hi - lo + 1) as f64 * bin;
        let ev = EvtEvent {
            time_sec: r0 as f64 * hop_sec,
            dur_sec: len as f64 * hop_sec,
            kind: "echo".into(),
            freq_hz: freq,
            peak_db: db10(best / mean.max(1e-30)),
            aux1: tau,
            aux2: width,
            note: format!(
                "delay {tau:.3} s, Doppler {freq:+.1} Hz, {:.1} dB below your carrier, {z:.1} sigma over the control delays, width at half height {width:.0} Hz",
                db10(tx_p / best.max(1e-30))
            ),
        };
        self.trend_max = self.trend_max.max(ev.peak_db);
        self.trend_sum += tau;
        self.trend_n += 1;
        self.emit(ev);
    }

    // ------------------------------------------------------------------------------------- Jove / CALLISTO
    // A fast spectrogram of the whole capture, a per-bin background (20 s memory, quiet rows only) with its own
    // spread; a burst is a run of rows with many bins above it (half the band for Jove, two bins for CALLISTO).
    pub(super) fn burst_row(&mut self) {
        let n = self.n;
        let t = self.row_end - self.st.row_sec;
        let fr = self.fr.max(1) as f64;
        let d: Vec<f64> = self.row_pow.iter().map(|&v| db10(v / fr)).collect();
        let tot: f64 = self.row_pow.iter().map(|&v| v / fr).sum();
        let lvl = db10(tot / n as f64);
        self.st.level_db = lvl as f32;
        self.minute_level_sum += lvl;
        self.minute_level_n += 1;
        if self.bg.len() != n {
            self.bg = d.clone();
            self.var = vec![0.04; n];
            self.bg_rows = 1;
        }
        let a_bg = (1.0 / (self.bg_rows + 1) as f64).max(self.st.row_sec / 20.0);
        let thr_bin = self.thr(1.0);
        let mut row = vec![0f32; n];
        let (mut cnt, mut sum_e, mut cw, mut cs) = (0usize, 0.0, 0.0, 0.0);
        for k in 0..n {
            let e = d[k] - self.bg[k];
            let x = self.bg_rows >= 20 && e > thr_bin.max(5.0 * self.var[k].sqrt());
            row[k] = e.clamp(-5.0, 30.0) as f32;
            if x {
                cnt += 1;
                sum_e += e;
                cw += e * k as f64;
                cs += e;
            }
        }
        self.push_row(row);
        let active = if self.kind == EvtKind::Jove {
            cnt >= n / 2
        } else {
            cnt >= 2
        };
        if !active && !self.ev_on {
            for k in 0..n {
                let e = d[k] - self.bg[k];
                self.bg[k] += a_bg * e;
                self.var[k] += a_bg * (e * e - self.var[k]);
                self.var[k] = self.var[k].max(0.0025);
            }
            self.bg_rows += 1;
        }
        if active {
            if !self.ev_on {
                self.ev_on = true;
                self.ev_start = t;
                self.ev_peak = 0.0;
                self.ev_bw = 0.0;
                self.ev_t.clear();
                self.ev_c.clear();
            }
            self.ev_inactive = 0;
            self.ev_peak = self.ev_peak.max(sum_e / cnt as f64);
            self.ev_bw = self.ev_bw.max(cnt as f64 * self.st.bin_hz);
            if self.ev_t.len() < 100_000 {
                self.ev_t.push(t);
                self.ev_c
                    .push(self.st.f0_hz + (cw / cs.max(1e-9) + 0.5) * self.st.bin_hz);
            }
        } else if self.ev_on {
            self.ev_inactive += 1;
            if self.ev_inactive >= 2 {
                self.ev_on = false;
                self.finish_burst();
            }
        }
        self.st.info.clear();
        self.st.info.push(format!(
            "{n} bins of {:.1} kHz, rows of {:.2} s",
            self.st.bin_hz / 1e3,
            self.st.row_sec
        ));
    }

    pub(super) fn finish_burst(&mut self) {
        let dur = self
            .st
            .row_sec
            .max(match (self.ev_t.first(), self.ev_t.last()) {
                (Some(a), Some(b)) => b - a + self.st.row_sec,
                _ => 0.0,
            });
        let mut slope = 0.0;
        let m = self.ev_t.len();
        if m >= 4 {
            let mt = self.ev_t.iter().sum::<f64>() / m as f64;
            let mc = self.ev_c.iter().sum::<f64>() / m as f64;
            let sxx: f64 = self.ev_t.iter().map(|t| (t - mt) * (t - mt)).sum();
            let sxy: f64 = self
                .ev_t
                .iter()
                .zip(&self.ev_c)
                .map(|(t, c)| (t - mt) * (c - mc))
                .sum();
            if sxx > 0.0 {
                slope = sxy / sxx;
            }
        }
        let drift = m >= 4 && slope.abs() * dur >= 2.0 * self.st.bin_hz;
        let (kind, note) = if self.kind == EvtKind::Jove {
            (
                "burst",
                format!(
                    "{}, {:.1} MHz of the band, {dur:.2} s",
                    if dur < 1.0 {
                        "short (under 1 s)"
                    } else {
                        "long (1 s or more)"
                    },
                    self.ev_bw / 1e6
                ),
            )
        } else if drift {
            (
                "drifting burst",
                format!(
                    "drift {:+.2} MHz/s, {:.1} MHz wide",
                    slope / 1e6,
                    self.ev_bw / 1e6
                ),
            )
        } else {
            (
                "burst",
                format!("no resolved drift, {:.2} MHz wide", self.ev_bw / 1e6),
            )
        };
        let ev = EvtEvent {
            time_sec: self.ev_start,
            dur_sec: dur,
            kind: kind.into(),
            freq_hz: self.ev_c.first().copied().unwrap_or(0.0),
            peak_db: self.ev_peak,
            aux1: slope,
            aux2: self.ev_bw,
            note,
        };
        self.emit(ev);
        self.trend_cnt1 += 1;
    }

    // ------------------------------------------------------------------------------------- beacons
    // Every row the spectrum is searched with sliding windows of 5 .. 155 bins for the most significant excess over
    // the median noise; an opening needs four significant rows in a row and ends after ten seconds without.
    pub(super) fn aurora_row(&mut self) {
        let n = self.n;
        let fs = self.fs;
        let bh = fs / n as f64;
        let t = self.row_end - n as f64 / fs;
        let mut q = vec![0f64; n];
        for k in 0..n {
            q[(k + n / 2) % n] = self.p[k];
        }
        let nm = (median(&q) / 0.693).max(1e-30);
        self.st.level_db = db10(nm) as f32;
        let mut pre = vec![0f64; n + 1];
        for k in 0..n {
            pre[k + 1] = pre[k] + q[k];
        }
        const W: [usize; 5] = [5, 13, 31, 77, 155];
        let best_of = |w: usize| -> (f64, f64, f64) {
            let (mut zb, mut cb, mut eb) = (-1e9, 0.0, 0.0);
            let mut c = 0;
            while c + w <= n {
                let s = pre[c + w] - pre[c];
                let z = (s - w as f64 * nm) / (nm * (w as f64).sqrt());
                if z > zb {
                    zb = z;
                    cb = c as f64 + w as f64 / 2.0;
                    eb = s - w as f64 * nm;
                }
                c += (w / 4).max(1);
            }
            (zb, cb, eb)
        };
        let per: Vec<(f64, f64, f64)> = W.iter().map(|&w| best_of(w)).collect();
        let mut bi = 0;
        for i in 1..W.len() {
            if per[i].0 > per[bi].0 {
                bi = i;
            }
        }
        let best_z = per[bi].0;
        let (mut best_w, mut best_c, mut best_ex) = (W[bi], per[bi].1, per[bi].2);
        if let Some(i) = (0..W.len()).find(|&i| per[i].0 >= 0.85 * best_z && per[i].0 > 0.0) {
            best_w = W[i];
            best_c = per[i].1;
            best_ex = per[i].2;
        }
        let snr = if best_ex > 0.0 {
            db10(best_ex / nm)
        } else {
            -10.0
        };
        let thr = self.thr(12.0);
        let mut width = best_w as f64 * bh;
        {
            let lo = (best_c as i64 - 100).max(0) as usize;
            let hi = ((best_c as i64 + 100).min(n as i64 - 1)).max(0) as usize;
            let (mut sw, mut sx, mut sxx) = (0.0, 0.0, 0.0);
            for k in lo..=hi {
                let wv = (q[k] - 4.0 * nm).max(0.0);
                sw += wv;
                sx += wv * k as f64;
                sxx += wv * (k * k) as f64;
            }
            if sw > 0.0 {
                let mu = sx / sw;
                let var = (sxx / sw - mu * mu).max(0.0);
                width = width.max(2.355 * var.sqrt() * bh);
            }
        }
        let dop = (best_c - n as f64 / 2.0) * bh;
        let mut row = Vec::with_capacity(n / 4);
        for k in (0..n.saturating_sub(3)).step_by(4) {
            let m = q[k].max(q[k + 1]).max(q[k + 2]).max(q[k + 3]);
            row.push(db10(m / nm).clamp(-5.0, 40.0) as f32);
        }
        self.push_row(row);
        let heard = best_z >= thr;
        self.trend_max = self.trend_max.max(if heard { snr } else { 0.0 });
        if heard {
            self.trend_sum += width;
            self.trend_n += 1;
            self.a_hits += 1;
            self.a_miss = 0;
            if self.a_snr.len() < 100_000 {
                self.a_snr.push(snr);
                self.a_width.push(width);
                self.a_dop.push(dop);
            }
            if !self.a_on && self.a_hits >= 4 {
                self.a_on = true;
                self.a_start = t - 3.0 * self.st.row_sec;
                self.a_peak = snr;
            }
            self.a_peak = self.a_peak.max(snr);
        } else {
            self.a_hits = 0;
            if self.a_on {
                self.a_miss += 1;
                if self.a_miss as f64 * self.st.row_sec >= 10.0 {
                    self.a_on = false;
                    let t_end = t - self.a_miss as f64 * self.st.row_sec;
                    self.finish_opening(t_end);
                }
            } else {
                self.a_snr.clear();
                self.a_width.clear();
                self.a_dop.clear();
            }
        }
        self.st.info.clear();
        self.st.info.push(format!(
            "noise {:.1} dB, now: {}, best width {width:.0} Hz, z {best_z:.1}, S/N {snr:.1} dB",
            db10(nm),
            if self.a_on { "open" } else { "closed" }
        ));
    }

    pub(super) fn finish_opening(&mut self, t_end: f64) {
        if self.a_snr.len() < 4 {
            self.a_snr.clear();
            self.a_width.clear();
            self.a_dop.clear();
            return;
        }
        let med_w = median(&self.a_width);
        let med_d = median(&self.a_dop);
        let (a, b) = (1, self.a_snr.len() - 1);
        let m = self.a_snr[a..b].iter().sum::<f64>() / (b - a) as f64;
        let flutter = (self.a_snr[a..b]
            .iter()
            .map(|v| (v - m) * (v - m))
            .sum::<f64>()
            / (b - a) as f64)
            .sqrt();
        let cls = if med_w >= 40.0 {
            "Doppler-spread (aurora-like)"
        } else if flutter >= 3.0 {
            "fluttering carrier (TEP / scatter-like)"
        } else {
            "steady carrier (sporadic-E-like)"
        };
        let ev = EvtEvent {
            time_sec: self.a_start,
            dur_sec: t_end - self.a_start,
            kind: "opening".into(),
            freq_hz: med_d,
            peak_db: self.a_peak,
            aux1: med_w,
            aux2: flutter,
            note: format!(
                "{cls}: width {med_w:.0} Hz, shift {med_d:+.0} Hz, flutter {flutter:.1} dB"
            ),
        };
        self.emit(ev);
        self.a_snr.clear();
        self.a_width.clear();
        self.a_dop.clear();
    }
}
