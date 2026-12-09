// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Processor {
    /// fs: sample rate; centre: the radio's frequency; origin: the time of the first sample.
    pub fn new(fs: f64, centre: f64, origin: f64) -> Processor {
        let fs = if fs.is_finite() && fs > 1000.0 {
            fs
        } else {
            1e6
        };
        let mut n = 256usize;
        while n < 65536 && (n * 2) as f64 <= fs * 3.2e-3 * 1.414 {
            n *= 2;
        }
        let hann = |n: usize| -> Vec<f32> {
            (0..n)
                .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos()) as f32)
                .collect()
        };
        let frame_dur = n as f64 / fs;
        let mut min_span = [0.0; 5];
        let mut min_hits = [0; 5];
        for i in 0..5 {
            let mut dwell: f64 = 0.0;
            for j in 0..5 {
                if j != i {
                    dwell = dwell.max(5.0 * KEY / (1.0 - RATES[j] / RATES[i]).abs());
                }
            }
            min_span[i] = (2.6 * dwell).max(0.1);
            min_hits[i] = ((0.5 * min_span[i] / frame_dur) as i32).max(12);
        }
        Processor {
            fs,
            fc: if centre.is_finite() { centre } else { 0.0 },
            origin: if origin.is_finite() { origin } else { 0.0 },
            locked: true,
            selected: None,
            g: 0,
            n,
            fft: Fft32::new(n),
            fft_m: Fft32::new(M),
            win: hann(n),
            win_m: hann(M),
            buf: Vec::with_capacity(n),
            tmp: vec![Complex32::default(); n],
            tmp_m: vec![Complex32::default(); M],
            pw: vec![0.0; n],
            scratch: Vec::new(),
            frame_dur,
            acc: Default::default(),
            min_span,
            min_hits,
            sweeps: Vec::new(),
            sounders: Vec::new(),
            timeline: Vec::new(),
            covered: vec![false; COLS],
            frames: 0,
            hits: 0,
            p_acc: 0.0,
            p_n: 0,
            power_db: -200.0,
            retuned: false,
        }
    }

    pub fn set_centre(&mut self, hz: f64) {
        if hz.is_finite() && hz != self.fc {
            self.fc = hz;
            self.retuned = true;
        }
    }
    pub fn centre(&self) -> f64 {
        self.fc
    }
    pub fn rate(&self) -> f64 {
        self.fs
    }
    pub fn now(&self) -> f64 {
        self.origin + self.g as f64 / self.fs
    }
    pub fn detector_fft(&self) -> usize {
        self.n
    }
    pub fn frames(&self) -> u64 {
        self.frames
    }
    pub fn hits(&self) -> u64 {
        self.hits
    }
    pub fn power_db(&self) -> f64 {
        self.power_db
    }
    pub fn span(&self) -> (f64, f64) {
        (
            (self.fc - EDGE * self.fs).max(0.0),
            (self.fc + EDGE * self.fs).min(BAND_HZ),
        )
    }
    pub fn covered(&self) -> &[bool] {
        &self.covered
    }
    pub fn timeline(&self) -> &[Event] {
        &self.timeline
    }
    pub fn active_sweeps(&self) -> usize {
        self.sweeps.iter().filter(|s| s.confirmed).count()
    }
    pub fn clear(&mut self) {
        for a in self.acc.iter_mut() {
            a.clear();
        }
        self.sweeps.clear();
        self.sounders.clear();
        self.timeline.clear();
        self.covered = vec![false; COLS];
    }

    /// The sounders heard, with `active` set.
    pub fn sounders(&self) -> Vec<Sounder> {
        self.sounders
            .iter()
            .enumerate()
            .map(|(k, s)| {
                let mut i = s.info.clone();
                if i.f_hi_hz < i.f_lo_hz {
                    i.f_lo_hz = 0.0;
                    i.f_hi_hz = 0.0;
                }
                i.active = self
                    .sweeps
                    .iter()
                    .any(|w| w.sounder == Some(k) && w.confirmed);
                i
            })
            .collect()
    }

    /// The index of the sounder whose ionogram is shown: the selected one, else the latest heard.
    pub fn shown(&self) -> Option<usize> {
        if let Some(s) = self.selected
            && s < self.sounders.len()
        {
            return Some(s);
        }
        let mut best = None;
        let mut bt = f64::NEG_INFINITY;
        for (k, s) in self.sounders.iter().enumerate() {
            if s.info.last_seen > bt {
                bt = s.info.last_seen;
                best = Some(k);
            }
        }
        best
    }

    pub fn ionogram(&self, k: usize) -> Option<Ionogram> {
        let so = self.sounders.get(k)?;
        let mut db = vec![f32::NAN; ROWS * COLS];
        let mut swept = vec![false; COLS];
        let mut v = vec![0.0; ROWS];
        for c in 0..COLS {
            let n = so.cnt[c];
            if n == 0 {
                continue;
            }
            swept[c] = true;
            for j in 0..ROWS {
                v[j] = so.ion[j * COLS + c] / n as f64;
            }
            let med = crate::util::median(&v, 0.0).max(1e-30);
            for j in 0..ROWS {
                db[j * COLS + c] = (10.0 * (v[j].max(1e-30) / med).log10()) as f32;
            }
        }
        Some(Ionogram { db, swept })
    }

    pub(super) fn t_abs(&self, rel: f64) -> f64 {
        self.origin + rel
    }

    pub(super) fn mark_coverage(&mut self) {
        let (lo, hi) = self.span();
        for c in 0..COLS {
            let f = (c as f64 + 0.5) * COL_HZ;
            if f >= lo && f <= hi {
                self.covered[c] = true;
            }
        }
    }

    pub(super) fn sounder_sweep(&mut self, si: usize, t0abs: f64, snr_db: f64) {
        let now = self.t_abs(self.g as f64 / self.fs);
        let locked = self.locked;
        let s = &mut self.sounders[si].info;
        let d = t0abs - s.last_t0;
        if s.sweeps == 0 || d.abs() >= 0.5 {
            if s.sweeps > 0 && s.period_s <= 0.0 && d >= 2.0 {
                s.period_s = if locked { d.round() } else { d };
            }
            s.sweeps += 1;
            s.last_t0 = t0abs;
        }
        if s.period_s > 0.0 {
            s.offset_s = t0abs.rem_euclid(s.period_s);
        }
        s.snr_db = snr_db;
        s.last_seen = now;
    }

    pub(super) fn match_sounder(&mut self, ri: usize, t0abs: f64) -> usize {
        for (k, s) in self.sounders.iter().enumerate() {
            if s.rate_idx != ri {
                continue;
            }
            let d = t0abs - s.info.last_t0;
            if d.abs() < 0.5 {
                return k;
            }
            if s.info.period_s > 0.0 {
                let m = (d / s.info.period_s).round();
                if m >= 1.0 && (d - m * s.info.period_s).abs() < 0.5 {
                    return k;
                }
            }
        }
        for (k, s) in self.sounders.iter().enumerate() {
            if s.rate_idx == ri && s.info.period_s <= 0.0 && t0abs - s.info.last_t0 >= 2.0 {
                return k;
            }
        }
        if self.sounders.len() >= 64 {
            // bounded: the oldest heard gives way
            let mut old = 0;
            for k in 1..self.sounders.len() {
                if self.sounders[k].info.last_seen < self.sounders[old].info.last_seen {
                    old = k;
                }
            }
            self.sounders.remove(old);
            for s in self.sweeps.iter_mut() {
                s.sounder = match s.sounder {
                    Some(x) if x == old => None,
                    Some(x) if x > old => Some(x - 1),
                    o => o,
                };
            }
        }
        let id = self.sounders.last().map(|s| s.info.id + 1).unwrap_or(1);
        self.sounders.push(SounderAcc {
            info: Sounder {
                id,
                rate_hz: RATES[ri],
                f_lo_hz: f64::INFINITY,
                f_hi_hz: f64::NEG_INFINITY,
                ..Default::default()
            },
            rate_idx: ri,
            ion: vec![0.0; ROWS * COLS],
            cnt: vec![0; COLS],
            armed_for: f64::NEG_INFINITY,
        });
        self.sounders.len() - 1
    }

    pub(super) fn open_sweep(
        &mut self,
        ri: usize,
        t0: f64,
        si: Option<usize>,
        predicted: bool,
        hits0: i32,
        snr0: f64,
    ) {
        let r = RATES[ri];
        let (f_ent, f_exit) = self.span();
        if f_exit <= f_ent || self.sweeps.len() >= 32 {
            return;
        }
        let fs = self.fs;
        let d = ((fs / (M as f64 * r * DELAY_BIN)).round() as usize).max(1);
        self.sweeps.push(Sweep {
            rate_idx: ri,
            r,
            t0,
            sounder: si,
            predicted,
            confirmed: !predicted,
            done: false,
            hits: hits0,
            snr_sum: snr0,
            f_lo: f64::INFINITY,
            f_hi: f64::NEG_INFINITY,
            g_entry: (self.g as f64).max(((t0 + f_ent / r) * fs).ceil()) as u64,
            g_exit: (((t0 + f_exit / r) * fs).floor()).max(0.0) as u64,
            d,
            fd: fs / d as f64,
            z: Cd::new(1.0, 0.0),
            w: Cd::new(1.0, 0.0),
            dw: Cd::from_polar(1.0, -2.0 * PI * r / (fs * fs)),
            acc: Cd::default(),
            dc: 0,
            block_g: 0,
            blk: Vec::with_capacity(M),
            temp: BTreeMap::new(),
        });
    }

    pub(super) fn add_column(so: &mut SounderAcc, col: usize, rows: &[f64], n: f64) {
        for j in 0..ROWS {
            so.ion[j * COLS + col] += rows[j];
        }
        so.cnt[col] = so.cnt[col].saturating_add(n as u32);
    }

    pub(super) fn block(&mut self, k: usize) {
        let fs = self.fs;
        let s = &mut self.sweeps[k];
        let t = (M * s.d) as f64 / fs;
        let tmid = s.block_g as f64 / fs + t / 2.0;
        let fmid = s.r * (tmid - s.t0);
        let col = (fmid / COL_HZ).floor();
        if !(0.0..COLS as f64).contains(&col) {
            return;
        }
        let col = col as usize;
        for i in 0..M {
            self.tmp_m[i] = s.blk[i] * self.win_m[i];
        }
        self.fft_m.forward(&mut self.tmp_m);
        let mut rows = [0.0f64; ROWS];
        for (j, r) in rows.iter_mut().enumerate() {
            let f = -s.r * row_delay(j);
            let kk = (f * M as f64 / s.fd).round() as i64;
            *r = self.tmp_m[kk.rem_euclid(M as i64) as usize].norm_sqr() as f64;
        }
        s.f_lo = s.f_lo.min(fmid);
        s.f_hi = s.f_hi.max(fmid);
        match (s.confirmed, s.sounder) {
            (true, Some(si)) => Self::add_column(&mut self.sounders[si], col, &rows, 1.0),
            _ => {
                let v = s.temp.entry(col).or_insert_with(|| vec![0.0; ROWS + 1]);
                for j in 0..ROWS {
                    v[j] += rows[j];
                }
                v[ROWS] += 1.0;
            }
        }
    }

    pub(super) fn confirm(&mut self, k: usize) {
        self.sweeps[k].confirmed = true;
        let Some(si) = self.sweeps[k].sounder else {
            return;
        };
        let temp = std::mem::take(&mut self.sweeps[k].temp);
        for (col, v) in &temp {
            Self::add_column(&mut self.sounders[si], *col, &v[..ROWS], v[ROWS]);
        }
        let s = &self.sweeps[k];
        let snr = 10.0 * (s.snr_sum / s.hits.max(1) as f64).max(1e-9).log10();
        let t0 = self.t_abs(s.t0);
        self.sounder_sweep(si, t0, snr);
    }

    pub(super) fn run_sweep(&mut self, k: usize, x: &[Complex32], g0: u64) {
        let fs = self.fs;
        let fc = self.fc;
        let m = x.len();
        let mut i = 0usize;
        {
            let s = &self.sweeps[k];
            if g0 + m as u64 <= s.g_entry {
                return;
            }
            if g0 < s.g_entry && s.blk.is_empty() && s.dc == 0 {
                i = (s.g_entry - g0) as usize;
            }
        }
        while i < m {
            let gi = g0 + i as u64;
            let s = &mut self.sweeps[k];
            if s.dc == 0 {
                if s.blk.is_empty() {
                    if gi + (M * s.d) as u64 > s.g_exit {
                        s.done = true;
                        return;
                    }
                    s.block_g = gi;
                }
                let fb = s.r * (gi as f64 / fs - s.t0) - fc;
                s.w = Cd::from_polar(1.0, -2.0 * PI * fb / fs);
                let a = s.z.norm();
                if a > 0.0 && a.is_finite() {
                    s.z /= a;
                } else {
                    s.z = Cd::new(1.0, 0.0);
                }
            }
            let len = (m - i).min(s.d - s.dc);
            for v in &x[i..i + len] {
                s.acc += Cd::new(v.re as f64, v.im as f64) * s.z;
                s.z *= s.w;
                s.w *= s.dw;
            }
            i += len;
            s.dc += len;
            if s.dc == s.d {
                let dd = s.d as f64;
                s.blk.push(Complex32::new(
                    (s.acc.re / dd) as f32,
                    (s.acc.im / dd) as f32,
                ));
                s.acc = Cd::default();
                s.dc = 0;
                if s.blk.len() == M {
                    self.block(k);
                    self.sweeps[k].blk.clear();
                }
            }
        }
    }

    pub(super) fn end_sweep(&mut self, k: usize) {
        let need = (self.min_hits[self.sweeps[k].rate_idx] / 3).max(6);
        if !self.sweeps[k].confirmed && self.sweeps[k].hits >= need {
            self.confirm(k);
        }
        let s = &self.sweeps[k];
        let Some(si) = s.sounder else { return };
        let so = &mut self.sounders[si].info;
        if !s.confirmed {
            so.missed += 1;
            return;
        }
        let have = s.f_hi >= s.f_lo;
        let e = Event {
            t0: self.origin + s.t0,
            sounder: so.id,
            rate_hz: s.r,
            predicted: s.predicted,
            f_lo_hz: if have { s.f_lo } else { 0.0 },
            f_hi_hz: if have { s.f_hi } else { 0.0 },
            snr_db: 10.0 * (s.snr_sum / s.hits.max(1) as f64).max(1e-9).log10(),
        };
        if have {
            so.f_lo_hz = so.f_lo_hz.min(s.f_lo);
            so.f_hi_hz = so.f_hi_hz.max(s.f_hi);
        }
        so.snr_db = e.snr_db;
        self.timeline.push(e);
        if self.timeline.len() > TIMELINE_MAX {
            self.timeline.remove(0);
        }
    }
}
