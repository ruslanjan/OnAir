// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The cells of the span and the slots on them.

use super::*;

impl ChvRx {
    /// Recomputes the FFT and the cells (after a change of service region, centre or rate). The carriers are dropped.
    pub(super) fn rebuild(&mut self) {
        for s in &mut self.slots {
            if let Some(rx) = &mut s.rx {
                rx.close();
            }
        }
        self.drain_events();
        self.slots.clear();
        self.plan = channels(self.svc, self.region);
        if self.stats.len() != self.plan.len() {
            self.stats = vec![Stat::default(); self.plan.len()];
        }
        let step = self.step_hz();
        let want = (self.rate / (step / 8.0)).clamp(256.0, 8192.0) as usize;
        self.n = want.next_power_of_two().min(8192);
        let n = self.n;
        self.fft = FftPlanner::new().plan_fft_forward(n);
        self.win = (0..n)
            .map(|i| (0.5 - 0.5 * (2.0 * std::f64::consts::PI * i as f64 / n as f64).cos()) as f32)
            .collect();
        self.fbuf = vec![Complex32::new(0.0, 0.0); n];
        self.scratch = vec![Complex32::new(0.0, 0.0); self.fft.get_inplace_scratch_len()];
        self.acc = vec![0.0; n];
        self.acc_frames = 0;
        let avg_s = if self.is_mic() { 0.1 } else { 0.05 };
        self.avg_frames = ((avg_s * self.rate / n as f64).round() as usize).max(1);
        self.pend.clear();
        self.hist.clear();
        self.hist_cap = (self.rate * 0.25) as usize;
        // the cells
        let bin = self.rate / n as f64;
        let edge = 0.45 * self.rate;
        let ctr = self.centre_hz;
        let to_bin = |f: f64| -> usize {
            ((f / bin).round() as i64 + n as i64 / 2).clamp(0, n as i64 - 1) as usize
        };
        let mut cells = Vec::new();
        let half = if self.is_mic() {
            (step * 0.5).min(60e3)
        } else {
            (step * 0.5).min(self.chan_bw())
        };
        if self.fixed_cells() {
            let mut seen: Vec<f64> = Vec::new();
            for (k, c) in self.plan.iter().enumerate() {
                let off = c.mhz * 1e6 - ctr;
                if off.abs() > edge - 5000.0 || seen.iter().any(|&s| (s - off).abs() < 1.0) {
                    continue;
                }
                seen.push(off);
                let (a, b) = if self.svc == Service::HfVoice {
                    (off + 300.0, off + 2800.0)
                } else {
                    (off - 4000.0, off + 4000.0)
                };
                cells.push(Cell {
                    off,
                    lo: to_bin(a),
                    hi: to_bin(b),
                    key: Some(k),
                    on_run: 0,
                    active: false,
                    snr_db: 0.0,
                    level_db: -200.0,
                });
            }
        } else {
            // the raster passes through the first channel of the plan (or the multiples of the step)
            let refhz = self.plan.first().map(|c| c.mhz * 1e6).unwrap_or(0.0);
            let first = ((ctr - edge - refhz) / step).ceil();
            let last = ((ctr + edge - refhz) / step).floor();
            let mut i = first;
            while i <= last && cells.len() < MAX_CELLS {
                let abs = refhz + i * step;
                let off = abs - ctr;
                let key = if self.is_mic() || self.svc.is_id() {
                    None
                } else {
                    let tol = self.match_tol();
                    self.plan
                        .iter()
                        .enumerate()
                        .map(|(k, c)| (k, (c.mhz * 1e6 - abs).abs()))
                        .filter(|&(_, d)| d <= tol.min(step * 0.5 + 1.0))
                        .min_by(|a, b| a.1.total_cmp(&b.1))
                        .map(|x| x.0)
                };
                cells.push(Cell {
                    off,
                    lo: to_bin(off - half),
                    hi: to_bin(off + half),
                    key,
                    on_run: 0,
                    active: false,
                    snr_db: 0.0,
                    level_db: -200.0,
                });
                i += 1.0;
            }
        }
        self.cells = cells;
        self.auto_key = None;
    }

    pub(super) fn cell_label(&self, ci: usize) -> (Option<usize>, String, f64) {
        let c = &self.cells[ci];
        match c.key {
            Some(k) => (Some(k), self.plan[k].label.clone(), self.plan[k].mhz),
            None => {
                let m = (self.centre_hz + c.off) / 1e6;
                (None, label_mhz(m), m)
            }
        }
    }

    pub(super) fn make_slot(&mut self, ci: usize) -> Option<Slot> {
        let (key, label, mhz) = self.cell_label(ci);
        let off = self.cells[ci].off;
        let out_rate = if self.is_mic() { MIC_RATE } else { RATE };
        let mut s = Slot {
            cell: ci,
            key,
            label,
            mhz,
            born_s: self.samples as f64 / self.rate - self.hist.len() as f64 / self.rate,
            last_active_s: self.samples as f64 / self.rate,
            mix: Mixer::new(self.rate, -off),
            rs: Resampler::new(self.rate, out_rate),
            tmp: Vec::new(),
            tmp2: Vec::new(),
            rx: None,
            mic: None,
            mic_reported: false,
            active: true,
        };
        if self.is_mic() {
            s.mic = Some(MicRx::new(self.step_hz() < 50e3));
        } else {
            let mut rx = ChannelRx::new(self.svc, self.chan_bw(), self.plan_demod(key));
            rx.squelch = self.squelch;
            rx.deemph = self.deemph;
            rx.demod_override = self.demod_override;
            s.rx = Some(rx);
        }
        // the start of the transmission that made the carrier noticed
        let h: Vec<Complex32> = self.hist.iter().copied().collect();
        feed_slot(&mut s, &h);
        Some(s)
    }

    /// One averaged spectrum: the cells' levels, the carriers found and lost.
    pub(super) fn update_cells(&mut self) {
        let n = self.n;
        let norm = 1.0 / (self.acc_frames.max(1) as f64 * n as f64 * n as f64 * 0.375);
        // the noise floor: the median bin
        let mut v: Vec<f64> = self.acc.iter().map(|&p| p * norm).collect();
        let lo_b = (n as f64 * 0.05) as usize;
        let hi_b = n - lo_b;
        let mut mid: Vec<f64> = v[lo_b..hi_b].to_vec();
        mid.sort_by(|a, b| a.total_cmp(b));
        let floor = mid.get(mid.len() / 3).copied().unwrap_or(0.0).max(1e-20);
        // fftshift
        v.rotate_left(n / 2);
        let on = self.on_db();
        let off = on - 4.0;
        let deb = 3;
        for c in &mut self.cells {
            let (a, b) = (c.lo.min(n - 1), c.hi.min(n - 1));
            let p: f64 = v[a..=b].iter().sum();
            let nb = (b - a + 1) as f64;
            c.level_db = db(p);
            c.snr_db = db(p / (floor * nb));
        }
        // a carrier fills more than one raster cell: only the strongest cell of a group counts
        let sep = if self.is_mic() {
            150e3
        } else {
            self.step_hz().max(self.chan_bw() * 1.6) * 0.99
        };
        let mut order: Vec<usize> = (0..self.cells.len()).collect();
        order.sort_by(|&a, &b| self.cells[b].snr_db.total_cmp(&self.cells[a].snr_db));
        let mut taken: Vec<f64> = Vec::new();
        let fixed = self.fixed_cells();
        for &i in &order {
            let c = &self.cells[i];
            let thr = if c.active { off } else { on };
            let above = c.snr_db > thr && (self.svc != Service::Mic || c.snr_db > 6.0);
            let free = fixed || !taken.iter().any(|&t| (t - c.off).abs() < sep);
            let hit = above && free;
            if hit {
                taken.push(c.off);
            }
            let c = &mut self.cells[i];
            if hit {
                c.on_run += 1;
                if c.on_run >= deb {
                    c.active = true;
                }
            } else {
                c.on_run = 0;
                c.active = false;
            }
        }
        let now = self.samples as f64 / self.rate;
        let hold = if self.is_mic() { 8.0 } else { 5.0 };
        // the carriers that went
        let mut i = 0;
        while i < self.slots.len() {
            let act = self.cells[self.slots[i].cell].active;
            let s = &mut self.slots[i];
            s.active = act;
            if act {
                s.last_active_s = now;
            }
            let open = s.rx.as_ref().is_some_and(|r| r.open);
            if !act && !open && now - s.last_active_s > hold {
                let mut s = self.slots.remove(i);
                if let Some(rx) = &mut s.rx {
                    rx.close();
                    let evs: Vec<ChanEvent> = rx.events.drain(..).collect();
                    for e in evs {
                        self.event_decode(s.key, &s.label, s.mhz, s.born_s, e);
                    }
                }
                continue;
            }
            i += 1;
        }
        // new carriers
        let limit = self.carrier_limit.clamp(1, MAX_SLOTS);
        let mut new: Vec<usize> = order
            .iter()
            .copied()
            .filter(|&ci| self.cells[ci].active && !self.slots.iter().any(|s| s.cell == ci))
            .collect();
        new.truncate(limit.saturating_sub(self.slots.len()));
        for ci in new {
            if let Some(s) = self.make_slot(ci) {
                self.slots.push(s);
            }
        }
    }
}
