// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Demod {
    /// One symbol: `y` has `total_carriers(mode)` entries; `sym` is its place in the frame (0..203).
    pub fn push_symbol(&mut self, yraw: &[Complex32], sym: usize) {
        if yraw.len() < self.k {
            return;
        }
        self.symbols += 1;
        self.track(yraw, sym);
        let y = std::mem::take(&mut self.yd);
        let sp = sym % 4;
        let now = self.symbols as i64;
        let cps = self.cps;
        let (mut d1, mut d2, mut n1, mut n2) = (0.0f64, 0.0f64, 0u64, 0u64);
        let ce_alpha = self.ce_alpha;
        let topv: Vec<f32> = self
            .runs
            .iter()
            .map(|r| {
                if r.top != 0 {
                    self.cp_pilot(r.top)
                } else {
                    1.0
                }
            })
            .collect();
        for (ri, r) in self.runs.iter_mut().enumerate() {
            let k0 = r.p0 * cps;
            for pos in r.p0..=r.p1 {
                let w = prbs_w(self.mode, SEGMENT_AT_POSITION[pos]);
                let mut i = 3 * sp;
                while i < cps {
                    let k = pos * cps + i;
                    let g = (k - k0) / 3;
                    let v = y[k] / pilot_value(w[i]);
                    if r.raw_n[g] >= 1 {
                        d1 += (v - r.raw1[g]).norm_sqr() as f64;
                        n1 += 1;
                    }
                    if r.raw_n[g] >= 2 {
                        d2 += (v - r.raw2[g]).norm_sqr() as f64;
                        n2 += 1;
                    }
                    r.raw2[g] = r.raw1[g];
                    r.raw1[g] = v;
                    if r.raw_n[g] < 2 {
                        r.raw_n[g] += 1;
                    }
                    if r.cnt[g] == 0 {
                        r.grid[g] = v;
                        r.cnt[g] = 1;
                    } else {
                        r.cnt[g] = (r.cnt[g] + 1).min(1000);
                        let a = ce_alpha.max(1.0 / r.cnt[g] as f64) as f32;
                        r.grid[g] = r.grid[g] + (v - r.grid[g]) * a;
                    }
                    let hv = &mut r.hv[g * HIST..g * HIST + HIST];
                    hv.copy_within(1.., 0);
                    hv[HIST - 1] = r.grid[g];
                    let ht = &mut r.ht[g * HIST..g * HIST + HIST];
                    ht.copy_within(1.., 0);
                    ht[HIST - 1] = now;
                    i += 12;
                }
            }
            if r.top != 0 {
                let v = y[r.top] / topv[ri];
                let gl = (r.carriers - 1) / 3;
                r.grid[gl] = v;
                r.edge.push_back((now, v));
                while r.edge.len() > (2 * TI_DELAY + 4) as usize {
                    r.edge.pop_front();
                }
            }
            if r.filled < 4 {
                r.filled += 1;
            }
            if r.filled < 4 {
                continue;
            }
            let (mut cr, mut ci) = (0.0f64, 0.0f64);
            for gw in r.grid.windows(2) {
                let z = gw[1] * gw[0].conj();
                cr += z.re as f64;
                ci += z.im as f64;
            }
            let m = (cr * cr + ci * ci).sqrt();
            if m > 0.0 {
                cr /= m;
                ci /= m;
            }
            r.lag = if r.lag == (0.0, 0.0) {
                (cr, ci)
            } else {
                (0.85 * r.lag.0 + 0.15 * cr, 0.85 * r.lag.1 + 0.15 * ci)
            };
        }
        // noise and channel speed: E|p - p(-4)|^2 = 2r + q, E|p - p(-8)|^2 = 2r + 4q
        if n1 > 0 {
            let s2old = (0.5 * d1 / n1 as f64 * (16.0 / 9.0)).max(1e-9);
            if n2 == 0 {
                if self.ce_stats < 8 {
                    self.sigma2 = 0.9 * self.sigma2 + 0.1 * s2old;
                }
            } else {
                let d1 = d1 / n1 as f64;
                let d2 = d2 / n2 as f64;
                if self.ce_stats == 0 {
                    self.ce_d1 = d1;
                    self.ce_d2 = d2;
                } else {
                    self.ce_d1 += 0.08 * (d1 - self.ce_d1);
                    self.ce_d2 += 0.08 * (d2 - self.ce_d2);
                }
                self.ce_stats += 1;
                if self.ce_stats >= 8 {
                    let rr = ((4.0 * self.ce_d1 - self.ce_d2) / 6.0).max(1e-12);
                    let q = ((self.ce_d2 - self.ce_d1) / 3.0).max(0.0);
                    let mut best = 1.0;
                    let mut best_e = f64::INFINITY;
                    for i in 1..=20 {
                        let a = i as f64 / 20.0;
                        let e = q * ((1.0 - a) / a).powi(2) + rr * a / (2.0 - a);
                        if e < best_e {
                            best_e = e;
                            best = a;
                        }
                    }
                    self.ce_alpha = best.max(0.1);
                    self.sigma2 = 0.9 * self.sigma2 + 0.1 * (rr * (16.0 / 9.0)).max(1e-9);
                } else {
                    self.sigma2 = 0.9 * self.sigma2 + 0.1 * s2old;
                }
            }
        }
        if self.runs.is_empty() && self.cp_ref_valid {
            let mut acc = 0.0;
            let mut cnt = 0;
            for j in 0..self.cp_k.len().saturating_sub(1) {
                let k = self.cp_k[j];
                acc += (y[k] / self.cp_pilot(k) - self.cp_ref[j]).norm_sqr() as f64;
                cnt += 1;
            }
            acc *= 1.2;
            if cnt > 0 {
                self.sigma2 = 0.9 * self.sigma2 + 0.1 * (acc / cnt as f64 * (16.0 / 9.0)).max(1e-9);
            }
            let (mut pw, mut n) = (0.0, 0);
            let mut k = first_position(self.p.tsb) * cps;
            while k <= self.k_edge {
                pw += y[k].norm_sqr() as f64;
                n += 1;
                k += 5;
            }
            if n > 0 {
                self.snr = 10.0
                    * ((pw / n as f64 - self.sigma2) / self.sigma2)
                        .max(1e-9)
                        .log10();
            }
        }
        if !self.sigma2.is_finite() {
            self.sigma2 = 1e-3;
        }
        self.prev_y.clear();
        self.prev_y.extend_from_slice(&y[..self.k]);
        self.prev_valid = true;
        self.pend.push_back(Pend { y, sym, t: now });
        let up_to = now - TI_DELAY;
        while self.pend.front().is_some_and(|p| p.t <= up_to) {
            if let Some(q) = self.pend.pop_front() {
                self.equalise(&q);
            }
        }
        self.yd.clear();
        self.yd.extend_from_slice(&self.prev_y);
    }

    pub(super) fn equalise(&mut self, pq: &Pend) {
        let y = &pq.y[..];
        let sym = pq.sym;
        if !self.started && sym == 0 {
            self.started = true;
        }
        let (cps, dps, n) = (self.cps, self.dps, self.n);
        let sp = sym % 4;
        for s in 0..SEGMENTS {
            self.val[s].clear();
            self.nv[s].clear();
        }
        // synchronous segments: channel from the scattered pilots
        let tau0 = self.tau0;
        let mut runs = std::mem::take(&mut self.runs);
        for r in runs.iter_mut() {
            if r.filled < 4 {
                continue;
            }
            let k0 = r.p0 * cps;
            let tau = if r.lag == (0.0, 0.0) {
                tau0
            } else {
                -r.lag.1.atan2(r.lag.0) * n as f64 / (2.0 * PI * 3.0)
            };
            self.gi.clear();
            for g in 0..r.grid.len() {
                self.gi.push(Self::time_interp(r, g, pq.t));
            }
            if r.top != 0 {
                let (mut s, mut c) = (Complex32::new(0.0, 0.0), 0);
                for e in &r.edge {
                    if e.0 >= pq.t - 1 && e.0 <= pq.t + 1 {
                        s += e.1;
                        c += 1;
                    }
                }
                if c > 0 {
                    let gl = (r.carriers - 1) / 3;
                    self.gi[gl] = s / c as f32;
                }
            }
            self.interp.run(&self.gi, 3, r.carriers, n, tau, &mut r.h);
            for pos in r.p0..=r.p1 {
                let s = SEGMENT_AT_POSITION[pos];
                let v = &mut self.val[s];
                let nvv = &mut self.nv[s];
                for &i in &self.data_idx[s][sp] {
                    let k = pos * cps + i;
                    let h = r.h.get(k - k0).copied().unwrap_or(Complex32::new(1.0, 0.0));
                    let g2 = h.norm_sqr().max(1e-9);
                    v.push(y[k] * h.conj() / g2);
                    nvv.push((self.sigma2 / g2 as f64) as f32);
                }
            }
        }
        if !runs.is_empty() {
            let (mut hp, mut hn) = (0.0, 0);
            for r in &runs {
                let mut i = 0;
                while i < r.h.len() {
                    hp += r.h[i].norm_sqr() as f64;
                    hn += 1;
                    i += 7;
                }
            }
            if hn > 0 {
                self.snr = 10.0 * (hp / hn as f64 / self.sigma2).max(1e-9).log10();
            }
        }
        self.runs = runs;
        // differential segments: the phase step against the preceding symbol
        let s2 = self.sigma2 as f32;
        for pos in 0..SEGMENTS {
            let s = SEGMENT_AT_POSITION[pos];
            if self.seg[s].layer.is_none() || !self.seg[s].diff || !self.prev_out_valid {
                continue;
            }
            let v = &mut self.val[s];
            let nvv = &mut self.nv[s];
            for &i in &self.data_idx[s][0] {
                let k = pos * cps + i;
                let u = y[k] * self.prev_out[k].conj();
                let pw = (0.5 * (y[k].norm_sqr() + self.prev_out[k].norm_sqr()) - s2).max(1e-9);
                let mag = u.norm();
                if mag > 1e-12 && mag.is_finite() {
                    v.push(u / mag);
                    nvv.push(2.0 * s2 / pw + s2 * s2 / (pw * pw));
                } else {
                    v.push(Complex32::new(0.0, 0.0));
                    nvv.push(ERASURE);
                }
            }
        }
        self.prev_out.clear();
        self.prev_out.extend_from_slice(y);
        self.prev_out_valid = true;
        // frequency de-interleaving
        for grp in 0..3 {
            let members: Vec<usize> = (0..SEGMENTS)
                .filter(|&s| self.seg[s].layer.is_some() && self.seg[s].group == grp)
                .collect();
            let nm = members.len();
            for &s in &members {
                self.dv[s].clear();
                self.dv[s].resize(dps, Complex32::new(0.0, 0.0));
                self.dn[s].clear();
                self.dn[s].resize(dps, ERASURE);
            }
            for (kk, &s) in members.iter().enumerate() {
                if self.val[s].len() != dps {
                    continue;
                }
                for i in 0..dps {
                    let src = self.rand[i] as usize;
                    let v = self.val[s][src];
                    let nv = self.nv[s][src];
                    let ii = (i + kk) % dps;
                    let (ts, tc) = if grp == 0 {
                        (s, ii)
                    } else {
                        let idx = ii * nm + kk;
                        (members[idx / dps], idx % dps)
                    };
                    self.dv[ts][tc] = v;
                    self.dn[ts][tc] = nv;
                }
            }
        }
        // time de-interleaving into the layers' cells
        let mut first_seg = [0usize; 3];
        for s in (0..SEGMENTS).rev() {
            if let Some(li) = self.seg[s].layer {
                first_seg[li] = s;
            }
        }
        for li in 0..3 {
            if self.used[li] {
                let nc = self.layers[li].nc;
                self.cells[li].clear();
                self.cells[li].resize(nc, Complex32::new(0.0, 0.0));
                self.nn[li].clear();
                self.nn[li].resize(nc, ERASURE);
            }
        }
        for s in 0..SEGMENTS {
            let Some(li) = self.seg[s].layer else {
                continue;
            };
            let local = s - first_seg[li];
            for i in 0..dps {
                let mut v = self.dv[s].get(i).copied().unwrap_or_default();
                let mut x = self.dn[s].get(i).copied().unwrap_or(ERASURE);
                let j = s * dps + i;
                let fv = &mut self.ti_v[j];
                if !fv.is_empty() {
                    let fnn = &mut self.ti_n[j];
                    let pos = &mut self.ti_pos[j];
                    std::mem::swap(&mut fv[*pos], &mut v);
                    std::mem::swap(&mut fnn[*pos], &mut x);
                    *pos += 1;
                    if *pos == fv.len() {
                        *pos = 0;
                    }
                }
                if let Some(c) = self.cells[li].get_mut(local * dps + i) {
                    *c = v;
                    self.nn[li][local * dps + i] = x;
                }
            }
        }
        if self.started {
            for li in 0..3 {
                if self.used[li] {
                    self.layers[li].push_symbol(&self.cells[li], &self.nn[li], sym);
                }
            }
        }
    }

    pub(super) fn merge_into(&mut self, out: &mut Vec<LayerPacket>) {
        let mut wm = f64::INFINITY;
        let mut any = false;
        for li in 0..3 {
            if !self.used[li] {
                continue;
            }
            any = true;
            let l = &self.layers[li];
            let last = match l.out.back() {
                Some(x) => x.0,
                None => l.packets_out as f64 / l.k.max(1) as f64,
            };
            wm = wm.min(last);
        }
        if !any {
            return;
        }
        let mut max_f: f64 = 0.0;
        for li in 0..3 {
            if let Some(x) = self.layers[li].out.back().filter(|_| self.used[li]) {
                max_f = max_f.max(x.0);
            }
        }
        if max_f - wm > 3.0 {
            wm = max_f - 3.0;
        }
        loop {
            let mut best = None;
            let mut bf = f64::INFINITY;
            for li in 0..3 {
                if !self.used[li] {
                    continue;
                }
                if let Some(f) = self.layers[li].out.front()
                    && f.0 <= wm
                    && f.0 < bf
                {
                    bf = f.0;
                    best = Some(li);
                }
            }
            let Some(b) = best else { break };
            if let Some(x) = self.layers[b].out.pop_front() {
                out.push(x.1);
            }
        }
    }

    /// The packets of all layers decoded since the last call, in the order a model receiver gives them.
    pub fn take_merged(&mut self, out: &mut Vec<LayerPacket>) {
        out.append(&mut self.carry_out);
        self.merge_into(out);
    }
}
