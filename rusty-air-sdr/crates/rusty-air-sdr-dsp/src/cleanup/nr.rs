// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl SpecNr {
    pub(super) fn new(n: usize, rate: f32) -> SpecNr {
        let k = n / 2 + 1;
        let hop = n / 2;
        SpecNr {
            n,
            hop,
            k,
            v: ((0.25 * rate / hop as f32).round() as usize).max(4),
            fft: Fft::new(n),
            win: (0..n)
                .map(|i| (PI * (i as f32 + 0.5) / n as f32).sin())
                .collect(),
            in_ring: vec![0.0; n],
            ola: vec![0.0; n],
            dry: vec![0.0; n],
            re: vec![0.0; n],
            im: vec![0.0; n],
            pbar: vec![0.0; k],
            cur_min: vec![0.0; k],
            hist_min: vec![0.0; k],
            noise: vec![0.0; k],
            gprev: vec![1.0; k],
            aprev: vec![0.0; k],
            gain: vec![1.0; k],
            hist: vec![0.0; NR_U * k],
            ..Default::default()
        }
    }

    pub(super) fn reset(&mut self) {
        self.in_ring.fill(0.0);
        self.ola.fill(0.0);
        self.dry.fill(0.0);
        self.gprev.fill(1.0);
        self.aprev.fill(0.0);
        self.wr = 0;
        self.rd = 0;
        self.dp = 0;
        self.cnt = 0;
        self.sub_count = 0;
        self.hpos = 0;
        self.primed = false;
    }

    pub(super) fn frame(&mut self, s: f32) {
        let (n, kk) = (self.n, self.k);
        for i in 0..n {
            self.re[i] = self.in_ring[(self.wr + i) % n] * self.win[i];
            self.im[i] = 0.0;
        }
        self.fft.run(&mut self.re, &mut self.im);
        let (a, alpha) = (0.88f32, 0.94f32);
        let atten = 6.0 + 22.0 * s;
        let gmin = db_to_lin(-atten);
        let ov = 1.0 + 1.6 * s;
        let pw = |re: &[f32], im: &[f32], k: usize| re[k] * re[k] + im[k] * im[k];
        if !self.primed {
            for k in 0..kk {
                let p = pw(&self.re, &self.im, k);
                self.pbar[k] = p;
                self.cur_min[k] = p;
                self.hist_min[k] = p;
                self.aprev[k] = p;
            }
            for u in 0..NR_U {
                self.hist[u * kk..(u + 1) * kk].copy_from_slice(&self.pbar);
            }
            self.primed = true;
            self.sub_count = 0;
        }
        for k in 0..kk {
            let p = pw(&self.re, &self.im, k);
            self.pbar[k] = a * self.pbar[k] + (1.0 - a) * p;
            if self.pbar[k] < self.cur_min[k] {
                self.cur_min[k] = self.pbar[k];
            }
        }
        self.sub_count += 1;
        if self.sub_count >= self.v {
            self.sub_count = 0;
            let h = self.hpos * kk;
            self.hist[h..h + kk].copy_from_slice(&self.cur_min);
            self.hpos = (self.hpos + 1) % NR_U;
            for k in 0..kk {
                let mut m = self.hist[k];
                for u in 1..NR_U {
                    m = m.min(self.hist[u * kk + k]);
                }
                self.hist_min[k] = m;
                self.cur_min[k] = self.pbar[k];
            }
        }
        for k in 0..kk {
            self.noise[k] = NR_BIAS * self.hist_min[k].min(self.cur_min[k]) + 1e-12;
        }
        for k in 0..kk {
            let nl = self.noise[k.saturating_sub(1)];
            let nr = self.noise[(k + 1).min(kk - 1)];
            let nuse = (0.25 * nl + 0.5 * self.noise[k] + 0.25 * nr) * ov;
            let p = pw(&self.re, &self.im, k);
            let gam = p / nuse;
            let xi = alpha * self.aprev[k] / nuse + (1.0 - alpha) * (gam - 1.0).max(0.0);
            let g = xi / (1.0 + xi);
            self.gain[k] = g.max(gmin.max(self.gprev[k] * 0.8));
        }
        let mut sum_db = 0.0;
        for k in 0..kk {
            let gl = self.gain[k.saturating_sub(1)];
            let gr = self.gain[(k + 1).min(kk - 1)];
            let g = 0.25 * gl + 0.5 * self.gain[k] + 0.25 * gr;
            self.gprev[k] = g;
            let p = pw(&self.re, &self.im, k);
            self.aprev[k] = g * g * p;
            sum_db += (g + 1e-6).log10();
            self.re[k] *= g;
            self.im[k] *= g;
            if k > 0 && k < n / 2 {
                self.re[n - k] *= g;
                self.im[n - k] *= g;
            }
        }
        self.mean_gain_db = 20.0 * sum_db / kk as f32;
        self.fft.run(&mut self.im, &mut self.re); // inverse; real part in re, scaled by n
        let sc = 1.0 / n as f32;
        for i in 0..n {
            self.ola[(self.rd + i) % n] += self.re[i] * sc * self.win[i];
        }
    }

    /// x in; returns the wet sample (delayed by n) and the delayed dry one.
    pub(super) fn tick(&mut self, x: f32, s: f32, track: bool) -> (f32, f32) {
        let n = self.n;
        let y = self.ola[self.rd];
        self.ola[self.rd] = 0.0;
        self.rd = (self.rd + 1) % n;
        let dry = self.dry[self.dp];
        self.dry[self.dp] = x;
        self.dp = (self.dp + 1) % n;
        self.in_ring[self.wr] = x;
        self.wr = (self.wr + 1) % n;
        self.cnt += 1;
        if self.cnt >= self.hop {
            self.cnt = 0;
            if track {
                self.frame(s);
            }
        }
        (y, dry)
    }
}

impl AutoNotch {
    pub(super) fn new(m: usize, rate: f32) -> AutoNotch {
        AutoNotch {
            m,
            hop: m / 2,
            fft: Fft::new(m),
            win: (0..m)
                .map(|i| 0.5 - 0.5 * (2.0 * PI * i as f32 / m as f32).cos())
                .collect(),
            ring: vec![0.0; m],
            re: vec![0.0; m],
            im: vec![0.0; m],
            mag: vec![0.0; m / 2 + 1],
            rate,
            c_atk: one_pole(0.020, rate / 32.0),
            c_rel: one_pole(0.350, rate / 32.0),
            ..Default::default()
        }
    }

    pub(super) fn reset(&mut self) {
        self.ring.fill(0.0);
        self.wr = 0;
        self.cnt = 0;
        self.tr = [Track::default(); AN_S];
        for s in &mut self.svf {
            s.reset();
        }
        self.f = [0.0; AN_S];
        self.f_target = [0.0; AN_S];
        self.g = [0.0; AN_S];
        self.g_target = [0.0; AN_S];
    }

    fn analyse(&mut self) {
        let m = self.m;
        for i in 0..m {
            self.re[i] = self.ring[(self.wr + i) % m] * self.win[i];
            self.im[i] = 0.0;
        }
        self.fft.run(&mut self.re, &mut self.im);
        let kk = m / 2 + 1;
        let sc = 4.0 / m as f32; // Hann: a sinusoid of amplitude A reads A * M / 4
        for k in 0..kk {
            self.mag[k] = (self.re[k] * self.re[k] + self.im[k] * self.im[k]).sqrt() * sc;
        }
        let bin_hz = self.rate / m as f32;
        let mag = &self.mag;
        let mut cand = [(0.0f32, 0.0f32); AN_S];
        let mut nc = 0;
        // local maxima well above their surroundings (a narrow tone)
        for k in 6..kk.saturating_sub(6) {
            let v = mag[k];
            if v < 0.0025 || v < mag[k - 1] || v < mag[k + 1] || v < mag[k - 2] || v < mag[k + 2] {
                continue;
            }
            let (mut fl, mut c) = (0.0f32, 0);
            for d in 4..=10 {
                if k > d {
                    fl += mag[k - d] * mag[k - d];
                    c += 1;
                }
                if k + d < kk {
                    fl += mag[k + d] * mag[k + d];
                    c += 1;
                }
            }
            let fl = (fl / c.max(1) as f32).sqrt() + 1e-9;
            if v < 8.0 * fl {
                continue; // 18 dB above the floor around it
            }
            let la = (mag[k - 1] + 1e-12).ln();
            let lb = (v + 1e-12).ln();
            let lc = (mag[k + 1] + 1e-12).ln();
            let den = la - 2.0 * lb + lc;
            let off = if den < -1e-9 {
                0.5 * (la - lc) / den
            } else {
                0.0
            };
            let cd = ((k as f32 + off.clamp(-0.5, 0.5)) * bin_hz, 20.0 * v.log10());
            if nc < AN_S {
                cand[nc] = cd;
                nc += 1;
            } else {
                let mut w = 0;
                for i in 1..AN_S {
                    if cand[i].1 < cand[w].1 {
                        w = i;
                    }
                }
                if cd.1 > cand[w].1 {
                    cand[w] = cd;
                }
            }
        }
        let mut matched = [false; AN_S];
        for t in 0..AN_S {
            if !self.tr[t].used {
                continue;
            }
            let mut best = None;
            let mut bd = 2.2 * bin_hz;
            for (c, cd) in cand.iter().enumerate().take(nc) {
                let d = (cd.0 - self.tr[t].hz).abs();
                if !matched[c] && d < bd {
                    bd = d;
                    best = Some(c);
                }
            }
            if let Some(b) = best {
                matched[b] = true;
                let tt = &mut self.tr[t];
                tt.hz += 0.6 * (cand[b].0 - tt.hz);
                let prev = tt.lvl_db;
                tt.lvl_db += 0.25 * (cand[b].1 - tt.lvl_db);
                tt.dev += 0.2 * ((cand[b].1 - prev).abs() - tt.dev);
                tt.age += 1;
                tt.miss = 0;
                if tt.age >= 22 && tt.dev < 2.5 {
                    tt.confirmed = true; // about 0.25 s of a steady narrow tone
                }
            } else {
                self.tr[t].miss += 1;
                if self.tr[t].miss > 5 {
                    self.tr[t] = Track::default();
                }
            }
        }
        for c in 0..nc {
            if matched[c] {
                continue;
            }
            if let Some(t) = self.tr.iter_mut().find(|t| !t.used) {
                *t = Track {
                    used: true,
                    hz: cand[c].0,
                    lvl_db: cand[c].1,
                    dev: 0.0,
                    age: 1,
                    miss: 0,
                    confirmed: false,
                };
            }
        }
        for t in 0..AN_S {
            let on = self.tr[t].used && self.tr[t].confirmed && self.tr[t].miss <= 3;
            self.g_target[t] = if on { 1.0 } else { 0.0 };
            if self.tr[t].used {
                self.f_target[t] = self.tr[t].hz;
            }
            if on && self.f[t] == 0.0 {
                self.f[t] = self.f_target[t];
            }
        }
    }

    pub(super) fn process(&mut self, x: &mut [f32], enable: bool) {
        for seg in x.chunks_mut(32) {
            for &v in seg.iter() {
                self.ring[self.wr] = v;
                self.wr = (self.wr + 1) % self.m;
                self.cnt += 1;
                if self.cnt >= self.hop {
                    self.cnt = 0;
                    if enable {
                        self.analyse();
                    } else {
                        self.g_target = [0.0; AN_S];
                    }
                }
            }
            for t in 0..AN_S {
                let c = if self.g_target[t] > self.g[t] {
                    self.c_atk
                } else {
                    self.c_rel
                };
                self.g[t] += (self.g_target[t] - self.g[t]) * c;
                if self.f[t] > 0.0 && self.f_target[t] > 0.0 {
                    self.f[t] += (self.f_target[t] - self.f[t]) * 0.35;
                }
                if self.g[t] <= 1e-3 && self.g_target[t] == 0.0 {
                    self.g[t] = 0.0;
                    self.svf[t].reset();
                    continue;
                }
                if self.f[t] <= 0.0 {
                    continue;
                }
                let q = (self.f[t] / 25.0 + 8.0).clamp(8.0, 60.0);
                self.svf[t].set(self.f[t], q, self.rate);
                for v in seg.iter_mut() {
                    *v -= self.g[t] * self.svf[t].bp(*v);
                }
            }
        }
    }

    pub(super) fn slot_hz(&self, t: usize) -> f32 {
        if self.tr[t].used && self.tr[t].confirmed && self.g[t] > 0.05 {
            self.tr[t].hz
        } else {
            0.0
        }
    }

    pub(super) fn busy(&self) -> bool {
        self.g.iter().any(|&g| g > 1e-3)
    }
}

impl FloorTracker {
    pub(super) fn new(steps_per_sec: f32) -> FloorTracker {
        let mut f = FloorTracker {
            bucket: [1e9; 4],
            cur: 1e9,
            n: 0,
            per: (steps_per_sec as usize).max(1),
            warm: 0,
            primed: false,
        };
        f.reset();
        f
    }
    pub(super) fn reset(&mut self) {
        self.primed = false;
        self.n = 0;
        self.warm = self.per / 4;
        self.cur = 1e9;
        self.bucket = [1e9; 4];
    }
    pub(super) fn update(&mut self, db: f32) -> f32 {
        if !self.primed && db < -100.0 {
            return db;
        }
        if self.warm > 0 {
            self.warm -= 1;
            return db;
        }
        if !self.primed {
            self.primed = true;
            self.bucket = [db; 4];
            self.cur = db;
        }
        self.cur = self.cur.min(db);
        self.n += 1;
        if self.n >= self.per {
            self.n = 0;
            self.bucket.rotate_right(1);
            self.bucket[0] = self.cur;
            self.cur = 1e9;
        }
        self.bucket.iter().fold(self.cur, |m, &b| m.min(b))
    }
}
