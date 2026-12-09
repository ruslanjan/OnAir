// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// Standard root raised cosine (t in symbols).
pub fn rrc(t: f64, alpha: f64) -> f64 {
    let eps = 1e-6;
    if t.abs() < eps {
        return 1.0 - alpha + 4.0 * alpha / PI;
    }
    if alpha > 0.0 && (t.abs() - 1.0 / (4.0 * alpha)).abs() < eps {
        let a = PI / (4.0 * alpha);
        return alpha / 2f64.sqrt() * ((1.0 + 2.0 / PI) * a.sin() + (1.0 - 2.0 / PI) * a.cos());
    }
    let n = (PI * t * (1.0 - alpha)).sin() + 4.0 * alpha * t * (PI * t * (1.0 + alpha)).cos();
    let d = PI * t * (1.0 - 16.0 * alpha * alpha * t * t);
    n / d
}

/// Catmull-Rom on p[0..4] (the point is between p[1] and p[2]), f in [0, 1).
pub(super) fn cube(p: &[Complex32], f: f32) -> Complex32 {
    let c0 = p[1];
    let c1 = (p[2] - p[0]) * 0.5;
    let c2 = p[0] - p[1] * 2.5 + p[2] * 2.0 - p[3] * 0.5;
    let c3 = (p[3] - p[0]) * 0.5 + (p[1] - p[2]) * 1.5;
    c0 + (c1 + (c2 + c3 * f) * f) * f
}

pub(super) fn rot(ph: f64) -> Complex32 {
    Complex32::new(ph.cos() as f32, ph.sin() as f32)
}

impl Default for DemodStatus {
    fn default() -> Self {
        DemodStatus {
            state: 0,
            bearer: -1,
            subtype: -1,
            cfo_hz: 0.0,
            esn0_db: 0.0,
            cn0_dbhz: 0.0,
            frames: 0,
            frames_decoded: 0,
            frames_lost: 0,
            blocks_ok: 0,
            blocks_bad: 0,
            blocks_empty: 0,
            block_ok_rate: 0.0,
            occupancy: -1.0,
            structure_only: false,
            sig: CarrierSig::default(),
        }
    }
}

impl BearerDemod {
    /// A demodulator at `fs` samples per second for bearers of `sym_rate`; `None` when the rate is too low
    /// or no bearer has that symbol rate.
    pub fn new(fs: f64, sym_rate: i32) -> Option<Self> {
        if !fs.is_finite() || fs < 2.2 * f64::from(sym_rate) || sym_rate <= 0 {
            return None;
        }
        let cand: Vec<usize> = (0..BEARERS.len())
            .filter(|&i| BEARERS[i].sym_rate == sym_rate)
            .collect();
        let alpha = cand.last().map(|&i| BEARERS[i].rolloff)?;
        let sps = fs / f64::from(sym_rate);
        let h = (10.0 * sps / 2.0).ceil() as i64;
        let l = (2 * h + 1) as usize;
        let mut mf: Vec<f64> = (0..l)
            .map(|i| rrc((i as i64 - h) as f64 / sps, alpha))
            .collect();
        let norm = mf.iter().map(|v| v * v).sum::<f64>().sqrt();
        mf.iter_mut().for_each(|v| *v /= norm);
        let mut d = BearerDemod {
            fs,
            sym_rate,
            sps,
            sps_nom: sps,
            sps_est: sps,
            mf: mf.into_iter().map(|v| v as f32).collect(),
            hist: Vec::new(),
            y: Vec::new(),
            y_base: 0,
            st: DemodStatus::default(),
            lines: Vec::new(),
            decode_all: true,
            force: None,
            cand,
            locked: false,
            mix_hz: 0.0,
            mix_phase: 0.0,
            frame_start: 0.0,
            f_cyc: 0.0,
            bearer_idx: 0,
            decided: None,
            misses: 0,
            ok_run: 0,
            cycles_since_ok: 0,
            ok_ema: 0.0,
            occ_ema: -1.0,
            layout: FrameLayout::default(),
            layout_for: None,
            next_rate: [-1; 16],
            next_mod: [false; 16],
            next_valid: false,
            sync_run: 0,
            big_slope: None,
            dec: TurboDecoder::default(),
            fft: None,
            planner: FftPlanner::new(),
        };
        d.reset();
        Some(d)
    }

    pub fn sym_rate(&self) -> i32 {
        self.sym_rate
    }

    pub fn status(&self) -> &DemodStatus {
        &self.st
    }

    /// The plain-language lines of the broadcast PDUs decoded since the last call.
    pub fn take_lines(&mut self) -> Vec<String> {
        std::mem::take(&mut self.lines)
    }

    /// Decode every FEC block (default) or only the first of each frame.
    pub fn set_decode_all(&mut self, on: bool) {
        self.decode_all = on;
    }

    /// Demodulate only this bearer (an index into `BEARERS` with this symbol rate), or any.
    pub fn set_force_bearer(&mut self, idx: Option<usize>) {
        self.force = idx.filter(|&i| self.cand.contains(&i));
        if let Some(i) = self.force {
            self.bearer_idx = i;
            self.decided = Some(i);
        } else {
            self.decided = None;
        }
    }

    /// Restart acquisition; with `keep_counts`, the counts and the signalling heard so far stay.
    pub fn restart(&mut self, keep_counts: bool) {
        let keep = std::mem::take(&mut self.st);
        self.reset();
        if keep_counts {
            self.st = keep;
            self.st.state = 0;
        }
    }

    pub fn reset(&mut self) {
        self.y.clear();
        self.y_base = 0;
        self.hist.clear();
        self.hist
            .resize(self.mf.len().saturating_sub(1), Complex32::default());
        self.locked = false;
        self.decided = self.force;
        self.misses = 0;
        self.ok_run = 0;
        self.frame_start = 0.0;
        self.f_cyc = 0.0;
        self.bearer_idx = self.force.unwrap_or(self.cand[0]);
        self.ok_ema = 0.0;
        self.occ_ema = -1.0;
        self.mix_hz = 0.0;
        self.mix_phase = 0.0;
        self.next_valid = false;
        self.next_rate = [-1; 16];
        self.next_mod = [false; 16];
        self.st = DemodStatus::default();
        self.layout_for = None;
        self.lines.clear();
        self.sync_run = 0;
        self.big_slope = None;
        self.cycles_since_ok = 0;
        self.sps_est = self.sps_nom;
    }

    pub(super) fn at(&self, t: f64) -> Complex32 {
        let r = t - self.y_base as f64;
        if !r.is_finite() {
            return Complex32::default();
        }
        let i = r.floor() as i64;
        if i < 1 || i + 2 >= self.y.len() as i64 {
            return Complex32::default();
        }
        let i = i as usize;
        cube(&self.y[i - 1..i + 3], (r - i as f64) as f32)
    }

    pub(super) fn drop_samples(&mut self, n: i64) {
        let n = n.min(self.y.len() as i64 - 8);
        if n <= 0 {
            return;
        }
        self.y.drain(..n as usize);
        self.y_base += n;
    }

    pub(super) fn max_frame(&self) -> usize {
        self.cand.iter().map(|&c| BEARERS[c].mos).max().unwrap_or(0)
    }

    /// The `y` length the next step needs (search or one frame).
    pub(super) fn needed(&self) -> i64 {
        if self.locked {
            let b = &BEARERS[self.bearer_idx];
            let t = self.frame_start + self.sps_est * (b.mos as f64 + 12.0) + 4.0;
            (t.ceil() as i64 - self.y_base).max(1)
        } else {
            (2.2 * self.max_frame() as f64 * self.sps).ceil() as i64
        }
    }

    /// Feed channel samples at `fs`.
    pub fn feed(&mut self, x: &[Complex32]) {
        let l = self.mf.len();
        let mut i = 0;
        while i < x.len() {
            let need = self.needed();
            let have = self.y.len() as i64;
            let take = if need > have {
                ((need - have) as usize).min(x.len() - i)
            } else {
                0
            };
            for &v in &x[i..i + take] {
                let v = if v.re.is_finite() && v.im.is_finite() {
                    v
                } else {
                    Complex32::default()
                };
                self.hist.push(v * rot(self.mix_phase));
                self.mix_phase -= 2.0 * PI * self.mix_hz / self.fs;
                if self.mix_phase < -PI {
                    self.mix_phase += 2.0 * PI;
                } else if self.mix_phase > PI {
                    self.mix_phase -= 2.0 * PI;
                }
                let h = &self.hist[self.hist.len() - l..];
                let mut acc = Complex32::default();
                for (k, &t) in self.mf.iter().enumerate() {
                    acc += h[l - 1 - k] * t;
                }
                self.y.push(acc);
                if self.hist.len() > 4 * l + 4096 {
                    self.hist.drain(..self.hist.len() - (l - 1));
                }
            }
            i += take;
            // run every step that has its samples
            let mut guard = 0;
            while (self.y.len() as i64) >= self.needed() && guard < 64 {
                guard += 1;
                if self.locked {
                    self.process_frame();
                } else {
                    self.search();
                }
            }
            if guard >= 64 {
                // cannot happen: every step consumes; keep memory bounded anyway
                let n = self.y.len() as i64 - 8;
                self.drop_samples(n);
            }
        }
        let cap = (20.0 * self.sps_nom * 13440.0) as usize;
        if self.y.len() > cap {
            let n = self.y.len() as i64 - (4.0 * self.sps_nom * 13440.0) as i64;
            self.drop_samples(n);
        }
    }

    pub(super) fn plan_fft(&mut self, n: usize) -> Arc<dyn Fft<f32>> {
        match &self.fft {
            Some((m, f)) if *m == n => f.clone(),
            _ => {
                let f = self.planner.plan_fft_forward(n);
                self.fft = Some((n, f.clone()));
                f
            }
        }
    }

    // ---------- search ----------
    pub(super) fn search(&mut self) {
        let frame_sym = self.max_frame();
        let sps = self.sps;
        let os = 4usize;
        let tt = sps / os as f64;
        let zn = ((2.2 * frame_sym as f64 + 8.0) * os as f64) as usize;
        let z: Vec<Complex32> = (0..zn)
            .map(|i| self.at(self.y_base as f64 + 8.0 + tt * i as f64))
            .collect();
        let power = z.iter().map(|v| f64::from(v.norm_sqr())).sum::<f64>() / zn as f64;
        let mut dps: Vec<(usize, usize)> = Vec::new();
        for &c in &self.cand {
            let b = &BEARERS[c];
            if !dps.contains(&(b.ds, b.ps)) {
                dps.push((b.ds, b.ps));
            }
        }
        let (mut best_met, mut best_f, mut best_start) = (0.0f64, 0.0f64, 0.0f64);
        let mut best_dp: Option<(usize, usize)> = None;
        // two windows half a frame apart: one has at least 3/4 of its pilots in the same frame
        for w in 0..2 {
            let w_start = if w == 0 { 0 } else { (frame_sym / 2) * os };
            for &(ds, ps) in &dps {
                let l = ds + 1;
                let k = ps;
                let mut n = 256;
                while n < 2 * k {
                    n *= 2;
                }
                let fft = self.plan_fft(n);
                let mut buf = vec![Complex32::default(); n];
                for tau in 0..l * os {
                    buf.fill(Complex32::default());
                    let mut count = 0;
                    for (kk, b) in buf.iter_mut().enumerate().take(k) {
                        let idx = w_start + tau + kk * l * os;
                        if idx >= zn {
                            break;
                        }
                        *b = z[idx];
                        count += 1;
                    }
                    if count < k * 3 / 4 {
                        continue;
                    }
                    fft.process(&mut buf);
                    let (mut peak, mut peak_bin, mut sum) = (0f32, 0usize, 0f64);
                    for (i, v) in buf.iter().enumerate() {
                        let m = v.norm_sqr();
                        sum += f64::from(m);
                        if m > peak {
                            peak = m;
                            peak_bin = i;
                        }
                    }
                    let met = f64::from(peak) / (sum / n as f64 + 1e-20);
                    if met > best_met {
                        best_met = met;
                        best_dp = Some((ds, ps));
                        let fb = if peak_bin > n / 2 {
                            peak_bin as f64 - n as f64
                        } else {
                            peak_bin as f64
                        };
                        best_f = fb / n as f64 / l as f64;
                        best_start = (w_start + tau) as f64 / os as f64;
                    }
                }
            }
        }
        let Some((best_ds, best_ps)) = best_dp.filter(|_| best_met >= 14.0) else {
            self.drop_samples((frame_sym as f64 * sps) as i64);
            return;
        };
        // frame start: pilot #0 at start + uw + ds; resolve the alias of the comb with the unique word
        let l = best_ds + 1;
        let aliases = 4i32;
        let (mut best_uw, mut best_s, mut best_fa) = (0f64, 0f64, 0f64);
        let mut best_w: Option<usize> = None;
        let span = (frame_sym / l) as i64 + 2;
        for nn in -span..span {
            let s = best_start + (nn * l as i64) as f64 - (40 + best_ds) as f64;
            if s < 2.0 {
                continue;
            }
            let s4 = s * os as f64;
            if s4 + 40.0 * os as f64 + 2.0 >= zn as f64 {
                continue;
            }
            let base = s4.round() as usize;
            for m in -aliases..=aliases {
                let fa = best_f + f64::from(m) / l as f64;
                let r: Vec<Complex32> = (0..40)
                    .map(|k| {
                        let v = z[base + k * os];
                        v * rot(-2.0 * PI * fa * k as f64)
                    })
                    .collect();
                for (wi, &word) in UW.iter().enumerate() {
                    let (mut re, mut im) = (0f64, 0f64);
                    for (k, v) in r.iter().enumerate() {
                        let sgn = if (word >> (39 - k)) & 1 == 1 {
                            1.0
                        } else {
                            -1.0
                        };
                        re += sgn * f64::from(v.re);
                        im += sgn * f64::from(v.im);
                    }
                    let met = re * re + im * im;
                    if met > best_uw {
                        best_uw = met;
                        best_s = s;
                        best_fa = fa;
                        best_w = Some(wi);
                    }
                }
            }
        }
        let norm_uw = best_uw / (40.0 * power + 1e-20);
        if best_w.is_none() || norm_uw < 16.0 {
            self.drop_samples((frame_sym as f64 * sps * 0.5) as i64);
            return;
        }
        let Some(chosen) = self
            .cand
            .iter()
            .copied()
            .find(|&c| BEARERS[c].ds == best_ds && BEARERS[c].ps == best_ps)
        else {
            self.drop_samples((frame_sym as f64 * sps * 0.5) as i64);
            return;
        };
        if best_fa.abs() > 0.03 {
            // a large offset: move the carrier to 0 Hz ahead of the matched filter and search again
            self.mix_hz += best_fa * f64::from(self.sym_rate);
            let n = self.y.len() as i64;
            self.y_base += n;
            self.y.clear();
            return;
        }
        self.frame_start = self.y_base as f64 + 8.0 + tt * best_s * os as f64;
        self.f_cyc = best_fa;
        self.sps_est = sps;
        self.bearer_idx = self.force.unwrap_or(chosen);
        self.locked = true;
        self.misses = 0;
        self.ok_run = 0;
        self.sync_run = 0;
        let n = (self.frame_start - self.y_base as f64 - 16.0).max(0.0) as i64;
        self.drop_samples(n);
    }

    pub(super) fn advance(&mut self, mos: usize, dt_sym: f64) {
        self.frame_start += self.sps_est * mos as f64 + dt_sym * self.sps_est * 0.6;
        let n = (self.frame_start - self.y_base as f64 - 16.0).max(0.0) as i64;
        self.drop_samples(n);
    }

    pub(super) fn same_structure(&self, a: &Bearer, b: &Bearer) -> bool {
        a.ds == b.ds && a.ps == b.ps
    }
}
