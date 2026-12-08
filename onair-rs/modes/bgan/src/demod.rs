// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! BGAN forward-bearer demodulator of one carrier (TS 102 744-2-1 frame structure). The method: comb
//! correlation of the pilots finds timing and the fine frequency, the unique word gives the frame start and
//! subtype, then every frame is demodulated with a pilot-based channel estimate and its FEC blocks are
//! turbo decoded and parsed.

use crate::phy::{BEARERS, Bearer, FrameLayout, TurboDecoder, UW, frame_layout, soft_demap, table};
use crate::sig::{BlockKind, CarrierSig, block_looks_valid, parse_block};
use onair_core::Complex32;
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::Arc;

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
fn cube(p: &[Complex32], f: f32) -> Complex32 {
    let c0 = p[1];
    let c1 = (p[2] - p[0]) * 0.5;
    let c2 = p[0] - p[1] * 2.5 + p[2] * 2.0 - p[3] * 0.5;
    let c3 = (p[3] - p[0]) * 0.5 + (p[1] - p[2]) * 1.5;
    c0 + (c1 + (c2 + c3 * f) * f) * f
}

fn rot(ph: f64) -> Complex32 {
    Complex32::new(ph.cos() as f32, ph.sin() as f32)
}

/// What a demodulator knows.
#[derive(Clone, Debug)]
pub struct DemodStatus {
    /// 0 searching, 1 frame sync (pilots and unique word), 2 signalling decoded.
    pub state: i32,
    /// Index into `BEARERS`, -1 not known.
    pub bearer: i32,
    /// Subtype of the unique word.
    pub subtype: i32,
    pub cfo_hz: f64,
    pub esn0_db: f64,
    pub cn0_dbhz: f64,
    pub frames: u64,
    pub frames_decoded: u64,
    pub frames_lost: u64,
    pub blocks_ok: u64,
    pub blocks_bad: u64,
    pub blocks_empty: u64,
    pub block_ok_rate: f32,
    /// Recent share of non-empty FEC blocks, -1 before any decode.
    pub occupancy: f32,
    /// Frame sync holds but nothing decodes (no published tables, or below the code's limit).
    pub structure_only: bool,
    pub sig: CarrierSig,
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

/// Demodulator of one forward bearer at a given symbol rate.
pub struct BearerDemod {
    fs: f64,
    sym_rate: i32,
    sps: f64,
    sps_nom: f64,
    sps_est: f64,
    mf: Vec<f32>,
    hist: Vec<Complex32>,
    y: Vec<Complex32>,
    y_base: i64,
    st: DemodStatus,
    lines: Vec<String>,
    decode_all: bool,
    force: Option<usize>,
    cand: Vec<usize>,
    locked: bool,
    mix_hz: f64,
    mix_phase: f64,
    frame_start: f64,
    f_cyc: f64,
    bearer_idx: usize,
    decided: Option<usize>,
    misses: u32,
    ok_run: u32,
    cycles_since_ok: u32,
    ok_ema: f32,
    occ_ema: f32,
    layout: FrameLayout,
    layout_for: Option<usize>,
    next_rate: [i32; 16],
    next_mod: [bool; 16],
    next_valid: bool,
    sync_run: u32,
    big_slope: Option<f64>,
    dec: TurboDecoder,
    fft: Option<(usize, Arc<dyn Fft<f32>>)>,
    planner: FftPlanner<f32>,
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

    fn at(&self, t: f64) -> Complex32 {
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

    fn drop_samples(&mut self, n: i64) {
        let n = n.min(self.y.len() as i64 - 8);
        if n <= 0 {
            return;
        }
        self.y.drain(..n as usize);
        self.y_base += n;
    }

    fn max_frame(&self) -> usize {
        self.cand.iter().map(|&c| BEARERS[c].mos).max().unwrap_or(0)
    }

    /// The `y` length the next step needs (search or one frame).
    fn needed(&self) -> i64 {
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

    fn plan_fft(&mut self, n: usize) -> Arc<dyn Fft<f32>> {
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
    fn search(&mut self) {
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

    fn advance(&mut self, mos: usize, dt_sym: f64) {
        self.frame_start += self.sps_est * mos as f64 + dt_sym * self.sps_est * 0.6;
        let n = (self.frame_start - self.y_base as f64 - 16.0).max(0.0) as i64;
        self.drop_samples(n);
    }

    fn same_structure(&self, a: &Bearer, b: &Bearer) -> bool {
        a.ds == b.ds && a.ps == b.ps
    }

    // ---------- one frame ----------
    fn process_frame(&mut self) {
        if self.layout_for != Some(self.bearer_idx) {
            self.layout = frame_layout(&BEARERS[self.bearer_idx]);
            self.layout_for = Some(self.bearer_idx);
        }
        let b0 = BEARERS[self.bearer_idx];
        let mos = b0.mos;
        let frame: Vec<Complex32> = (0..mos)
            .map(|i| self.at(self.frame_start + self.sps_est * i as f64))
            .collect();
        let pp = self.layout.pilot_pos.clone();
        let k = pp.len();
        let l = b0.ds + 1;
        let derot = |f: f64, pos: usize| rot(-2.0 * PI * f * pos as f64);
        // fine frequency: pairwise phase rotation of the pilots
        let pil: Vec<Complex32> = pp
            .iter()
            .map(|&p| frame[p] * derot(self.f_cyc, p))
            .collect();
        let mut acc = Complex32::default();
        for i in 1..k {
            acc += pil[i] * pil[i - 1].conj();
        }
        let df = f64::from(acc.arg()) / (2.0 * PI * l as f64);
        self.f_cyc += if self.st.frames < 4 {
            df * 0.8
        } else {
            df * 0.1
        };
        // and finer: the frequency that maximises the coherent sum of the frame's pilots
        let mut step = 0.25 / mos as f64;
        let coh_at = |f: f64| -> f64 {
            let mut c = Complex32::default();
            for &p in &pp {
                c += frame[p] * derot(f, p);
            }
            f64::from(c.norm())
        };
        for _ in 0..3 {
            let m0 = coh_at(self.f_cyc - step);
            let m1 = coh_at(self.f_cyc);
            let m2 = coh_at(self.f_cyc + step);
            let den = m0 - 2.0 * m1 + m2;
            if den.abs() > 1e-12 {
                self.f_cyc += (0.5 * step * (m0 - m2) / den).clamp(-step, step);
            }
            step *= 0.5;
        }
        if !self.f_cyc.is_finite() {
            self.f_cyc = 0.0;
        }
        let f_cyc = self.f_cyc;
        let pil: Vec<Complex32> = pp.iter().map(|&p| frame[p] * derot(f_cyc, p)).collect();
        let p_c: Complex32 = pil.iter().sum();
        // the unique word: which word, with the channel phase of the pilots
        let th0 = f64::from(p_c.arg());
        let mut best_c = -1e18f64;
        let mut best_word: Option<usize> = None;
        let mut best_zp = b0.uw_zero_is_plus;
        let uw_rot: Vec<Complex32> = (0..40)
            .map(|kk| frame[kk] * rot(-2.0 * PI * f_cyc * kk as f64 - th0))
            .collect();
        for zp in [false, true] {
            // both polarities exist within a pilot structure (33.6 kBd): only those a candidate uses
            let possible = self.cand.iter().any(|&c| {
                self.same_structure(&BEARERS[c], &b0) && BEARERS[c].uw_zero_is_plus == zp
            });
            if !possible {
                continue;
            }
            for (w, &word) in UW.iter().enumerate() {
                let mut c = 0f64;
                for (kk, v) in uw_rot.iter().enumerate() {
                    let bit = (word >> (39 - kk)) & 1 == 1;
                    c += if bit ^ zp { 1.0 } else { -1.0 } * f64::from(v.re);
                }
                if c > best_c {
                    best_c = c;
                    best_word = Some(w);
                    best_zp = zp;
                }
            }
        }
        if let Some(d) = self.decided {
            best_zp = BEARERS[d].uw_zero_is_plus;
        }
        if best_zp != b0.uw_zero_is_plus
            && let Some(c) = self.cand.iter().copied().find(|&c| {
                self.same_structure(&BEARERS[c], &b0) && BEARERS[c].uw_zero_is_plus == best_zp
            })
        {
            self.bearer_idx = c;
        }
        let bp = BEARERS[self.bearer_idx];
        let ampl = f64::from(p_c.norm()) / k as f64;
        let pilot_power = ampl * ampl;
        let uw_score = best_c / (40.0 * ampl + 1e-12);
        let pilot_pwr: f64 = pil.iter().map(|v| f64::from(v.norm_sqr())).sum();
        let pilot_coh =
            f64::from(p_c.norm_sqr()) / (k as f64 * pilot_pwr / k as f64 + 1e-20) / k as f64;
        let got_uw = uw_score > 0.5 && best_word.is_some() && pilot_coh > 0.12;
        let Some(best_word) = best_word.filter(|_| got_uw) else {
            self.misses += 1;
            self.sync_run = 0;
            self.st.frames_lost += 1;
            if self.misses > 4 {
                self.locked = false;
                self.st.state = 0;
                self.st.bearer = -1;
                self.decided = self.force;
            }
            self.advance(mos, 0.0);
            return;
        };
        self.misses = 0;
        self.sync_run = (self.sync_run + 1).min(8);
        // channel estimate: unique word and pilots as references, smoothed
        let mut refs: Vec<(usize, Complex32)> = Vec::with_capacity(k + 40);
        for kk in 0..40 {
            let bit = (UW[best_word] >> (39 - kk)) & 1 == 1;
            let s = if bit ^ bp.uw_zero_is_plus { 1.0 } else { -1.0 };
            refs.push((kk, frame[kk] * derot(f_cyc, kk) * s));
        }
        for i in 0..k {
            refs.push((pp[i], pil[i]));
        }
        // the lower the SNR, the longer the average (fading on GEO is slow)
        let w_sec = if self.st.esn0_db < 5.0 {
            0.012
        } else if self.st.esn0_db < 10.0 {
            0.005
        } else {
            0.002
        };
        let w = ((w_sec * f64::from(self.sym_rate) / l as f64).round() as usize).clamp(1, 32);
        let n = refs.len();
        let smooth: Vec<Complex32> = (0..n)
            .map(|i| {
                let lo = i.saturating_sub(w);
                let hi = (i + w).min(n - 1);
                let s: Complex32 = refs[lo..=hi].iter().map(|r| r.1).sum();
                s / (hi - lo + 1) as f32
            })
            .collect();
        let res: f64 = refs
            .iter()
            .zip(&smooth)
            .map(|(r, s)| f64::from((r.1 - s).norm_sqr()))
            .sum::<f64>()
            / n.max(1) as f64;
        let f1 = 1.0 / (2 * w + 1) as f64;
        let noise_var = (res / (1.0 - f1).max(0.05))
            .max(pilot_power * 1e-5)
            .max(1e-30);
        let es = if pilot_power > noise_var {
            pilot_power
        } else {
            noise_var * 1.01
        };
        let pe = 2.0 * f64::from(bp.uw_axis) * f64::from(bp.uw_axis);
        let esn0 = 10.0 * (es / pe / noise_var).max(1e-6).log10();
        if esn0.is_finite() {
            self.st.esn0_db += 0.2 * (esn0 - self.st.esn0_db);
        }
        self.st.cn0_dbhz = self.st.esn0_db + 10.0 * f64::from(self.sym_rate).log10();
        self.st.cfo_hz = f_cyc * f64::from(self.sym_rate) + self.mix_hz;
        // data symbols, equalised: x = y / h * axis (1 + j)
        let pref = Complex32::new(bp.uw_axis, bp.uw_axis);
        let dp = &self.layout.data_pos;
        let mut eq = Vec::with_capacity(dp.len());
        let mut nv = Vec::with_capacity(dp.len());
        let mut r = 0usize;
        for &pos in dp {
            while r + 1 < n && refs[r + 1].0 < pos {
                r += 1;
            }
            let d = frame[pos] * derot(f_cyc, pos);
            let h = if r + 1 < n && refs[r].0 <= pos && refs[r + 1].0 >= pos {
                let t = (pos - refs[r].0) as f32 / (refs[r + 1].0 - refs[r].0).max(1) as f32;
                smooth[r] * (1.0 - t) + smooth[r + 1] * t
            } else {
                smooth[r.min(n - 1)]
            };
            let g = pref / (h + Complex32::new(1e-9, 0.0));
            let g = if g.re.is_finite() && g.im.is_finite() {
                g
            } else {
                Complex32::default()
            };
            eq.push(d * g);
            nv.push((noise_var * f64::from(g.norm_sqr())) as f32);
        }
        self.st.subtype = best_word as i32;
        // the candidates with this pilot structure, until one decodes; once decided, only that one
        let tries: Vec<usize> = if let Some(f) = self.force {
            vec![f]
        } else if let Some(d) = self.decided {
            vec![d]
        } else {
            self.cand
                .iter()
                .copied()
                .filter(|&c| {
                    let b = &BEARERS[c];
                    self.same_structure(b, &bp)
                        && b.family >= 0
                        && b.uw_zero_is_plus == bp.uw_zero_is_plus
                })
                .collect()
        };
        let mut ok_from: Option<usize> = None;
        for c in tries {
            let b = BEARERS[c];
            if b.family < 0 {
                continue;
            }
            let mut trial = self.st.sig.clone();
            let mut ln = Vec::new();
            let (mut good, mut empties, mut bad) = (0u64, 0u64, 0u64);
            let scale = b.uw_axis / bp.uw_axis;
            let nblk = if self.decode_all { b.blocks } else { 1 };
            for blk in 0..nblk {
                let mut sub = best_word as i32;
                let mut m16 = false;
                if b.outer && self.next_valid && blk < 16 {
                    if self.next_rate[blk] >= 0 {
                        sub = self.next_rate[blk];
                    }
                    if b.dynamic && self.next_mod[blk] {
                        m16 = true;
                    }
                }
                if !b.outer
                    && blk > 0
                    && trial.have_next_code
                    && blk < 16
                    && trial.next_code_rate[blk] >= 0
                {
                    sub = trial.next_code_rate[blk];
                }
                let fam = if b.dynamic && m16 {
                    b.family16
                } else {
                    b.family
                };
                let Some(t) = table(fam, sub) else {
                    bad += 1;
                    continue;
                };
                let m = t.modulation();
                let mut llr = vec![0f32; t.symbols * t.bps];
                for i in 0..t.symbols {
                    let idx = if b.outer {
                        i * b.blocks + blk
                    } else {
                        blk * b.teo + i
                    };
                    if idx >= eq.len() {
                        break;
                    }
                    soft_demap(
                        m,
                        eq[idx] * scale,
                        nv[idx] * scale * scale,
                        &mut llr[i * t.bps..(i + 1) * t.bps],
                    );
                }
                let bytes = self.dec.decode(t, &llr, 8, Some(&block_looks_valid));
                match parse_block(&bytes, &mut trial, &mut ln) {
                    BlockKind::Good => good += 1,
                    BlockKind::Empty => empties += 1,
                    BlockKind::Bad => bad += 1,
                }
            }
            let total = good + empties + bad;
            let ok = good > 0 && bad * 2 <= total;
            if ok || (self.decided == Some(c) && good + empties > 0) {
                ok_from = Some(c);
                self.st.sig = trial;
                for l in ln {
                    if self.lines.len() < 1024 {
                        self.lines.push(l);
                    }
                }
                self.st.blocks_ok += good;
                self.st.blocks_bad += bad;
                self.st.blocks_empty += empties;
                if total > 0 {
                    let occ = good as f32 / total as f32;
                    self.occ_ema = if self.occ_ema < 0.0 {
                        occ
                    } else {
                        self.occ_ema + 0.1 * (occ - self.occ_ema)
                    };
                    self.st.occupancy = self.occ_ema;
                }
                if b.outer && self.st.sig.have_next_code {
                    self.next_valid = true;
                    self.next_rate = self.st.sig.next_code_rate;
                    self.next_mod = self.st.sig.next_code_mod16;
                    self.st.sig.have_next_code = false;
                }
                break;
            } else if self.decided == Some(c) {
                self.st.blocks_bad += bad;
            }
        }
        if let Some(c) = ok_from {
            self.st.frames_decoded += 1;
            self.ok_run += 1;
            if self.decided.is_none() && self.ok_run >= 2 {
                self.decided = Some(c);
            }
            self.bearer_idx = c;
            self.cycles_since_ok = 0;
        } else {
            self.cycles_since_ok += 1;
            if self.decided.is_some() && self.force.is_none() && self.cycles_since_ok > 20 {
                self.decided = None;
                self.ok_run = 0;
            }
        }
        let decoded = ok_from.is_some();
        self.ok_ema += 0.1 * (if decoded { 1.0 } else { 0.0 } - self.ok_ema);
        self.st.block_ok_rate = self.ok_ema;
        self.st.frames += 1;
        self.st.bearer = if self.sync_run >= 3 || self.decided.is_some() {
            self.bearer_idx as i32
        } else {
            -1
        };
        self.st.structure_only = !decoded && self.decided.is_none() && self.cycles_since_ok > 3;
        self.st.state = if decoded || self.decided.is_some() {
            2
        } else if self.sync_run >= 3 {
            1
        } else {
            0
        };
        // timing: pilot energy at +/- half a symbol over the first and last third: the error and the clock rate
        let third = (k / 3).max(4).min(k);
        let sp = if self.st.frames < 6 { 0.5 } else { 0.25 };
        let timing = |from: usize, to: usize| -> f64 {
            let mut e = [0f64; 3];
            for (t, dt) in [-sp, 0.0, sp].iter().enumerate() {
                let mut c = Complex32::default();
                for &p in &pp[from..to] {
                    c += self.at(self.frame_start + self.sps_est * (p as f64 + dt))
                        * derot(f_cyc, p);
                }
                e[t] = f64::from(c.norm());
            }
            let den = e[0] - 2.0 * e[1] + e[2];
            if den.abs() > 1e-12 {
                (0.5 * sp * (e[0] - e[2]) / den).clamp(-sp, sp)
            } else {
                0.0
            }
        };
        let dt_a = timing(0, third);
        let dt_b = timing(k - third, k);
        let span = (pp[k - third + third / 2] as f64 - pp[third / 2] as f64).max(1.0);
        let slope = (dt_b - dt_a) / span;
        let dt_all = timing(0, k);
        let mut dt = dt_all;
        let ppm = slope * 1e6;
        let usable = ppm.abs() > 10.0 && self.st.frames < 20 && esn0 > 3.0;
        // the middle third must sit between the two (a real clock error is a straight line)
        let mid0 = (k - third) / 2;
        let dt_m = timing(mid0, mid0 + third);
        let linear = (dt_m - 0.5 * (dt_a + dt_b)).abs() < 0.3 * (dt_b - dt_a).abs();
        let big = usable && linear && (dt_b - dt_a).abs() > 0.2;
        // the data next to the pilots disturb one frame's slope (most with QPSK at roll-off 0.13): a big
        // clock error is believed only when two frames in a row agree (the C++ took one frame's word)
        let prev = self.big_slope.take();
        let agree = prev.filter(|&p| {
            usable && linear && p * slope > 0.0 && (p / slope) > 0.5 && (p / slope) < 2.0
        });
        if big && prev.is_none() {
            self.big_slope = Some(slope);
        }
        if let Some(p) = agree {
            // a big clock error, early on: take the slope, and the error at the start of the frame
            let slope = 0.5 * (p + slope);
            self.sps_est *= 1.0 + 0.7 * slope.clamp(-80e-6, 80e-6);
            dt = dt_a - pp[third / 2] as f64 * slope;
        } else if big && prev.is_none() {
            // not yet confirmed: half of it, enough to keep the next frame in reach
            self.sps_est *= 1.0 + 0.35 * slope.clamp(-80e-6, 80e-6);
            dt = dt_a - pp[third / 2] as f64 * slope * 0.5;
        } else {
            self.sps_est *= 1.0 + 0.2 * dt_all / mos as f64;
        }
        self.sps_est = self
            .sps_est
            .clamp(self.sps_nom * (1.0 - 120e-6), self.sps_nom * (1.0 + 120e-6));
        if !dt.is_finite() {
            dt = 0.0;
        }
        self.advance(mos, dt);
    }
}
