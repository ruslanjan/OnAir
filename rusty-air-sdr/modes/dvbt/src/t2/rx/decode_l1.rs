// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl T2Demod {
    // ------------------------------------------------------------------ frames
    pub(super) fn sym_start(&self, anchor: f64, s: usize) -> f64 {
        anchor
            + P1_LEN as f64 * (1.0 + self.sro)
            + (s * (self.n + self.g)) as f64 * (1.0 + self.sro)
    }

    pub(super) fn detect_gi(&mut self, anchor: f64) -> Option<bool> {
        let n = self.n;
        let first = self.sym_start(anchor, 0) as i64;
        let need = first + 3 * (n + n / 4) as i64 + n as i64 + 16;
        if self.end() < need {
            return None;
        }
        // the radio's DC spike correlates at every lag and favours the longest guard: take the mean out (on a
        // partial band the spike is inside the few MHz seen, and stronger against them)
        let dc = if self.narrow.is_some() {
            let len = 3 * (n + n / 4) + n;
            let sum: Complex32 = (0..len as i64).map(|i| self.at(first + i)).sum();
            sum / len as f32
        } else {
            Complex32::new(0.0, 0.0)
        };
        let mut best = (0f64, 0u8);
        let mut second = 0f64;
        for gi in 0..NUM_GI as u8 {
            let g = guard_samples(n, gi);
            let mut acc = 0.0;
            for k in 0..3 {
                let s = first + (k * (n + g)) as i64;
                let (mut cr, mut ci, mut e) = (0f64, 0f64, 0f64);
                for i in 0..g as i64 {
                    let a = self.at(s + i) - dc;
                    let b = self.at(s + i + n as i64) - dc;
                    cr += (a.re * b.re + a.im * b.im) as f64;
                    ci += (a.im * b.re - a.re * b.im) as f64;
                    e += 0.5 * (a.norm_sqr() + b.norm_sqr()) as f64;
                }
                acc += if e > 0.0 {
                    (cr * cr + ci * ci).sqrt() / e
                } else {
                    0.0
                };
            }
            let sc = acc / 3.0;
            if sc > best.0 {
                second = best.0;
                best = (sc, gi);
            } else if sc > second {
                second = sc;
            }
        }
        if best.0 < 0.25 {
            return Some(false);
        }
        self.gi = Some(best.1);
        self.g = guard_samples(n, best.1);
        Some(true)
    }

    /// Process the frame of the P1 at `anchor` once its samples are in. Returns false when more samples are needed.
    pub(super) fn frame(&mut self, anchor: f64) -> bool {
        if self.narrow.is_some() && self.gi_checked != Some(anchor) {
            // partial band: every frame must show OFDM symbols after its P1
            self.gi = None;
        }
        if self.gi.is_none() {
            match self.detect_gi(anchor) {
                None => return false,
                Some(false) => {
                    self.note = "no guard interval found".into();
                    self.cp_frames = 0;
                    self.gi_checked = Some(anchor);
                    self.phase = Phase::Search;
                    return true;
                }
                Some(true) => {
                    if self.narrow.is_some() {
                        self.cp_frames += 1;
                        self.gi_seen = self.gi;
                        self.gi_checked = Some(anchor);
                    }
                }
            }
        }
        let n = self.n;
        let sym = n + self.g;
        // the P2 symbols first (L1), then the whole frame
        let p2_end = self.sym_start(anchor, self.n_p2) as i64 + sym as i64 + 64;
        if self.end() < p2_end {
            return false;
        }
        let syms_known = self.frame_syms;
        if syms_known > 0 {
            let fe = self.sym_start(anchor, syms_known) as i64 + 64;
            if self.end() < fe {
                return false;
            }
        }
        let ok = match self.decode_frame(anchor) {
            None => return false,
            Some(v) => v,
        };
        if ok {
            self.l1_ok += 1;
        } else {
            self.l1_failed += 1;
        }
        if !ok {
            self.l1_fails += 1;
            if self.l1_fails >= 4 {
                self.lose("L1 not decoded");
                self.gi = None;
                self.frame_syms = 0;
                self.l1_fails = 0;
                self.phase = Phase::Search;
                return true;
            }
            if self.frame_syms == 0 {
                self.phase = Phase::Search;
                return true;
            }
        } else {
            self.l1_fails = 0;
        }
        if self.frame_syms > 0 {
            let next = anchor + self.frame_len() as f64 * (1.0 + self.sro);
            self.phase = Phase::Expect(next);
        } else {
            self.phase = Phase::Search;
        }
        true
    }

    /// FFT of the symbol starting at `start` (derotated by the carrier offset), carriers 0..k into `y`.
    pub(super) fn symbol(
        &mut self,
        start: f64,
        k: usize,
        shift: i64,
        y: &mut Vec<Complex32>,
        work: &mut Vec<Complex32>,
    ) {
        let n = self.n;
        let back = (self.g / 4).min(24);
        let w0 = start.round() as i64 + self.g as i64 - back as i64;
        work.clear();
        let lo = w0 - self.base;
        if lo >= 0 && (lo as usize) + n <= self.buf.len() {
            work.extend_from_slice(&self.buf[lo as usize..lo as usize + n]);
        } else {
            work.extend((0..n as i64).map(|i| self.at(w0 + i)));
        }
        let w = -2.0 * PI * self.cfo / self.fs;
        let ph0 = (w * w0 as f64) % (2.0 * PI);
        rotate(work, ph0, w);
        for v in work.iter_mut() {
            if !(v.re.is_finite() && v.im.is_finite()) {
                *v = Complex32::new(0.0, 0.0);
            }
        }
        if let Some(f) = self.fft.as_mut() {
            f.forward(work);
        }
        let kc = ((k - 1) / 2) as i64;
        let ni = n as i64;
        y.clear();
        y.extend((0..k as i64).map(|kk| work[((kk - kc + shift).rem_euclid(ni)) as usize]));
        // the window starts at a whole sample: take the fraction out as a phase slope, so that the timing of the
        // symbols stays continuous under a clock offset (whole-sample steps would upset the time interpolation)
        let frac = start - start.round();
        if frac.is_finite() && frac != 0.0 {
            let d = TIMING_SIGN * 2.0 * PI * frac / n as f64;
            rotate(y, d * (shift - kc) as f64, d);
        }
    }

    /// The fine carrier offset from the cyclic prefixes of `count` symbols.
    pub(super) fn fine_cfo(&self, anchor: f64, count: usize) -> Option<f64> {
        let n = self.n;
        let g = self.g;
        let skip = g / 4;
        let (mut cr, mut ci) = (0f64, 0f64);
        for s in 0..count {
            let st = self.sym_start(anchor, s).round() as i64;
            for i in skip as i64..g as i64 {
                let a = self.at(st + i);
                let b = self.at(st + i + n as i64);
                cr += (a.re * b.re + a.im * b.im) as f64;
                ci += (a.im * b.re - a.re * b.im) as f64;
            }
        }
        if cr == 0.0 && ci == 0.0 {
            return None;
        }
        // arg = -2 pi f N / fs, taken modulo the carrier spacing around the estimate
        let df = self.fs / n as f64;
        let f_cp = -ci.atan2(cr) * self.fs / (2.0 * PI * n as f64);
        let k = ((self.cfo - f_cp) / df).round();
        Some(f_cp + k * df)
    }

    /// None: the frame's samples are not all in yet.
    pub(super) fn decode_frame(&mut self, anchor: f64) -> Option<bool> {
        let n_p2 = self.n_p2;
        // the carrier offset from the P2 symbols' prefixes (the data symbols' too once the frame length is known)
        let cnt = if self.frame_syms > 0 {
            self.frame_syms
        } else {
            n_p2.max(1)
        };
        if let Some(f) = self.fine_cfo(anchor, cnt.min(64)) {
            self.cfo = if self.frames == 0 || self.level < 2 {
                f
            } else {
                self.cfo + 0.5 * (f - self.cfo)
            };
        }
        let Some(m) = fft_mode(self.fft_code) else {
            return Some(false);
        };
        let gi = self.gi.unwrap_or(0);
        // L1: the P2 symbols, normal carriers first (and extended when the mode has them)
        let exts: &[bool] = if m.k_ext > 0 {
            &[false, true]
        } else {
            &[false]
        };
        let mut decoded = None;
        let known_ext = self.pre.as_ref().map(|p| p.bwt_ext != 0);
        for &ext in exts {
            if known_ext.is_some_and(|e| e != ext) {
                continue;
            }
            if let Some(r) = self.decode_l1(anchor, ext, gi) {
                decoded = Some(r);
                break;
            }
        }
        let Some((pre, post, p2_cells, p2_n0, shift)) = decoded else {
            self.note = "L1-pre not decoded".into();
            return Some(false);
        };
        // the pilot map of the frame
        let pp = pre.pilot_pattern.min(7) as u8;
        let cfg = PilotConfig {
            fft: self.fft_code,
            ext: pre.bwt_ext != 0,
            pp,
            tr: pre.papr == 2 || pre.papr == 3,
            gi: pre.guard_interval as u8,
        };
        if self.pm.as_ref().is_none_or(|p| p.cfg != cfg) {
            self.pm = PilotMap::new(cfg);
        }
        let Some(pm) = self.pm.take() else {
            self.note = "pilot pattern not supported".into();
            return Some(false);
        };
        let syms = n_p2 + pre.num_data_syms as usize;
        self.frame_syms = syms;
        let fe = self.sym_start(anchor, syms) as i64 + 64;
        if self.end() < fe {
            self.pm = Some(pm);
            return None;
        }
        if pre.guard_interval as u8 != gi {
            // L1 says otherwise: believe it from the next frame on
            self.gi = Some(pre.guard_interval as u8);
            self.g = guard_samples(self.n, pre.guard_interval as u8);
        }
        self.level = self.level.max(2);
        self.pre = Some(pre.clone());
        let Some(post) = post else {
            self.pm = Some(pm);
            self.note = "L1-post not decoded".into();
            return Some(true);
        };
        self.post = Some(post.clone());
        self.frames += 1;
        if self.narrow.is_some() {
            // a slice of the channel: the data cells are mostly outside it, the decoders would only burn time. The
            // PLP's settings come from L1-post.
            self.pm = Some(pm);
            let want = self.want_plp;
            let c = post
                .plps
                .iter()
                .find(|p| want.is_none_or(|w| w == p.id) && (p.kind == 1 || p.kind == 2))
                .or_else(|| post.plps.iter().find(|p| p.kind == 1 || p.kind == 2));
            if let Some(c) = c {
                self.plp = Some(PlpFec {
                    short: c.fec_type == 0,
                    rate: c.cod as u8,
                    modulation: c.modulation as u8,
                    rotation: c.rotation != 0,
                });
                self.plp_id = Some(c.id);
            }
            return Some(true);
        }
        let data = self.data_symbols(anchor, &pm, syms, shift);
        self.pm = Some(pm);
        let Some((cells, n0)) = data else {
            return Some(true);
        };
        self.decode_plp(&pre, &post, &p2_cells, &p2_n0, &cells, &n0);
        Some(true)
    }

    /// Channel estimate and equalisation of the P2 symbols; L1-pre and L1-post. Returns the L1, the cells after the
    /// L1 in the P2 symbols (and their noise) and the integer carrier shift.
    #[allow(clippy::type_complexity)]
    pub(super) fn decode_l1(
        &mut self,
        anchor: f64,
        ext: bool,
        gi: u8,
    ) -> Option<(L1Pre, Option<L1Post>, Vec<Complex32>, Vec<f32>, i64)> {
        let pm = PilotMap::new(PilotConfig {
            fft: self.fft_code,
            ext,
            pp: if self.fft_code == 5 { 1 } else { 0 },
            tr: false,
            gi,
        })?;
        let k = pm.k;
        let n_p2 = pm.n_p2;
        let mut types = Vec::new();
        pm.symbol_types(0, n_p2 + 2, &mut types);
        let step = if self.fft_code == 5 { 6 } else { 3 };
        let mut y = Vec::new();
        let mut work = Vec::new();
        // integer offset: the P2 pilots of the first P2 symbol at shifts -3..3
        let st0 = self.sym_start(anchor, 0);
        self.symbol(st0, k, 0, &mut y, &mut work);
        let full = work.clone();
        let kc = ((k - 1) / 2) as i64;
        let ni = self.n as i64;
        let mut best = (0f64, 0i64);
        for sh in -3i64..=3 {
            let get = |kk: usize| full[((kk as i64 - kc + sh).rem_euclid(ni)) as usize];
            let (mut ar, mut ai) = (0f64, 0f64);
            let mut kk = 0;
            while kk + step < k {
                let a = get(kk) * pm.pilot(0, kk, CELL_P2_PILOT);
                let b = get(kk + step) * pm.pilot(0, kk + step, CELL_P2_PILOT);
                let z = a * b.conj();
                ar += z.re as f64;
                ai += z.im as f64;
                kk += step;
            }
            let v = (ar * ar + ai * ai).sqrt();
            if v > best.0 {
                best = (v, sh);
            }
        }
        let shift = best.1;
        // P2 symbols: equalise
        let tau0 = f64::NAN;
        let mut p2sym: Vec<Vec<Complex32>> = Vec::with_capacity(n_p2);
        let mut p2n0: Vec<Vec<f32>> = Vec::with_capacity(n_p2);
        let mut grid = Vec::new();
        let mut h = Vec::new();
        let mut sig_acc = (0f64, 0usize);
        let mut noise_acc = (0f64, 0usize);
        for s in 0..n_p2 {
            let st = self.sym_start(anchor, s);
            self.symbol(st, k, shift, &mut y, &mut work);
            grid.clear();
            let mut kk = 0;
            while kk < k {
                grid.push(y[kk] / pm.pilot(s, kk, CELL_P2_PILOT));
                kk += step;
            }
            // noise: the pilots against the mean of their neighbours (on a partial band only where the radio
            // passes the signal: elsewhere the pilots are nothing and so is their residual)
            let floor = if self.narrow.is_some() {
                let m = grid.iter().map(|v| v.norm_sqr() as f64).sum::<f64>()
                    / grid.len().max(1) as f64;
                0.1 * m
            } else {
                -1.0
            };
            for i in 1..grid.len().saturating_sub(1) {
                if (grid[i].norm_sqr() as f64) < floor {
                    continue;
                }
                let r = grid[i] - (grid[i - 1] + grid[i + 1]) * 0.5;
                noise_acc.0 += r.norm_sqr() as f64;
                noise_acc.1 += 1;
                sig_acc.0 += grid[i].norm_sqr() as f64;
                sig_acc.1 += 1;
            }
            self.interp.run(&grid, step, k, self.n, tau0, &mut h);
            let mut cells = Vec::with_capacity(pm.c_p2);
            let mut gains = Vec::with_capacity(pm.c_p2);
            for kk in 0..k {
                if types[kk] == CELL_DATA {
                    let hh = h[kk];
                    let g2 = hh.norm_sqr().max(1e-12);
                    cells.push(y[kk] * hh.conj() / g2);
                    gains.push(g2);
                }
            }
            // frequency de-interleaving: carrier cell j is logical cell H[j]
            let hs = freq_seq(self.fft_code, cells.len(), s & 1 == 1);
            let mut logical = vec![Complex32::new(0.0, 0.0); cells.len()];
            let mut lg = vec![1f32; cells.len()];
            for (j, &hj) in hs.iter().enumerate().take(cells.len()) {
                if let Some(v) = logical.get_mut(hj as usize) {
                    *v = cells[j];
                    lg[hj as usize] = gains[j];
                }
            }
            p2sym.push(logical);
            p2n0.push(lg);
        }
        // pilot amplitude: P2 pilots are boosted; noise per data cell = sigma^2 of the pilot ratio times the amplitude^2
        let amp = pm.pilot(0, 0, CELL_P2_PILOT).abs() as f64;
        let s2p = if noise_acc.1 > 0 {
            noise_acc.0 / noise_acc.1 as f64 / 1.5
        } else {
            0.1
        };
        let sigma2 = (s2p * amp * amp).max(1e-6);
        let sp = if sig_acc.1 > 0 {
            sig_acc.0 / sig_acc.1 as f64
        } else {
            1.0
        };
        let snr = 10.0 * (sp / s2p.max(1e-12)).log10();
        // on a partial band the cells outside (and on the slope of) the radio's band are erasures
        let erase_below = if self.narrow.is_some() {
            let mut all: Vec<f32> = p2n0.iter().flatten().copied().collect();
            let top = (all.len() - all.len() / 20).min(all.len().saturating_sub(1));
            let (_, v, _) = all.select_nth_unstable_by(top, |a, b| a.total_cmp(b));
            *v * 0.25
        } else {
            0.0
        };
        for v in p2n0.iter_mut() {
            for g in v.iter_mut() {
                *g = if *g < erase_below {
                    1e9
                } else {
                    (sigma2 / 2.0 / *g as f64) as f32
                };
            }
        }
        let c_p2 = pm.c_p2;
        let stream = l1::p2_gather(&p2sym, n_p2, c_p2, 1840, 0);
        let n0s = l1::p2_gather(&p2n0, n_p2, c_p2, 1840, 0);
        let (r, pre) = l1::decode_pre(&stream, &n0s);
        let pre = pre.filter(|_| r.ok)?;
        if (pre.bwt_ext != 0) != ext {
            return None;
        }
        self.snr_db = snr as f32;
        let npost = l1::post_cells(&pre, n_p2);
        let Some(npost) = npost else {
            return Some((pre, None, Vec::new(), Vec::new(), shift));
        };
        let stream = l1::p2_gather(&p2sym, n_p2, c_p2, 1840, npost);
        let n0s = l1::p2_gather(&p2n0, n_p2, c_p2, 1840, npost);
        let fef = pre.s2 & 1 != 0;
        let (_, post) = l1::decode_post(&stream[1840..], &n0s[1840..], &pre, n_p2, fef);
        let rest = stream[1840 + npost..].to_vec();
        let rest_n0 = n0s[1840 + npost..].to_vec();
        Some((pre, post, rest, rest_n0, shift))
    }
}
