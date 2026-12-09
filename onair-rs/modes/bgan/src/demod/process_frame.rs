// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl BearerDemod {
    // ---------- one frame ----------
    pub(super) fn process_frame(&mut self) {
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
