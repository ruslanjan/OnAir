// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Demod {
    /// Feed samples; decoded packets (with their Reed-Solomon result) are appended to `out`.
    pub fn feed(&mut self, x: &[Complex32], out: &mut Vec<([u8; TS_BYTES], bool)>) {
        if !self.ok || x.is_empty() {
            return;
        }
        let mut input: Vec<Complex32>;
        if !self.acq_done {
            self.acq_buf.extend_from_slice(x);
            let mut lg = 8;
            while ((1usize << lg) as f64) < self.fin / 1000.0 {
                lg += 1;
            }
            if self.acq_buf.len() < (1usize << lg) * 24 {
                return;
            }
            input = std::mem::take(&mut self.acq_buf);
            let keep = input.clone();
            self.acq_buf = keep;
            self.acquire_pilot();
        } else {
            input = x.to_vec();
        }
        if self.field_lock || self.pilot_lock {
            self.no_lock_samples = 0;
        } else {
            self.no_lock_samples += input.len() as u64;
            if self.no_lock_samples as f64 > 0.5 * self.fin {
                self.no_lock_samples = 0;
                self.acq_done = false;
            }
        }
        // mirror and mix to the channel centre, into split rows
        let sgn = if self.mirror { -1.0 } else { 1.0 };
        let w = -2.0 * PI * self.shift_hz / self.fin;
        self.in_re.reserve(input.len());
        self.in_im.reserve(input.len());
        for (i, v) in input.iter_mut().enumerate() {
            let mut z = Complex32::new(v.re, sgn * v.im);
            if self.shift_hz != 0.0 {
                if i % 1024 == 0 {
                    self.mix_phase %= 2.0 * PI;
                }
                z *= expj(self.mix_phase);
                self.mix_phase += w;
            }
            self.in_re.push(z.re);
            self.in_im.push(z.im);
        }
        // matched filter and resampler to 2 samples per symbol
        let j = self.j as i64;
        let room = (self.in_base + self.in_re.len() as i64) as f64 - j as f64 - 2.0 - self.pos;
        let n_out = if room > 0.0 {
            (room / self.step).ceil() as usize
        } else {
            0
        };
        let mut dchunk = Vec::with_capacity(n_out);
        let t2 = 2 * self.j;
        for _ in 0..n_out {
            let mut i0 = self.pos.floor() as i64;
            let mut phi = ((self.pos - i0 as f64) * NPH as f64 + 0.5) as usize;
            if phi >= NPH {
                phi = 0;
                i0 += 1;
            }
            let tp = &self.taps[phi * t2..(phi + 1) * t2];
            let b0 = (i0 - self.in_base - j + 1).max(0) as usize;
            let (mut sr, mut si) = ([0f32; 8], [0f32; 8]);
            if b0 + t2 <= self.in_re.len() {
                let pr = &self.in_re[b0..b0 + t2];
                let pi = &self.in_im[b0..b0 + t2];
                let mut it = tp
                    .chunks_exact(8)
                    .zip(pr.chunks_exact(8).zip(pi.chunks_exact(8)));
                for (t, (r, m)) in &mut it {
                    for u in 0..8 {
                        sr[u] += r[u] * t[u];
                        si[u] += m[u] * t[u];
                    }
                }
                let rest = t2 / 8 * 8;
                for k in rest..t2 {
                    sr[0] += pr[k] * tp[k];
                    si[0] += pi[k] * tp[k];
                }
            }
            let hs =
                |a: [f32; 8]| ((a[0] + a[4]) + (a[1] + a[5])) + ((a[2] + a[6]) + (a[3] + a[7]));
            let z = Complex32::new(hs(sr), hs(si));
            self.pos += self.step;
            dchunk.push(self.pll_step(z));
        }
        let keep_from = self.pos.floor() as i64 - j - 1;
        if keep_from > self.in_base {
            let drop = ((keep_from - self.in_base) as usize).min(self.in_re.len());
            self.in_re.drain(..drop);
            self.in_im.drain(..drop);
            self.in_base += drop as i64;
        }
        if dchunk.is_empty() {
            return;
        }
        // DC (the pilot) and gain
        if !self.dc_init {
            let m = dchunk.iter().map(|&v| v as f64).sum::<f64>() / dchunk.len() as f64;
            let p =
                dchunk.iter().map(|&v| (v as f64 - m).powi(2)).sum::<f64>() / dchunk.len() as f64;
            self.dc = m;
            self.pw = p;
            self.dc_init = true;
        }
        let a = 4e-7;
        for ch in dchunk.chunks_mut(64) {
            let dcf = self.dc as f32;
            let g = (4.58 / self.pw.max(1e-12).sqrt()) as f32;
            let (mut sum, mut sumsq) = (0f64, 0f64);
            for v in ch.iter_mut() {
                let c = *v - dcf;
                sum += *v as f64;
                sumsq += (c * c) as f64;
                *v = c * g;
            }
            let n = ch.len() as f64;
            self.dc += a * (sum - n * self.dc);
            self.pw += a * (sumsq - n * self.pw);
        }
        // pilot lock: the filtered carrier on the real axis and strong enough; the loop is narrowed once it holds
        {
            let lvl = self.pw.max(1e-12).sqrt();
            self.pilot_rel = (self.pf.re as f64 / lvl) as f32;
            let lim = if self.tracking { 0.35 } else { 0.5 };
            let good = self.pf.im.abs() < lim * self.pf.re.abs()
                && self.pf.re as f64 > 0.06 * (self.weak_scale as f64).sqrt() * lvl;
            let n_upd = (dchunk.len() / 4) as u64;
            if good {
                self.good_run += n_upd;
                self.bad_run = 0;
            } else {
                self.bad_run += n_upd;
                self.good_run = 0;
            }
            if !self.tracking && self.good_run > 60000 {
                self.tracking = true;
            }
            if self.tracking && self.bad_run > 120000 && !self.acq_pilot {
                self.tracking = false;
            }
            self.pilot_lock = self.tracking && self.good_run > 20000;
        }
        self.d.extend_from_slice(&dchunk);
        self.stage_c(out);
        self.update_tel();
    }

    #[inline]
    pub(super) fn pll_step(&mut self, x: Complex32) -> f32 {
        let z = x * self.ph;
        self.ph *= self.rot;
        let pfa = if self.tracking {
            self.pfa_trk
        } else {
            self.pfa_acq
        };
        self.pf += (z - self.pf) * pfa;
        self.pll_cnt += 1;
        if self.pll_cnt >= 4 {
            self.pll_cnt = 0;
            let e = self.pf.im.atan2(self.pf.re);
            let e = if e.is_finite() {
                e.clamp(-1.2, 1.2)
            } else {
                0.0
            };
            let alpha = if self.tracking {
                (if self.good_run > 600_000 {
                    0.0015
                } else {
                    0.0035
                }) * self.weak_scale
            } else {
                0.035
            };
            let beta = alpha * alpha / 4.0 / if self.tracking { 1.0 } else { 4.0 };
            let xa = alpha * e;
            self.ph *= Complex32::new(1.0 - 0.5 * xa * xa, -xa);
            let xb = beta * e;
            self.omega += xb as f64;
            self.rot *= Complex32::new(1.0 - 0.5 * xb * xb, -xb);
            self.renorm += 1;
            if self.renorm >= 16 {
                self.renorm = 0;
                let n = self.ph.norm();
                self.ph = if n > 0.0 && n.is_finite() {
                    self.ph / n
                } else {
                    Complex32::new(1.0, 0.0)
                };
                let lim = 2.0 * PI * 60e3 / self.fs2;
                self.omega = self.omega.clamp(self.omega0 - lim, self.omega0 + lim);
                if !self.omega.is_finite() {
                    self.omega = self.omega0;
                }
                self.rot = expj(-self.omega);
                if !(self.pf.re.is_finite() && self.pf.im.is_finite()) {
                    self.pf = Complex32::new(0.0, 0.0);
                }
            }
        }
        z.re
    }

    // ------------------------------------------------------------ symbol clock
    #[inline]
    pub(super) fn interp_at(&self, t: f64) -> f32 {
        let i0 = t.floor() as i64;
        let ph = (((t - i0 as f64) * INTERP_PH as f64) as usize).min(INTERP_PH - 1);
        let tp = &self.interp[ph * 2 * INTERP_J..(ph + 1) * 2 * INTERP_J];
        let b = i0 - self.d_base as i64 - INTERP_J as i64 + 1;
        if b < 0 || b as usize + 2 * INTERP_J > self.d.len() {
            return 0.0;
        }
        let base = &self.d[b as usize..b as usize + 2 * INTERP_J];
        let mut s = [0f32; 4];
        for k in (0..2 * INTERP_J).step_by(4) {
            for l in 0..4 {
                s[l] += base[k + l] * tp[k + l];
            }
        }
        (s[0] + s[2]) + (s[1] + s[3])
    }

    pub(super) fn d_end(&self) -> u64 {
        self.d_base + self.d.len() as u64
    }

    pub(super) fn stage_c(&mut self, out: &mut Vec<([u8; TS_BYTES], bool)>) {
        if !self.seg {
            while self.acc_idx + 8 < self.d_end() {
                let k = (self.acc_idx - self.d_base) as usize;
                let c = self.d[k] - self.d[k + 2] - self.d[k + 4] + self.d[k + 6];
                let a = &mut self.acc[(self.acc_idx % SEG_SAMPLES as u64) as usize];
                *a += (c - *a) / 12.0;
                if !a.is_finite() {
                    *a = 0.0;
                }
                self.acc_idx += 1;
                if self.acc_idx - self.last_search >= SEG_SAMPLES as u64 {
                    self.last_search = self.acc_idx;
                    let mut m = 0;
                    for i in 1..SEG_SAMPLES {
                        if self.acc[i] > self.acc[m] {
                            m = i;
                        }
                    }
                    let mut strong = false;
                    if self.acc[m] > 8.0 {
                        self.search_mags.clear();
                        for i in 0..SEG_SAMPLES {
                            let dd = (i as i64 - m as i64).unsigned_abs() as usize;
                            if dd.min(SEG_SAMPLES - dd) > 8 {
                                self.search_mags.push(self.acc[i].abs());
                            }
                        }
                        let mid = self.search_mags.len() / 2;
                        self.search_mags.select_nth_unstable_by(mid, f32::total_cmp);
                        let rms = 1.4826 * self.search_mags[mid];
                        strong = self.acc[m] > 5.0 * rms;
                    }
                    let near = self.last_peak >= 0 && {
                        let dd = (m as i64 - self.last_peak).unsigned_abs() as usize;
                        dd.min(SEG_SAMPLES - dd) <= 1
                    };
                    if strong && near {
                        self.peak_run += 1;
                    } else {
                        self.peak_run = strong as u32;
                    }
                    self.last_peak = if strong { m as i64 } else { -1 };
                    if self.peak_run >= 6 {
                        let a0 = self.acc[(m + SEG_SAMPLES - 1) % SEG_SAMPLES];
                        let a1 = self.acc[m];
                        let a2 = self.acc[(m + 1) % SEG_SAMPLES];
                        let den = a0 - 2.0 * a1 + a2;
                        let delta = if den != 0.0 {
                            0.5 * (a0 - a2) / den
                        } else {
                            0.0
                        };
                        let mut idx = self.acc_idx - 40;
                        let s = SEG_SAMPLES as u64;
                        idx -= (idx % s + s - m as u64) % s;
                        self.tau = idx as f64 + delta.clamp(-1.0, 1.0) as f64;
                        self.rate = 2.0;
                        self.rr = 0.0;
                        self.seg_pos = 0;
                        self.seg_syms.clear();
                        self.low_q = 0;
                        self.seg = true;
                        self.seg_abs = 0;
                        self.raw.clear();
                        self.raw_base = 0;
                        self.field_lock = false;
                        self.fs_misses = 0;
                        self.last_fs_seg = -1;
                        self.pending_start = -1;
                        self.decoder_reset();
                        break;
                    }
                }
            }
            self.trim_d(self.acc_idx.saturating_sub(12000));
        }
        if self.seg {
            let de = self.d_end() as f64;
            let db = self.d_base as f64;
            while self.tau + INTERP_J as f64 + 2.0 < de && self.tau - INTERP_J as f64 - 1.0 >= db {
                if self.seg_pos < 4 {
                    self.tau_sync[self.seg_pos] = self.tau;
                }
                let v = self.interp_at(self.tau);
                self.seg_syms.push(v);
                self.seg_pos += 1;
                self.tau += self.rate;
                if self.seg_pos == SEG_SYMS {
                    self.on_segment(out);
                    self.seg_pos = 0;
                    self.seg_syms.clear();
                    if !self.seg {
                        return;
                    }
                }
            }
            self.trim_d((self.tau.floor() - 1900.0).max(0.0) as u64);
        }
    }

    pub(super) fn trim_d(&mut self, keep_from: u64) {
        if keep_from > self.d_base + 8192 {
            let drop = ((keep_from - self.d_base) as usize).min(self.d.len());
            self.d.drain(..drop);
            self.d_base += drop as u64;
        }
    }

    pub(super) fn on_segment(&mut self, out: &mut Vec<([u8; TS_BYTES], bool)>) {
        const PAT: [f32; 4] = [1.0, -1.0, -1.0, 1.0];
        let mut e = 0f64;
        let mut q = 0f64;
        for jj in 0..4 {
            let ts = self.tau_sync[jj];
            if ts - 0.5 - INTERP_J as f64 - 1.0 < self.d_base as f64 {
                continue;
            }
            e += (PAT[jj] * (self.interp_at(ts + 0.5) - self.interp_at(ts - 0.5))) as f64;
            q += (PAT[jj] * self.seg_syms[jj]) as f64;
        }
        if !e.is_finite() {
            e = 0.0;
        }
        q /= 20.0;
        if q.is_finite() {
            self.sync_q += 0.1 * (q - self.sync_q);
        }
        // a wide loop while the clock offset is found, narrowed step by step (geometrically) over FAST_SEGS segments: the
        // data next to the sync pattern make each measurement noisy, and with a strong echo a wide integrator ends up
        // several ppm off when it is switched to the narrow loop at once
        let g = (self.seg_abs as f64 / FAST_SEGS as f64).min(1.0);
        let kp = 0.12f64.powf(1.0 - g) * 0.003f64.powf(g);
        let ki = 0.01f64.powf(1.0 - g) * 1e-5f64.powf(g);
        self.tau += kp * (e / 16.8);
        self.rr = (self.rr + ki * (e / 16.8) / SEG_SYMS as f64).clamp(-0.01, 0.01);
        self.rate = 2.0 + self.rr;
        // a run of segments with a poor sync pattern loses the lock, unless the field sync still comes on time
        if !(q >= 0.3) && !(self.field_lock && self.fs_misses == 0) {
            self.low_q += 1;
            if self.low_q > 12 {
                self.seg = false;
                self.acc_idx = self.d_end();
                self.last_search = self.acc_idx;
                self.acc.iter_mut().for_each(|v| *v = 0.0);
                self.last_peak = -1;
                self.peak_run = 0;
                self.field_lock = false;
                self.decoder_reset();
                self.tel.lock_losses += 1;
                return;
            }
        } else {
            self.low_q = 0;
        }
        self.raw.extend_from_slice(&self.seg_syms);
        self.seg_abs += 1;
        self.check_field_sync(out);
    }

    pub(super) fn field_sync_at(s: &[f32]) -> Option<u8> {
        let m = s.iter().map(|&v| v as f64).sum::<f64>() / SEG_SYMS as f64;
        let mut err = 0;
        for j in 0..511 {
            err += (((s[4 + j] as f64 - m) >= 0.0) != (PN511[j] != 0)) as u32;
            if err >= 175 {
                return None; // random data gives about 255 +- 11
            }
        }
        let mut e2 = 0;
        for j in 0..63 {
            e2 += (((s[4 + 511 + 63 + j] as f64 - m) >= 0.0) != (PN63[j] != 0)) as u32;
        }
        Some(if e2 < 32 { 1 } else { 2 })
    }
}
