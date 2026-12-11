// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Weather fax (radiofax) on USB audio: the decoder, the synthetic test chart and the test transmission. Port of
// core/src/marine/marine_fax.cpp.
//
// Facts used (fldigi src/wefax/wefax.cxx, which follows HAMFAX and ITU-T T.3 / WMO No. 386):
//  - image width = IOC x pi cut to an integer: 576 -> 1809, 288 -> 904
//  - start tone 300 Hz (IOC 576) or 675 Hz (IOC 288), stop tone 450 Hz (5 s), then 10 s of black
//  - black 1500 Hz, white 2300 Hz, carrier 1900 Hz, deviation +-400 Hz
//  - phasing line: white for the first and the last 2.5 % of the line, black in between, then one white line
//
// The decoder: an FM discriminator around 1900 Hz (narrow and wide low pass), running sums of the frequency so the
// mean over any fractional interval costs two look-ups; a tone detector (start / stop tones, 10 Hz bins 200..800
// Hz); a pulse detector that locks the line start and the line period on the phasing lines (least squares, the slant
// comes from it); the picture lines; without start tone and phasing the line period is found by correlating the
// signal with itself one line later and the picture is rolled to its frame.

use super::*;

impl FaxDecoder {
    // ---- running sums

    pub(super) fn integ(&self, c: &[f64], x: f64) -> f64 {
        let y = x + 0.5;
        if !y.is_finite() {
            return *c.last().unwrap_or(&0.0);
        }
        let mut m = y.floor() as i64;
        let mut fr = y - m as f64;
        if m < self.base {
            m = self.base;
            fr = 0.0;
        }
        if m >= self.n_aud {
            return *c.last().unwrap_or(&0.0);
        }
        let i = (m - self.base) as usize;
        match (c.get(i), c.get(i + 1)) {
            (Some(&a), Some(&b)) => a + fr * (b - a),
            _ => *c.last().unwrap_or(&0.0),
        }
    }
    pub(super) fn mean_f(&self, a: f64, b: f64) -> f64 {
        if b - a == 0.0 {
            return self.prev_f;
        }
        (self.integ(&self.cum, b) - self.integ(&self.cum, a)) / (b - a)
    }
    pub(super) fn mean_f2(&self, a: f64, b: f64) -> f64 {
        if b - a == 0.0 {
            return self.prev_f * self.prev_f;
        }
        (self.integ(&self.cum2, b) - self.integ(&self.cum2, a)) / (b - a)
    }

    pub(super) fn trim(&mut self) {
        let keep = (12.0 * self.fs) as usize + 16;
        if self.cum.len() <= 2 * keep {
            return;
        }
        let drop = self.cum.len() - keep;
        self.cum.drain(..drop);
        self.cum2.drain(..drop);
        self.cum_w.drain(..drop);
        self.base += drop as i64;
        let (o1, o2, o3) = (self.cum[0], self.cum2[0], self.cum_w[0]);
        self.cum.iter_mut().for_each(|v| *v -= o1);
        self.cum2.iter_mut().for_each(|v| *v -= o2);
        self.cum_w.iter_mut().for_each(|v| *v -= o3);
    }

    pub(super) fn discriminate(
        fs: f64,
        alpha: f64,
        y: Cplx,
        zp: &mut Cplx,
        ap: &mut f64,
        pf: &mut f64,
    ) -> f64 {
        let pw = y.norm_sqr();
        *ap += (pw - *ap) * alpha;
        let d = y * zp.conj();
        let f = if d.norm() <= 0.002 * *ap || pw < 1e-14 {
            *pf
        } else {
            CENTRE_HZ + d.im.atan2(d.re) * fs / (2.0 * PI)
        };
        *zp = y;
        let f = if f.is_finite() {
            f.clamp(1250.0, 2550.0)
        } else {
            CENTRE_HZ
        };
        *pf = f;
        f
    }

    pub(super) fn block(&mut self, a: &[f32]) {
        let n = self.taps.len();
        for &xin in a {
            let xin = if xin.is_finite() { f64::from(xin) } else { 0.0 };
            let xd = xin - self.dc_x + self.dc_r * self.dc_y;
            self.dc_x = xin;
            self.dc_y = xd;
            let x = xd as f32;
            self.aring[self.a_pos] = x;
            self.a_pos += 1;
            if self.a_pos == self.nw {
                self.a_pos = 0;
            }
            self.osc *= self.rot;
            self.osc_count += 1;
            if self.osc_count >= 4096 {
                self.osc_count = 0;
                self.osc /= self.osc.norm();
            }
            self.dl[self.dl_pos] = self.osc * f64::from(x);
            let (mut y, mut yw) = (Cplx::default(), Cplx::default());
            let mut idx = self.dl_pos;
            for i in 0..n {
                y += self.dl[idx] * self.taps[i];
                yw += self.dl[idx] * self.taps_w[i];
                idx = if idx == 0 { n - 1 } else { idx - 1 };
            }
            self.dl_pos += 1;
            if self.dl_pos == n {
                self.dl_pos = 0;
            }
            let (fs, al) = (self.fs, self.alpha_pow);
            let f = Self::discriminate(
                fs,
                al,
                y,
                &mut self.z_prev,
                &mut self.avg_pow,
                &mut self.prev_f,
            );
            let fw = Self::discriminate(
                fs,
                al,
                yw,
                &mut self.z_prev_w,
                &mut self.avg_pow_w,
                &mut self.prev_fw,
            );
            let (c1, c2, c3) = (
                *self.cum.last().unwrap_or(&0.0),
                *self.cum2.last().unwrap_or(&0.0),
                *self.cum_w.last().unwrap_or(&0.0),
            );
            self.cum.push(c1 + f);
            self.cum2.push(c2 + f * f);
            self.cum_w.push(c3 + fw);
            self.n_aud += 1;
            self.edge_step(f);
        }
        self.trim();
    }

    pub(super) fn edge_step(&mut self, f: f64) {
        self.sm_sum += f - self.sm[self.sm_i];
        self.sm[self.sm_i] = f;
        self.sm_i += 1;
        if self.sm_i == self.sm_l {
            self.sm_i = 0;
        }
        let sl = self.sm_l as i64;
        if self.n_aud < sl {
            return;
        }
        let v = self.sm_sum / self.sm_l as f64;
        let pos = (self.n_aud - 1) as f64 - (self.sm_l - 1) as f64 / 2.0;
        let mid = CENTRE_HZ + self.d_hat;
        let hyst = 120.0;
        if self.n_aud > sl {
            if !self.hi {
                if v > mid && self.prev_sm <= mid {
                    self.up_x = self.prev_pos
                        + (mid - self.prev_sm) / (v - self.prev_sm) * (pos - self.prev_pos);
                }
                if v > mid + hyst {
                    self.hi = true;
                    self.rise_t = self.up_x;
                }
            } else {
                if v < mid && self.prev_sm >= mid {
                    self.dn_x = self.prev_pos
                        + (mid - self.prev_sm) / (v - self.prev_sm) * (pos - self.prev_pos);
                }
                if v < mid - hyst {
                    self.hi = false;
                    if !self.rise_t.is_nan() && !self.dn_x.is_nan() && self.dn_x > self.rise_t {
                        self.on_pulse(0.5 * (self.rise_t + self.dn_x), self.dn_x - self.rise_t);
                    }
                    self.rise_t = f64::NAN;
                }
            }
        }
        self.prev_sm = v;
        self.prev_pos = pos;
    }

    pub(super) fn plausible_spacing(&self, sp: f64) -> bool {
        if self.lpm_set > 0 {
            let pn = self.fs * 60.0 / f64::from(self.lpm_set);
            return (sp - pn).abs() < 0.03 * pn;
        }
        sp > self.fs * 60.0 / 260.0 && sp < self.fs * 60.0 / 55.0
    }

    pub(super) fn on_pulse(&mut self, c: f64, w: f64) {
        if self.st.state == 2 {
            return;
        }
        self.pulses.push_back(Pulse { c, w });
        while self.pulses.len() > 64 {
            self.pulses.pop_front();
        }
        if self.locked {
            return;
        }
        let mut ok = true;
        if let (Some(first), Some(last)) = (self.chain.first(), self.chain.last()) {
            let sp = c - last.c;
            if self.chain.len() == 1 {
                ok = self.plausible_spacing(sp);
            } else {
                let r = (last.c - first.c) / (self.chain.len() - 1) as f64;
                ok = (sp - r).abs() < 0.02 * r;
            }
            if ok {
                let fr = w / sp;
                ok = fr > 0.03 && fr < 0.08;
            }
        }
        if ok {
            self.chain.push(Pulse { c, w });
        } else {
            self.chain = vec![Pulse { c, w }];
        }
        if self.chain.len() >= 6 {
            self.try_lock();
        }
    }

    pub(super) fn try_lock(&mut self) {
        let n = self.chain.len();
        let sp = (self.chain[n - 1].c - self.chain[0].c) / (n - 1) as f64;
        let mut lpm = self.lpm_set;
        if lpm <= 0 {
            let est = 60.0 * self.fs / sp;
            lpm = 0;
            for cand in LPM_CHOICES {
                if (est / f64::from(cand) - 1.0).abs() < 0.03 {
                    lpm = cand;
                }
            }
            if lpm == 0 {
                self.chain.clear();
                return;
            }
        }
        self.st.lpm = lpm;
        self.p_nom = self.fs * 60.0 / f64::from(lpm);
        self.fit_i.clear();
        self.fit_c.clear();
        let mut ws: Vec<f64> = self.chain.iter().map(|p| p.w).collect();
        ws.sort_by(f64::total_cmp);
        let w_med = ws[ws.len() / 2];
        for (i, p) in self.chain.iter().enumerate() {
            if p.w > 0.8 * w_med {
                self.fit_i.push(i as f64);
                self.fit_c.push(p.c);
            }
        }
        self.ph_idx = n as i32;
        self.fail_count = 0;
        self.phasing_pass = n as i32;
        self.levels_seen = false;
        self.chain.clear();
        self.refit();
        self.locked = true;
        if self.st.state != 1 {
            self.st.state = 1;
            if self.ioc_set > 0 {
                self.st.ioc = self.ioc_set;
            }
        }
    }

    pub(super) fn refit(&mut self) {
        let n = self.fit_i.len();
        let (mut si, mut sc, mut sii, mut sic) = (0.0, 0.0, 0.0, 0.0);
        for i in 0..n {
            si += self.fit_i[i];
            sc += self.fit_c[i];
            sii += self.fit_i[i] * self.fit_i[i];
            sic += self.fit_i[i] * self.fit_c[i];
        }
        let mut p = self.p_nom;
        if n >= 3 {
            let nf = n as f64;
            let den = nf * sii - si * si;
            if den > 0.0 {
                p = (nf * sic - si * sc) / den;
            }
            if !((p / self.p_nom - 1.0).abs() <= 0.01) {
                p = self.p_nom;
            }
        }
        self.fit_p = p;
        self.fit_a = if n > 0 { (sc - p * si) / n as f64 } else { 0.0 };
        self.est_ppm = (p / self.p_nom - 1.0) * 1e6;
        self.st.slant_ppm = self.est_ppm + self.manual_ppm;
    }

    pub(super) fn tone_block(&mut self) {
        let nw = self.nw;
        let mut mean = 0.0;
        for i in 0..nw {
            let v = self.aring[(self.a_pos + i) % nw];
            self.xw[i] = v;
            mean += f64::from(v);
        }
        mean /= nw as f64;
        let mut pwr = 0.0;
        for i in 0..nw {
            let v = self.xw[i] - mean as f32;
            pwr += f64::from(v) * f64::from(v);
            self.xw[i] = v * self.hann[i];
        }
        pwr /= nw as f64;
        let mut mag = [0f64; BINS];
        let mut bp = 0;
        for b in 0..BINS {
            let c = &self.ctab[b * nw..(b + 1) * nw];
            let s = &self.stab[b * nw..(b + 1) * nw];
            let (mut re, mut im) = (0f32, 0f32);
            for i in 0..nw {
                re += self.xw[i] * c[i];
                im += self.xw[i] * s[i];
            }
            mag[b] = (f64::from(re) * f64::from(re) + f64::from(im) * f64::from(im)).sqrt();
            if mag[b] > mag[bp] {
                bp = b;
            }
        }
        let mut kind = 0;
        let mut f_tone = 0.0;
        let mut r = 0.0;
        if pwr > 1e-12 && mag[bp] > 0.0 {
            let mut delta = 0.0;
            if bp > 0 && bp < BINS - 1 && mag[bp - 1] > 0.0 && mag[bp + 1] > 0.0 {
                let (l, c0, rr) = (mag[bp - 1].ln(), mag[bp].ln(), mag[bp + 1].ln());
                let den = l - 2.0 * c0 + rr;
                if den < 0.0 {
                    delta = (0.5 * (l - rr) / den).clamp(-0.5, 0.5);
                }
            }
            f_tone = 200.0 + 10.0 * (bp as f64 + delta);
            let dd = delta.abs();
            let g = if dd < 1e-9 {
                1.0
            } else {
                ((PI * dd).sin() / (PI * dd)) / (1.0 - dd * dd)
            };
            let amp = 2.0 * mag[bp] / (self.hann_sum * g);
            r = (0.5 * amp * amp / pwr).min(0.999);
            if r >= 0.35 {
                if (f_tone - 300.0).abs() <= 55.0 {
                    kind = 1;
                } else if (f_tone - 675.0).abs() <= 55.0 {
                    kind = 2;
                } else if (f_tone - 450.0).abs() <= 55.0 {
                    kind = 3;
                }
            }
        }
        if kind != 0 {
            self.st.tone_hz = f_tone;
            self.st.snr_db = 10.0 * (r / (1.001 - r)).log10();
        }
        let win_start = self.n_aud - nw as i64;
        if kind != 0 && kind == self.tone_kind && (f_tone - self.tone_ref_f).abs() < 8.0 {
            self.tone_run += 1;
            self.tone_miss = 0;
            self.tone_fsum += f_tone;
        } else if kind != 0 {
            self.tone_kind = kind;
            self.tone_run = 1;
            self.tone_miss = 0;
            self.tone_onset = win_start;
            self.tone_fsum = f_tone;
            self.tone_ref_f = f_tone;
            self.tone_none = 0;
        } else if self.tone_run > 0 && self.tone_miss < 1 {
            self.tone_miss += 1;
        } else {
            self.tone_run = 0;
            self.tone_kind = 0;
            self.tone_miss = 0;
            self.tone_none += 1;
            if self.tone_none >= 3 {
                self.tone_fired = 0;
            }
        }
        if self.tone_kind != 0 && self.tone_fired != self.tone_kind {
            let need = if self.tone_kind == 3 { 8 } else { 14 };
            if self.tone_run >= need {
                self.tone_fired = self.tone_kind;
                let f_mean = self.tone_fsum / f64::from(self.tone_run);
                if self.tone_kind == 3 {
                    self.on_stop_tone();
                } else {
                    let k = self.tone_kind;
                    self.on_start_tone(k, f_mean - if k == 1 { 300.0 } else { 675.0 });
                }
            }
        }
    }

    pub(super) fn on_start_tone(&mut self, kind: i32, d_measured: f64) {
        if self.st.state == 2 {
            self.truncate_rows();
        }
        self.st.state = 1;
        self.locked = false;
        self.free_from = self.n_aud;
        self.chain.clear();
        self.pulses.clear();
        self.fit_i.clear();
        self.fit_c.clear();
        self.ph_idx = 0;
        self.fail_count = 0;
        self.phasing_pass = 0;
        self.levels_seen = false;
        self.fb_avg = BLACK_HZ;
        self.fw_avg = WHITE_HZ;
        self.d_tone = d_measured.clamp(-80.0, 80.0);
        self.tone_seen = true;
        self.d_hat = self.d_tone;
        self.free_run = false;
        self.free_hits = 0;
        self.st.ioc = if self.ioc_set > 0 {
            self.ioc_set
        } else if kind == 1 {
            576
        } else {
            288
        };
        self.st.lpm = if self.lpm_set > 0 { self.lpm_set } else { 120 };
        self.st.phasing_lines = 0;
    }

    pub(super) fn on_stop_tone(&mut self) {
        if self.st.state == 2 {
            self.truncate_rows();
        }
        self.st.state = 3;
        self.locked = false;
        self.chain.clear();
        self.pulses.clear();
        self.free_run = false;
        self.free_hits = 0;
        self.free_from = self.n_aud;
    }
}
