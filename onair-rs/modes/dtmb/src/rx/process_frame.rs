// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl DtmbCore {
    pub(super) fn adapt_window(&mut self, s: i64, phase: usize) {
        let k = (s - self.base).max(0) as usize;
        self.est_wide
            .estimate(&self.buf[k..], phase, &mut self.raw_w);
        self.clean_w = self.raw_w.clone();
        self.clean_w.clean(self.raw_w.tap_var, 12.0);
        self.have_wide = true;
        if self.clean_w.peak_power <= PEAK_NOISE_RATIO * self.raw_w.tap_var {
            return;
        }
        let lim = (self.clean_w.peak_power * 1e-4).max(12.0 * self.raw_w.tap_var);
        let (mut first, mut last) = (i32::MAX, i32::MIN);
        for (i, v) in self.clean_w.v.iter().enumerate() {
            if v.norm_sqr() > lim {
                let lag = i as i32 - self.clean_w.pre as i32;
                first = first.min(lag);
                last = last.max(lag);
            }
        }
        if first > last {
            return;
        }
        let pre = ((-first + 8 + 7).max(0) / 8 * 8).clamp(8, self.wide_max_pre as i32) as usize;
        let post = ((last + 24 + 15).max(0) / 16 * 16).clamp(32, self.wide_post as i32) as usize;
        if pre > self.window_pre
            || post > self.window_post
            || self.window_pre >= pre + 8
            || self.window_post >= post + 16
        {
            self.window_pre = pre;
            self.window_post = post;
            self.est.set_window(pre, post);
        }
    }

    /// [pos, pos + n) is a zero-filled gap: after the front end the zeros are a constant of one magnitude.
    pub(super) fn silent_at(&self, pos: i64, n: usize) -> bool {
        let x = self.at(pos);
        let (mut mn, mut mx) = (f32::MAX, 0f32);
        for v in x.iter().take(n) {
            let m = v.norm_sqr();
            mn = mn.min(m);
            mx = mx.max(m);
            if mx > mn * 1.02 + 1e-12 {
                return false;
            }
        }
        n > 0 && x.len() >= n
    }

    pub(super) fn relock_span(&self) -> i64 {
        let lh = self.hdr.info().length as i64;
        8 + lh + BODY as i64 + 2 * lh + 512 + self.est.post().max(self.est_wide.post()) as i64
    }

    pub(super) fn erase_frame(&mut self) {
        if let Some(c) = self.chain.as_mut()
            && self.si_ok
        {
            c.skip_frame();
        }
    }

    /// False when more input is needed.
    pub(super) fn process_frame(&mut self) -> bool {
        let hi = self.hdr.info();
        let lh = hi.length;
        let lf = (lh + BODY) as i64;
        if !self.ensure(self.s + lf + self.relock_span()) {
            return false;
        }
        let s2 = self.s + lf;
        let ph_a = self.phase_of(self.fnum);
        let ph_b = self.phase_of(self.fnum + 1);
        self.since_wide += 1;
        if self.since_wide >= 32 {
            self.since_wide = 0;
            self.adapt_window(s2, ph_b);
            self.have_a = false;
        }
        if !self.have_a {
            self.estimate_at(self.s, ph_a, false);
            self.have_a = true;
        }
        self.estimate_at(s2, ph_b, true);
        let good_a = self.clean_a.peak_power > PEAK_NOISE_RATIO * self.raw_a.tap_var;
        let good_b = self.clean_b.peak_power > PEAK_NOISE_RATIO * self.raw_b.tap_var;
        self.loss_avg = 0.95 * self.loss_avg + 0.05 * if good_a && good_b { 0.0 } else { 1.0 };
        self.frames += 1;
        if !good_b && self.silent_at(s2, lh) && self.silent_run < MAX_SILENT_FRAMES {
            self.silent_run += 1;
            self.erase_frame();
            self.have_a = false;
            self.s += lf;
            self.fnum += 1;
            return true;
        }
        self.silent_run = 0;
        if !good_b && self.relock(s2) {
            self.lost_run = 0;
            return true;
        }
        if !good_b {
            self.lost_run += 1;
            self.erase_frame();
            if self.lost_run >= LOST_FRAMES {
                self.lose_lock("no PN header");
                return true;
            }
            self.have_a = false;
            self.s += lf;
            self.fnum += 1;
            return true;
        }
        self.lost_run = 0;
        // samples lost inside this frame: the whole channel moved in this header
        if good_a && (self.clean_b.peak_index - self.clean_a.peak_index).abs() >= 4 {
            let sh = self.clean_b.peak_index - self.clean_a.peak_index;
            let (c1, off) = shape_offset(&self.clean_a, &self.clean_b, sh, 4);
            let (c0, _) = shape_offset(&self.clean_a, &self.clean_b, 0, 0);
            if c1 > 0.8 && off.abs() < 1.0 && c0 < 0.5 && self.relock(s2) {
                return true;
            }
        }
        self.timing(lf);
        // ---- the body
        let mut chips_a = [0i8; 945];
        let mut chips_b = [0i8; 945];
        pn_header(self.hdr, ph_a, &mut chips_a);
        pn_header(self.hdr, ph_b, &mut chips_b);
        let ha = if good_a {
            self.clean_a.clone()
        } else {
            self.clean_b.clone()
        };
        let h_amp = (hi.power_ratio / 2.0).sqrt();
        let try_ofdm = !self.si_ok || self.carriers == 3780;
        let try_single = !self.si_ok || self.carriers == 1;
        let body_at = self.s + lh as i64 - ha.pre as i64;
        let k = (body_at - self.base).max(0) as usize;
        if try_ofdm {
            self.eq.run(
                &self.buf[k..],
                &ha,
                &chips_a[..lh],
                &self.clean_b,
                &chips_b[..lh],
                lh,
                h_amp,
                &mut self.bins,
                &mut self.var,
            );
            let bb = body_bins();
            let b = &mut self.body[0];
            for i in 0..SI_SYMBOLS {
                b.si[i] = self.bins[bb.si[i] as usize];
                b.sivar[i] = self.var[bb.si[i] as usize];
            }
            for i in 0..DATA_SYMBOLS {
                b.data[i] = self.bins[bb.data[i] as usize];
                b.dvar[i] = self.var[bb.data[i] as usize];
            }
            normalise(b);
        }
        if try_single {
            self.eq1.run(
                &self.buf[k..],
                &ha,
                &chips_a[..lh],
                &self.clean_b,
                &chips_b[..lh],
                lh,
                h_amp,
                &mut self.sym1,
                &mut self.var1,
            );
            let b = &mut self.body[1];
            b.si.copy_from_slice(&self.sym1[..SI_SYMBOLS]);
            b.sivar.copy_from_slice(&self.var1[..SI_SYMBOLS]);
            b.data.copy_from_slice(&self.sym1[SI_SYMBOLS..]);
            b.dvar.copy_from_slice(&self.var1[SI_SYMBOLS..]);
            normalise(b);
        }
        let act = if self.si_ok && self.carriers == 1 {
            1
        } else {
            0
        };
        // a frame whose decisions are clearly worse than the header noise says gets the larger variance
        if self.si_ok {
            let b = &mut self.body[act];
            self.frame_err = decision_error(self.profile.map, &b.data, 3);
            let vm = b.dvar.iter().map(|&v| v as f64).sum::<f64>() / DATA_SYMBOLS as f64;
            let ratio = self.frame_err / vm.max(1e-9);
            if ratio > 1.5 {
                b.dvar.iter_mut().for_each(|v| *v *= ratio as f32);
            }
        }
        // ---- C/N from the header fit
        {
            let noise = 0.5 * (self.raw_a.noise + self.raw_b.noise) as f64;
            let chan = 0.5 * (self.clean_a.energy + self.clean_b.energy) as f64;
            let cn = if noise > 0.0 {
                10.0 * (chan / noise).max(1e-6).log10()
            } else {
                99.0
            };
            if cn.is_finite() {
                if !self.snr_init {
                    self.snr_pn = cn;
                    self.snr_init = true;
                } else {
                    self.snr_pn += 0.2 * (cn - self.snr_pn);
                }
            }
        }
        self.update_si(try_ofdm, try_single);
        let frames_per_sec = self.sym_rate / lf as f64;
        if !self.si_ok && self.frames >= 200 && self.snr_pn < -15.0 {
            self.lose_lock("signal too weak");
            return true;
        }
        if !self.si_ok && self.snr_pn < 6.0 && self.frames as f64 > 1.5 * frames_per_sec {
            self.lose_lock("no system information");
            return true;
        }
        if !self.si_ok
            && self.snr_pn >= 6.0
            && self.flips < 4
            && self.frames as f64 > 0.4 * frames_per_sec
        {
            self.flip_req = true;
            return false;
        }
        if self.si_ok {
            self.mer_avg += 0.3 * (10.0 * (1.0 / self.frame_err.max(1e-9)).log10() - self.mer_avg);
            if self.chain.is_none() {
                self.chain = Some(FecChain::new(self.profile, self.hdr, self.sym_rate));
                self.since_flush = 0;
            }
            let erase = self.time_jump_run > 0 && self.pending_jump == 0;
            let act_idx = act;
            if let Some(c) = self.chain.as_mut() {
                if erase {
                    c.skip_frame();
                } else {
                    let b = &self.body[act_idx];
                    c.push_frame(&b.data, &b.dvar);
                }
            }
            self.since_flush += 1;
            if self.since_flush >= FLUSH_FRAMES {
                self.since_flush = 0;
                self.flush();
            }
        }
        self.update_cells();
        self.update_cir();
        // ---- carrier offset: the phase of the channel from one header to the next
        if self.clean_a.pre == self.clean_b.pre && self.clean_a.v.len() == self.clean_b.v.len() {
            let mut z = C64::new(0.0, 0.0);
            let (mut ea, mut eb) = (0f64, 0f64);
            for (a, b) in self.clean_a.v.iter().zip(self.clean_b.v.iter()) {
                let (a, b) = (
                    C64::new(a.re as f64, a.im as f64),
                    C64::new(b.re as f64, b.im as f64),
                );
                z += b * a.conj();
                ea += a.norm_sqr();
                eb += b.norm_sqr();
            }
            if z.norm() > 0.0 && z.norm() > 0.7 * (ea * eb).sqrt() {
                let df = z.arg() * self.sym_rate / (2.0 * std::f64::consts::PI * lf as f64);
                self.cfo_hz = (self.cfo_hz + 0.25 * df).clamp(-55000.0, 55000.0);
            }
        }
        // ---- advance
        self.s += lf + self.pending_jump;
        self.fnum += 1;
        if self.pending_jump != 0 {
            self.have_a = false;
        } else {
            std::mem::swap(&mut self.clean_a, &mut self.clean_b);
            std::mem::swap(&mut self.raw_a, &mut self.raw_b);
        }
        self.pending_jump = 0;
        self.drop_before(self.s - 2048);
        true
    }

    /// The frame grid follows its reference path: normally the strongest tap; with two paths of similar strength it sticks to
    /// the one it has, and only a path that has been clearly stronger for a while takes over.
    pub(super) fn timing(&mut self, lf: i64) {
        let cb = &self.clean_b;
        let lt = cb.v.len();
        let frac = |i: usize| -> f64 {
            if i == 0 || i + 1 >= lt {
                return 0.0;
            }
            let (a, b, c) = (
                cb.v[i - 1].norm() as f64,
                cb.v[i].norm() as f64,
                cb.v[i + 1].norm() as f64,
            );
            let den = a - 2.0 * b + c;
            if den.abs() > 1e-12 {
                (0.5 * (a - c) / den).clamp(-0.5, 0.5)
            } else {
                0.0
            }
        };
        let peak_ref = (cb.peak_index + cb.pre as i32).max(0) as usize;
        let mut r = peak_ref;
        if self.frames > 3 && lt > 0 {
            let (mut lp, mut lpw) = (usize::MAX, 0f32);
            for i in cb.pre.saturating_sub(3)..=(cb.pre + 3).min(lt - 1) {
                let pw = cb.v[i].norm_sqr();
                if pw > lpw {
                    lpw = pw;
                    lp = i;
                }
            }
            if lp != usize::MAX && lpw * 2.0 >= cb.peak_power {
                r = lp;
                self.takeover_run = 0;
            } else if lp != usize::MAX && lpw > 12.0 * self.raw_b.tap_var && {
                self.takeover_run += 1;
                self.takeover_run < 16
            } {
                r = lp;
            } else {
                self.takeover_run = 0;
            }
        }
        let e = (r as f64 - cb.pre as f64)
            + if r == peak_ref {
                cb.peak_frac as f64
            } else {
                frac(r)
            };
        let mut j = 0i64;
        if e.abs() >= 1.5 {
            self.time_jump_run += 1;
            if self.time_jump_run >= 3 || e.abs() < 4.0 {
                j = e.round() as i64;
            }
        } else {
            self.time_jump_run = 0;
        }
        let ef = if e.abs() >= 1.5 && j == 0 {
            0.0
        } else {
            e - j as f64
        };
        self.front.shift(0.20 * ef);
        let sp = self.front.spacing() + 0.015 * ef / lf as f64;
        self.front.set_spacing(sp.clamp(-3e-4, 3e-4));
        self.pending_jump = j;
        self.peak_off_us = (e / (self.sym_rate / 1e6)) as f32;
    }

    /// After lost samples the new grid sits a fraction of a symbol off the old sampling instants: the symbols from shortly
    /// before the new header on are taken again at moved instants.
    pub(super) fn regrid(&mut self, new_s: i64, frac: f64) {
        if frac.abs() < 0.02 {
            return;
        }
        let t0 = self.base.max(new_s - 512);
        let k = self.produced() - t0;
        if k as f64 * self.front.ratio() + 64.0 > HISTORY as f64 {
            return;
        }
        self.buf.truncate((t0 - self.base) as usize);
        self.front.shift(-(k as f64) + frac);
        let dph = -2.0 * std::f64::consts::PI * self.cfo_hz / self.sym_rate;
        self.derot_phase = (self.derot_phase - dph * k as f64) % (2.0 * std::f64::consts::PI);
    }
}
