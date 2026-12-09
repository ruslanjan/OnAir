// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl LrptReceiver {
    pub(super) fn symbol(&mut self) {
        let t_ = self.sps_est;
        let rotm = |ph: f64| Complex32::new(ph.cos() as f32, -(ph.sin() as f32));
        let a = self.interp(self.tau) * rotm(self.theta);
        let m = self.interp(self.tau - t_ / 2.0) * rotm(self.theta - self.omega / 2.0);
        let (i, q, e_t) = if self.oqpsk {
            let q1 = self.interp(self.tau + t_ / 2.0) * rotm(self.theta + self.omega / 2.0);
            let (i, q) = (a.re, q1.im);
            (i, q, (self.prev_i - i) * m.re + (self.prev_q - q) * a.im)
        } else {
            let (i, q) = (a.re, a.im);
            (i, q, (self.prev_i - i) * m.re + (self.prev_q - q) * m.im)
        };
        self.prev_i = i;
        self.prev_q = q;
        let mag = 0.5 * (i.abs() + q.abs());
        if self.n_sym == 0 {
            self.amp = mag.max(1e-9);
        }
        if mag.is_finite() {
            self.amp += 0.002 * (mag - self.amp);
        }
        if !self.amp.is_finite() || self.amp < 1e-9 {
            self.amp = 1e-9;
        }
        let (i_n, q_n) = (i / self.amp, q / self.amp);
        let mut e_c = (sgn(i_n) * q_n - sgn(q_n) * i_n).clamp(-1.0, 1.0);
        if !e_c.is_finite() {
            e_c = 0.0;
        }
        self.theta += self.omega + self.alpha * e_c as f64;
        self.omega = (self.omega + self.beta * e_c as f64).clamp(-0.25, 0.25);
        if self.omega.abs() > HAND_OVER {
            self.coarse_hz += self.omega * self.rs / (2.0 * PI);
            if self.line_hold && self.n_sym > (self.rs * LINE_HOLD_SEC) as i64 {
                self.line_hold = false;
            }
            if self.line_hold {
                self.coarse_hz = self
                    .coarse_hz
                    .clamp(self.line_hz - LINE_HOLD, self.line_hz + LINE_HOLD);
            }
            self.set_step();
            self.omega = 0.0;
        }
        if self.theta > PI {
            self.theta -= 2.0 * PI;
        } else if self.theta < -PI {
            self.theta += 2.0 * PI;
        }
        if !self.theta.is_finite() {
            self.theta = 0.0;
        }
        let mut e_tn = (e_t / (self.amp * self.amp)).clamp(-1.0, 1.0);
        if !e_tn.is_finite() {
            e_tn = 0.0;
        }
        if self.hold_sym > 0 {
            self.hold_sym -= 1;
        } else {
            self.tau += self.kp * e_tn as f64;
            self.sps_est += self.ki * e_tn as f64;
        }
        self.tau += t_;
        self.sps_est = self.sps_est.clamp(self.sps * 0.995, self.sps * 1.005);
        self.n_sym += 1;
        if self.n_sym == (self.rs * 0.5) as i64 && !self.narrowed {
            self.loop_gains(0.004);
            self.kp *= 0.25;
            self.ki *= 0.0625;
        }
        let r2 = i_n * i_n + q_n * q_n;
        if r2 > 1e-6 && r2.is_finite() {
            let re4 =
                (i_n * i_n - q_n * q_n) * (i_n * i_n - q_n * q_n) - 4.0 * i_n * i_n * q_n * q_n;
            self.lock_avg += 0.002 * (-re4 / (r2 * r2) - self.lock_avg);
            let dv = (i_n.abs() - 1.0).powi(2) + (q_n.abs() - 1.0).powi(2);
            self.var_avg += 0.002 * (0.5 * dv - self.var_avg);
            let (i2, q2) = (i_n as f64 * i_n as f64, q_n as f64 * q_n as f64);
            self.m2 += 0.002 * (0.5 * (i2 + q2) - self.m2);
            self.m4 += 0.002 * (0.5 * (i2 * i2 + q2 * q2) - self.m4);
        }
        self.soft_pair(sat8(i_n * 40.0), sat8(q_n * 40.0));
    }

    // ---- bit chain
    pub(super) fn soft_pair(&mut self, a: i8, b: i8) {
        if self.inter {
            self.marker_bit(a);
            self.marker_bit(b);
            return;
        }
        self.after_deint(a, b);
    }

    pub(super) fn after_deint(&mut self, a: i8, b: i8) {
        if self.search_lock {
            let (mut x, mut y) = (a, b);
            if self.slip {
                x = self.held_b;
                y = a;
                self.held_b = b;
            }
            self.locked_pair(x, y);
            return;
        }
        self.pairs.push(a);
        self.pairs.push(b);
        self.pairs_since += 1;
        let need = FRAME_SYMS * 2 + 64;
        if self.pairs.len() / 2 > 2 * need {
            let cut = self.pairs.len() - need * 2;
            self.pairs.drain(..cut);
        }
        if self.pairs_since >= 4096 && self.pairs.len() / 2 >= FRAME_SYMS + 64 {
            self.pairs_since = 0;
            self.ambiguity_search();
        }
    }

    pub(super) fn locked_pair(&mut self, x: i8, y: i8) {
        if let Some(r) = self.raw_t {
            let (oa, ob) = xform(r, x as i32, y as i32);
            self.vit_push(oa, ob);
            return;
        }
        let (mut x, mut y) = (x as i32, y as i32);
        if self.diff {
            let ox = diff_soft(x, self.diff_prev_a);
            let oy = -diff_soft(y, self.diff_prev_b);
            self.diff_prev_a = x;
            self.diff_prev_b = y;
            x = ox;
            y = oy;
        }
        let (oa, ob) = xform(self.xt, x, y);
        self.vit_push(oa, ob);
    }

    pub(super) fn marker_bit(&mut self, v: i8) {
        let l = self.mk_ring.len() as i64;
        if l == 0 {
            return;
        }
        self.mk_ring[(self.mk_n % l) as usize] = v;
        self.mk_n += 1;
        if !self.mk_lock {
            if self.mk_n & 1 == 0 && self.mk_n - self.mk_last >= 1600 && self.mk_n >= l {
                self.mk_last = self.mk_n;
                self.marker_search();
            }
            return;
        }
        if self.mk_pair == 0 {
            self.mk_pair_buf = v;
            self.mk_pair = 1;
            return;
        }
        self.mk_pair = 0;
        let (oa, ob) = xform(self.mk_t, self.mk_pair_buf as i32, v as i32);
        self.marker_data(oa.clamp(-127, 127) as i8);
        self.marker_data(ob.clamp(-127, 127) as i8);
    }

    pub(super) fn marker_data(&mut self, v: i8) {
        if self.mk_pos < 8 {
            if (v > 0) != ((MARKER >> (7 - self.mk_pos)) & 1 != 0) {
                self.mk_err += 1;
            }
            self.mk_pos += 1;
            if self.mk_pos == 8 {
                self.mk_bad = if self.mk_err >= 3 {
                    self.mk_bad + 1
                } else {
                    self.mk_bad.saturating_sub(1)
                };
                self.mk_err = 0;
                if self.mk_bad > 10 {
                    self.mk_lock = false;
                    self.mk_bad = 0;
                }
            }
            return;
        }
        self.deint_push(v);
        self.mk_pos += 1;
        if self.mk_pos == MARKER_STRIDE {
            self.mk_pos = 0;
        }
    }

    pub(super) fn marker_search(&mut self) {
        let l = self.mk_ring.len() as i64;
        let start = self.mk_n - l;
        let mut hb = vec![0u8; l as usize];
        let (mut best_score, mut best_w, mut best_t, mut best_off, mut best_p) =
            (-1i32, -1i32, 0usize, 0usize, 0i64);
        for pr in 0..2i64 {
            for t in 0..8 {
                let mut i = 0i64;
                while i + 2 < l {
                    let (oa, ob) = xform(
                        t,
                        self.mk_ring[((start + pr + i) % l) as usize] as i32,
                        self.mk_ring[((start + pr + i + 1) % l) as usize] as i32,
                    );
                    hb[i as usize] = (oa > 0) as u8;
                    hb[i as usize + 1] = (ob > 0) as u8;
                    i += 2;
                }
                for off in (0..MARKER_STRIDE).step_by(2) {
                    let (mut score, mut wt) = (0i32, 0i32);
                    let mut q = off as i64;
                    while q + 8 <= l - 2 {
                        let mut e = 0;
                        for k in 0..8 {
                            e += (hb[(q + k) as usize] != (MARKER >> (7 - k)) & 1) as i32;
                        }
                        score += (e <= 1) as i32;
                        wt += (2 - e).max(0);
                        q += MARKER_STRIDE as i64;
                    }
                    if wt > best_w {
                        best_w = wt;
                        best_score = score;
                        best_t = t;
                        best_off = off;
                        best_p = pr;
                    }
                }
            }
        }
        let periods = ((l - 2) / MARKER_STRIDE as i64) as i32;
        if best_score * 4 < periods * 3 {
            return;
        }
        self.mk_lock = true;
        self.mk_t = best_t;
        self.mk_bad = 0;
        self.mk_err = 0;
        if best_p != 0 {
            self.mk_pair_buf = self.mk_ring[((self.mk_n - 1) % l) as usize];
            self.mk_pair = 1;
        } else {
            self.mk_pair = 0;
        }
        self.mk_pos =
            ((l - 2 * best_p - best_off as i64).rem_euclid(MARKER_STRIDE as i64)) as usize;
        self.deint = vec![0; INTER_BRANCHES * INTER_BRANCHES * INTER_DELAY];
        self.de_j = 0;
        self.de_half = 0;
        self.skip_to_marker = true;
    }

    pub(super) fn deint_push(&mut self, v: i8) {
        if self.skip_to_marker {
            if self.mk_pos == 8 {
                self.skip_to_marker = false;
            } else {
                return;
            }
        }
        let s = self.deint.len() as i64;
        if s == 0 {
            return;
        }
        let per = (INTER_BRANCHES * INTER_DELAY) as i64;
        self.deint[(self.de_j % s) as usize] = v;
        let b = self.de_j % INTER_BRANCHES as i64;
        let src = self.de_j - (INTER_BRANCHES as i64 - 1 - b) * per;
        let out = if src >= 0 {
            self.deint[(src % s) as usize]
        } else {
            0
        };
        self.de_j += 1;
        if self.de_half == 0 {
            self.de_first = out;
            self.de_half = 1;
        } else {
            self.de_half = 0;
            let f = self.de_first;
            self.after_deint(f, out);
        }
    }

    pub(super) fn ambiguity_search(&mut self) {
        let pat = ccsds::encoded_asm();
        let mask = (1u64 << 52) - 1;
        let np = self.pairs.len() / 2;
        let mut pp = vec![0i32; np * 2];
        let mut dd = vec![0i32; np * 2];
        let mut e_at = vec![99u8; np];
        let pairing = |pairs: &[i8], pp: &mut [i32], sl: usize| -> usize {
            let n = np - sl;
            for i in 0..n {
                pp[i * 2] = pairs[i * 2 + sl] as i32;
                pp[i * 2 + 1] = pairs[i * 2 + 1 + sl] as i32;
            }
            n
        };
        let (mut best_score, mut best_sl, mut best_t, mut best_at) =
            (u32::MAX, None, 0usize, 0usize);
        let sls = if self.oqpsk && !self.inter { 2 } else { 1 };
        for sl in 0..sls {
            let n = pairing(&self.pairs, &mut pp, sl);
            for i in 0..n {
                if !self.diff {
                    dd[i * 2] = pp[i * 2];
                    dd[i * 2 + 1] = pp[i * 2 + 1];
                    continue;
                }
                let (pa, pb) = if i > 0 {
                    (pp[i * 2 - 2], pp[i * 2 - 1])
                } else {
                    (0, 0)
                };
                dd[i * 2] = diff_soft(pp[i * 2], pa);
                dd[i * 2 + 1] = -diff_soft(pp[i * 2 + 1], pb);
            }
            for t in 0..8 {
                let mut w = 0u64;
                for i in 0..n {
                    let (oa, ob) = xform(t, dd[i * 2], dd[i * 2 + 1]);
                    w = w << 2 | ((oa > 0) as u64) << 1 | (ob > 0) as u64;
                    if i < 31 {
                        e_at[i] = 99;
                        continue;
                    }
                    let e = ((w ^ pat) & mask).count_ones();
                    e_at[i] = e.min(99) as u8;
                    if e > ASM_ERR || i < FRAME_SYMS + 31 {
                        continue;
                    }
                    let e0 = e_at[i - FRAME_SYMS] as u32;
                    if e0 > ASM_ERR {
                        continue;
                    }
                    let score = e + e0;
                    if score < best_score
                        || (score == best_score && best_sl == Some(sl) && t == best_t)
                    {
                        best_score = score;
                        best_sl = Some(sl);
                        best_t = t;
                        best_at = i;
                    }
                }
            }
        }
        let Some(sl) = best_sl else { return };
        if sl == 1 && self.diff && self.var_avg > 0.16 {
            self.tau += self.sps_est / 2.0;
            self.theta += PI / 2.0;
            if self.theta > PI {
                self.theta -= 2.0 * PI;
            }
            self.pairs.clear();
            self.pairs_since = 0;
            return;
        }
        let n = pairing(&self.pairs, &mut pp, sl);
        self.search_lock = true;
        self.xt = best_t;
        self.slip = sl == 1;
        self.raw_t = if self.diff && sl == 0 {
            raw_transform(best_t)
        } else {
            None
        };
        self.nrzm_prev = 0;
        self.last_asm = self.now();
        self.bad_run = 0;
        self.vit.reset();
        self.sr = 0;
        self.in_frame = false;
        self.frame_lock = false;
        let from = best_at.saturating_sub(31 + FRAME_SYMS + 40).max(1);
        self.diff_prev_a = pp[from * 2 - 2];
        self.diff_prev_b = pp[from * 2 - 1];
        for i in from..n {
            self.locked_pair(pp[i * 2] as i8, pp[i * 2 + 1] as i8);
        }
        self.held_b = *self.pairs.last().unwrap_or(&0);
        self.pairs.clear();
    }

    pub(super) fn vit_push(&mut self, a: i32, b: i32) {
        self.vit.push(a, b);
        let out = std::mem::take(self.vit.out());
        for &bit in &out {
            self.frame_bit(bit);
        }
        let mut out = out;
        out.clear();
        *self.vit.out() = out;
    }

    pub(super) fn frame_bit(&mut self, mut bit: u8) {
        if self.raw_t.is_some() {
            let o = bit ^ self.nrzm_prev;
            self.nrzm_prev = bit;
            bit = o;
        }
        self.sr = self.sr << 1 | bit as u32;
        self.since_frame += 1;
        if self.in_frame {
            let v = bit ^ self.inv as u8;
            let by = &mut self.frame[self.frame_bits >> 3];
            *by = *by << 1 | v;
            self.frame_bits += 1;
            if self.frame_bits == 1020 * 8 {
                self.in_frame = false;
                self.got_frame();
                self.since_frame = 0;
            }
            return;
        }
        let e = (self.sr ^ ccsds::ASM).count_ones();
        let ei = (!self.sr ^ ccsds::ASM).count_ones();
        if self.frame_lock {
            if self.since_frame < 32 {
                return;
            }
            if e.min(ei) <= 10 {
                self.misses = 0;
            } else {
                self.misses += 1;
            }
            if self.misses > 4 {
                self.frame_lock = false;
                self.search_lock = false;
                self.pairs.clear();
                self.pairs_since = 0;
            } else {
                if e.min(ei) <= 10 {
                    self.inv = ei < e;
                }
                self.start_frame();
                self.last_asm = self.now();
                return;
            }
        }
        if e <= 3 || ei <= 3 {
            self.inv = ei < e;
            self.start_frame();
            self.frame_lock = true;
            self.misses = 0;
            self.last_asm = self.now();
        }
    }

    pub(super) fn start_frame(&mut self) {
        self.in_frame = true;
        self.frame_bits = 0;
        self.frame.fill(0);
    }
}
