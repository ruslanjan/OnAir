// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl DvbtDemod {
    pub(super) fn transform(&mut self, s: i64) {
        let n = self.n;
        let w = s + self.g as i64 - self.back as i64;
        let k0 = (w - self.base) as usize;
        let Some(fft) = self.fft.as_mut() else { return };
        self.fbuf.clear();
        self.fbuf.extend_from_slice(&self.buf[k0..k0 + n]);
        let dph = -2.0 * PI * self.eps / n as f64;
        rotate(&mut self.fbuf, self.phase_acc, dph);
        fft.forward(&mut self.fbuf);
        self.y.resize(self.k, Complex32::new(0.0, 0.0));
        let ni = n as i64;
        let b0 = ((self.int_shift - self.kc as i64) % ni + ni) % ni;
        for kk in 0..self.k {
            self.y[kk] = self.fbuf[((b0 + kk as i64) % ni) as usize];
        }
    }

    pub(super) fn integer_search(&mut self) {
        if self.narrow {
            self.narrow_integer_search();
            return;
        }
        let n = self.n as i64;
        let cp = continual_pilots(self.mode);
        if self.int_syms > 0 && self.prev_raw.len() == self.n {
            for sh in -self.int_range..=self.int_range {
                let (mut ar, mut ai, mut mag) = (0f64, 0f64, 0f64);
                for &kk in cp {
                    let idx = ((kk as i64 + sh - self.kc as i64) % n + n) % n;
                    let z = self.fbuf[idx as usize] * self.prev_raw[idx as usize].conj();
                    ar += z.re as f64;
                    ai += z.im as f64;
                    mag += z.norm() as f64;
                }
                if mag > 0.0 {
                    self.int_score[(sh + self.int_range) as usize] +=
                        (ar * ar + ai * ai).sqrt() / mag;
                }
            }
        }
        self.prev_raw.clear();
        self.prev_raw.extend_from_slice(&self.fbuf);
        self.int_syms += 1;
        if self.int_syms >= 12 {
            let mut best = 0;
            for i in 0..self.int_score.len() {
                if self.int_score[i] > self.int_score[best] {
                    best = i;
                }
            }
            let second = self
                .int_score
                .iter()
                .enumerate()
                .filter(|(i, _)| *i != best)
                .map(|(_, &v)| v)
                .fold(0.0, f64::max);
            let bm = self.int_score[best];
            if bm > 0.0 && bm > 1.5 * second {
                self.int_shift = best as i64 - self.int_range;
                self.int_locked = true;
            } else {
                self.int_score.iter_mut().for_each(|v| *v = 0.0);
                self.int_syms = 0;
                if self.abs_sym > 400 {
                    // no pilot structure: not DVB-T after all
                    self.state = 0;
                    self.acq_next = 0;
                }
            }
        }
    }

    pub(super) fn turned(&self, v: Complex32, k: usize) -> Complex32 {
        if self.win_shift == 0 {
            return v;
        }
        let a =
            2.0 * PI * (k as f64 + self.int_shift as f64 - self.kc as f64) * self.win_shift as f64
                / self.n as f64;
        v * Complex32::new(a.cos() as f32, a.sin() as f32)
    }

    pub(super) fn carriers(&mut self, collapsed: bool) {
        let tps_k = tps_carriers(self.mode);
        let cp_k = continual_pilots(self.mode);
        // ---- TPS bit: differential BPSK against the previous symbol, the common turn taken out with the continual pilots
        if self.prev_valid && self.prev_tps.len() == tps_k.len() {
            let mut tr = 0f64;
            let mut ti = 0f64;
            for (i, &c) in cp_k.iter().enumerate() {
                let z = self.y[c as usize] * self.turned(self.prev_cp[i], c as usize).conj();
                tr += z.re as f64;
                ti += z.im as f64;
            }
            let tm = (tr * tr + ti * ti).sqrt();
            let un = if tm > 1e-12 {
                Complex32::new((tr / tm) as f32, (-ti / tm) as f32)
            } else {
                Complex32::new(1.0, 0.0)
            };
            let mut acc = 0f64;
            for (i, &c) in tps_k.iter().enumerate() {
                acc += (self.y[c as usize] * self.turned(self.prev_tps[i], c as usize).conj() * un)
                    .re as f64;
            }
            self.tps_bits.push(if acc < 0.0 { 1 } else { 0 });
        } else {
            self.tps_bits.push(-1);
        }
        self.prev_tps.clear();
        self.prev_tps
            .extend(tps_k.iter().map(|&c| self.y[c as usize]));
        self.prev_cp.clear();
        self.prev_cp
            .extend(cp_k.iter().map(|&c| self.y[c as usize]));
        self.prev_valid = true;
        if self.tps_bits.len() > 4000 {
            self.tps_bits.drain(..2000);
            self.tps_base += 2000;
        }
        if !self.tps_ok {
            self.find_tps();
            if !self.tps_ok {
                return;
            }
        }
        let sym = ((self.abs_sym - self.frame_start) % 68) as usize;
        let frame = (self.frame_ref_idx + ((self.abs_sym - self.frame_ref_abs) / 68) as usize) % 4;
        if !self.narrow {
            self.equalise_and_decode(sym, frame, collapsed);
        }
        if sym == 67 {
            self.verify_frame();
        }
    }

    pub(super) fn find_tps(&mut self) {
        let n = self.tps_bits.len();
        if n < 70 {
            return;
        }
        let from = n.saturating_sub(140);
        for p in from..=n - 70 {
            if self.tps_bits[p + 1] < 0 {
                continue;
            }
            let mut b = [0u8; 68];
            let mut ok = true;
            for i in 0..68 {
                let v = self.tps_bits[p + i];
                if v < 0 && i > 0 {
                    ok = false;
                    break;
                }
                b[i] = v.max(0) as u8;
            }
            if !ok {
                continue;
            }
            if let Some(t) = tps_decode(&b, 0) {
                if t.params.mode != self.mode || t.params.guard != self.gi {
                    continue;
                }
                self.prm = t.params;
                self.frame_start = self.tps_base + p as u64;
                self.frame_ref_abs = self.frame_start;
                self.frame_ref_idx = t.frame;
                self.tps_ok = true;
                self.tps_fail = 0;
                self.tps_ok_frames += 1;
                self.note_cell(&t);
                self.fec.configure(&self.prm);
                return;
            }
        }
    }

    pub(super) fn note_cell(&mut self, t: &Tps) {
        if !t.params.cell_id_length {
            return;
        }
        if t.frame & 1 == 0 {
            self.cell_hi = Some(t.cell_byte);
        } else if let Some(h) = self.cell_hi {
            self.cell_id = Some(((h as u16) << 8) | t.cell_byte as u16);
        }
    }

    pub(super) fn verify_frame(&mut self) {
        // the bits of the frame that just ended
        let end = (self.abs_sym + 1 - self.tps_base) as usize;
        if end < 68 || end > self.tps_bits.len() {
            return;
        }
        let blk: Vec<u8> = self.tps_bits[end - 68..end]
            .iter()
            .map(|&v| v.max(0) as u8)
            .collect();
        match tps_decode(&blk, 2) {
            Some(t) if t.params.mode == self.mode && t.params.guard == self.gi => {
                self.tps_fail = 0;
                self.tps_ok_frames += 1;
                self.frame_ref_abs = self.abs_sym + 1 - 68;
                self.frame_ref_idx = t.frame;
                self.note_cell(&t);
                if !t.params.same_layout(&self.prm) {
                    self.prm = t.params;
                    self.fec.configure(&self.prm);
                    self.held.clear();
                }
                self.prm.cell_id = self.cell_id.unwrap_or(0);
            }
            _ => {
                self.tps_fail += 1;
                self.tps_bad_frames += 1;
                if self.tps_fail >= 4 {
                    self.tps_ok = false;
                    self.state = 0;
                    self.acq_next = 0;
                    self.agree = (9, 9, 0);
                    self.fec.out.push(FecOut::Loss);
                }
            }
        }
    }

    pub(super) fn equalise_and_decode(&mut self, sym: usize, frame: usize, collapsed: bool) {
        let k = self.k;
        let kc = self.kc as f64;
        let cp_k = continual_pilots(self.mode);
        // ---- the window's whole-sample steps out as a phase slope: the carriers' timing stays continuous, and the
        // time interpolation follows a clock offset smoothly
        if self.win_cum != 0 {
            let d = WIN_SIGN * 2.0 * PI * (self.win_cum % self.n as i64) as f64 / self.n as f64;
            rotate(&mut self.y, d * (self.int_shift as f64 - kc), d);
        }
        // ---- common phase against the previous symbol, on the continual pilots (a phase slope chained from symbol
        // to symbol would add up its noise times the carrier index)
        if self.prev_cp_eq.len() == cp_k.len() && !collapsed {
            let (mut ar, mut ai) = (0f64, 0f64);
            for (i, &c) in cp_k.iter().enumerate() {
                let z = self.y[c as usize] * self.prev_cp_eq[i].conj();
                ar += z.re as f64;
                ai += z.im as f64;
            }
            let alpha = ai.atan2(ar);
            if alpha.is_finite() {
                self.cum_a = (self.cum_a + alpha) % (2.0 * PI);
            }
        }
        self.prev_cp_eq.clear();
        self.prev_cp_eq
            .extend(cp_k.iter().map(|&c| self.y[c as usize]));
        // derotate
        let mut y = std::mem::take(&mut self.y);
        rotate(&mut y, -self.cum_a, 0.0);
        // ---- pilot observations of this symbol
        let abs = self.abs_sym;
        let first = 3 * (sym % 4);
        let mut kk = first;
        while kk < k {
            let v = y[kk] / pilot_value(kk);
            let gh = &mut self.grid[kk / 3].obs;
            gh.push_back((abs, v));
            if gh.len() > 6 {
                gh.pop_front();
            }
            kk += 12;
        }
        for &c in cp_k {
            let c = c as usize;
            if c.is_multiple_of(3) && (c < first || !(c - first).is_multiple_of(12)) {
                let v = y[c] / pilot_value(c);
                let gh = &mut self.grid[c / 3].obs;
                gh.push_back((abs, v));
                if gh.len() > 6 {
                    gh.pop_front();
                }
            }
        }
        // noise from the scattered pilots: the middle of three observations four symbols apart against their mean
        {
            let (mut e, mut sp, mut cnt) = (0f64, 0f64, 0usize);
            let mut kk = first;
            while kk < k {
                let o = &self.grid[kk / 3].obs;
                let get = |a: u64| o.iter().find(|x| x.0 == a).map(|x| x.1);
                if abs >= 8
                    && let (Some(a), Some(b), Some(c)) = (get(abs - 8), get(abs - 4), get(abs))
                {
                    let r = b - (a + c) * 0.5;
                    e += r.norm_sqr() as f64;
                    sp += b.norm_sqr() as f64;
                    cnt += 1;
                }
                kk += 12;
            }
            if cnt > 8 {
                // the pilots are boosted by 4/3: observation noise = sigma2 / (16/9); the residual has 1.5 times that
                let s2 = e / cnt as f64 / 1.5 * (16.0 / 9.0);
                let pw = sp / cnt as f64;
                let a = 0.05;
                self.sigma2 += a * (s2.max(1e-9) - self.sigma2);
                self.sig_pow += a * (pw - self.sig_pow);
                self.snr_db = (10.0 * (self.sig_pow / self.sigma2.max(1e-12)).log10()) as f32;
            }
        }
        self.held.push_back(Held { y, abs, sym, frame });
        // the symbol three back has pilots on both sides now
        while self.held.len() > 3 {
            let Some(hs) = self.held.pop_front() else {
                break;
            };
            self.decode_held(hs);
        }
        self.y = vec![Complex32::new(0.0, 0.0); k];
    }

    pub(super) fn decode_held(&mut self, hs: Held) {
        let k = self.k;
        let m = self.grid.len();
        self.grid_now.clear();
        for gi in 0..m {
            let o = &self.grid[gi].obs;
            let mut before: Option<(u64, Complex32)> = None;
            let mut after: Option<(u64, Complex32)> = None;
            for &(a, v) in o.iter() {
                if a <= hs.abs {
                    if before.is_none_or(|b| a >= b.0) {
                        before = Some((a, v));
                    }
                } else if after.is_none_or(|b| a < b.0) {
                    after = Some((a, v));
                }
            }
            let v = match (before, after) {
                (Some((a, va)), Some((b, vb))) => {
                    if a == hs.abs {
                        va
                    } else {
                        let w = (hs.abs - a) as f32 / (b - a) as f32;
                        va + (vb - va) * w
                    }
                }
                (Some((_, v)), None) | (None, Some((_, v))) => v,
                _ => Complex32::new(1.0, 0.0),
            };
            self.grid_now.push(v);
        }
        let tau0 = f64::NAN;
        self.interp
            .run(&self.grid_now, 3, k, self.n, tau0, &mut self.h);
        carrier_roles(self.mode, hs.sym, &mut self.roles);
        self.cells.clear();
        self.n0.clear();
        let s2 = self.sigma2 as f32;
        for kk in 0..k {
            if self.roles[kk] != ROLE_DATA {
                continue;
            }
            let h = self.h[kk];
            let g2 = h.norm_sqr().max(1e-12);
            self.cells.push(hs.y[kk] * h.conj() / g2);
            self.n0.push((s2 / g2).min(1e6));
        }
        self.fec
            .push_symbol(&self.cells, &self.n0, hs.sym, hs.frame);
    }
}
