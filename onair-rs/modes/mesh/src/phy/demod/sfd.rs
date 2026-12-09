// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The demodulator: the sync word and the start of frame.

use super::*;

impl Demod {
    /// Finds the first down-chirp after the preamble, checks the sync word and measures the carrier and timing offsets.
    pub(super) fn sfd(&mut self, b: &ChanBuf) -> bool {
        let n = self.n;
        let ni = n as i64;
        let e = self.pre_end;
        // the down-chirp's bin on the (unaligned) grid
        let mut dacc = vec![0f32; n];
        for v in e..=e + 3 {
            if !self.fetch(self.win_chip(v)) {
                return false;
            }
            let mean = self.spectrum(false, false);
            for k in 0..n {
                dacc[k] += self.pw[k] / mean;
            }
        }
        let (mut k_dn, mut best_dn) = (0usize, 0f32);
        for k in 0..n {
            let l = dacc[self.wrap(k as i64 - 1)];
            let r = dacc[self.wrap(k as i64 + 1)];
            let q = dacc[k] + l.max(r);
            if q > best_dn {
                best_dn = q;
                k_dn = if l > r && l > dacc[k] {
                    self.wrap(k as i64 - 1)
                } else {
                    k
                };
            }
        }
        if best_dn < 10.0 + self.sf as f32 {
            return false;
        }
        // up-chirp bin = cfo - tau, down-chirp bin = cfo + tau; both may be one off, and the sum fixes cfo only modulo N / 2
        let diff = self.wrap(k_dn as i64 - self.k_up as i64) as i64;
        let mut taus = Vec::with_capacity(10);
        for d in -2..=2 {
            taus.push(self.wrap(diff / 2 + d) as i64);
            taus.push(self.wrap(diff / 2 + d + ni / 2) as i64);
        }
        let mut syncs = vec![self.p.sync_word];
        for &s in &self.p.more_sync {
            if !syncs.contains(&s) {
                syncs.push(s);
            }
        }
        struct Cand {
            score: f32,
            tau: i64,
            m: i64,
            cfo_c: i64,
            si: usize,
        }
        let mut cands: Vec<Cand> = Vec::new();
        let mut up_w = vec![vec![0f32; n]; 9];
        let mut dn_w = vec![vec![0f32; n]; 6];
        let mut up_ok = [false; 9];
        let mut dn_ok = [false; 6];
        for &tau in &taus {
            let cfo_c = self.wrap(self.k_up as i64 + tau) as i64;
            for j in -4i64..=4 {
                let idx = (j + 4) as usize;
                up_ok[idx] = self.fetch(self.ochip + (e + j) * ni + tau);
                if !up_ok[idx] {
                    continue;
                }
                let m = self.spectrum(true, false);
                for k in 0..n {
                    up_w[idx][k] = self.pw[k] / m;
                }
            }
            for j in -1i64..=4 {
                let idx = (j + 1) as usize;
                dn_ok[idx] = self.fetch(self.ochip + (e + j) * ni + tau);
                if !dn_ok[idx] {
                    continue;
                }
                let m = self.spectrum(false, false);
                for k in 0..n {
                    dn_w[idx][k] = self.pw[k] / m;
                }
            }
            for m in -1i64..=3 {
                let (a, bb, c) = ((m + 1) as usize, (m + 2) as usize, (m + 3) as usize);
                if !up_ok[a] || !up_ok[bb] || !up_ok[c] || !dn_ok[a] || !dn_ok[bb] {
                    continue;
                }
                for (si, &sw) in syncs.iter().enumerate() {
                    let sw1 = sync_symbol(sw, 0, self.sf) as i64;
                    let sw2 = sync_symbol(sw, 1, self.sf) as i64;
                    let sc = self.near3(&up_w[a], cfo_c)
                        + self.near3(&up_w[bb], cfo_c + sw1)
                        + self.near3(&up_w[c], cfo_c + sw2)
                        + self.near3(&dn_w[a], cfo_c)
                        + self.near3(&dn_w[bb], cfo_c);
                    cands.push(Cand {
                        score: sc,
                        tau,
                        m,
                        cfo_c,
                        si,
                    });
                }
            }
        }
        cands.sort_by(|x, y| y.score.total_cmp(&x.score));
        cands.truncate(2 + syncs.len());
        let mut w = [
            vec![0f32; n],
            vec![0f32; n],
            vec![0f32; n],
            vec![0f32; n],
            vec![0f32; n],
        ];
        let (
            mut best_score,
            mut best_s,
            mut best_cfo,
            mut best_v1,
            mut best_v2,
            mut bsw1,
            mut bsw2,
        ) = (0f32, 0i64, 0i64, 0usize, 0usize, 0i64, 0i64);
        for c in &cands {
            let cw1 = sync_symbol(syncs[c.si], 0, self.sf) as i64;
            let cw2 = sync_symbol(syncs[c.si], 1, self.sf) as i64;
            let cfo_mix = if c.cfo_c >= ni / 2 {
                c.cfo_c - ni
            } else {
                c.cfo_c
            } as f64;
            let s = (e + c.m) * ni + c.tau;
            let t = self.origin;
            let rho = self.rho;
            let [w0, w1, w2, w3, w4] = &mut w;
            if !self.norm_into(b, true, t + (s - 3 * ni) as f64 * rho, cfo_mix, w0)
                || !self.norm_into(b, true, t + (s - 2 * ni) as f64 * rho, cfo_mix, w1)
                || !self.norm_into(b, true, t + (s - ni) as f64 * rho, cfo_mix, w2)
                || !self.norm_into(b, false, t + s as f64 * rho, cfo_mix, w3)
                || !self.norm_into(b, false, t + (s + ni) as f64 * rho, cfo_mix, w4)
            {
                continue;
            }
            let score = self.near3(w0, 0)
                + self.near3(w1, cw1)
                + self.near3(w2, cw2)
                + self.near3(w3, 0)
                + self.near3(w4, 0);
            if score > best_score {
                best_score = score;
                best_s = s;
                best_cfo = c.cfo_c;
                bsw1 = cw1;
                bsw2 = cw2;
                best_v1 = Self::argmax(w1);
                best_v2 = Self::argmax(w2);
            }
        }
        if best_score < 15.0 {
            return false;
        }
        let close = |v: usize, want: i64| {
            let d = (v as i64 - want).rem_euclid(ni);
            d <= 2 || d >= ni - 2
        };
        if !close(best_v1, bsw1) || !close(best_v2, bsw2) {
            return false;
        }
        self.sync_seen = ((((best_v1 + 4) >> 3) << 4) | (((best_v2 + 4) >> 3) & 0xF)) as u8;

        // fine estimates on accurately resampled windows, twice
        let mut s = best_s as f64;
        let mut cfo = if best_cfo >= ni / 2 {
            (best_cfo - ni) as f64
        } else {
            best_cfo as f64
        };
        let pre_wins = e - self.pre_first;
        let jn = (pre_wins - 2).clamp(1, 12) as usize;
        let mut slope = 0.0;
        for _it in 0..2 {
            let (mut w_up, mut eps_dn, mut w_dn) = (0.0f64, 0.0f64, 0.0f64);
            let mut acc = Cd::new(0.0, 0.0);
            let mut ej = vec![0f64; jn + 1];
            let mut okj = vec![false; jn + 1];
            let mut wj = vec![0f64; jn + 1];
            let mut xs = vec![Cd::new(0.0, 0.0); (jn + 1) * 5];
            let (mut sig, mut noi, mut ns) = (0f64, 0f64, 0u32);
            for j in (1..=jn).rev() {
                let t0 = self.origin + (s - (2 + j) as f64 * n as f64) * self.rho;
                if !self.extract(b, t0, self.rho, cfo) {
                    continue;
                }
                let mean = self.spectrum(true, false);
                let (mut k, mut bp) = (0i64, 0f32);
                for d in -2i64..=2 {
                    let v = self.pw[self.wrap(d)];
                    if v > bp {
                        bp = v;
                        k = d;
                    }
                }
                let f = k as f64 + self.frac(k);
                w_up += bp as f64;
                ej[j] = f;
                okj[j] = true;
                wj[j] = bp as f64;
                for d in -2i64..=2 {
                    let v = self.buf[self.wrap(d)];
                    xs[j * 5 + (d + 2) as usize] = Cd::new(v.re as f64, v.im as f64);
                }
                let (mut nf, mut nn) = (0f64, 0u32);
                for d in (n / 8)..=(n - n / 8) {
                    nf += self.pw[self.wrap(k + d as i64)] as f64;
                    nn += 1;
                }
                nf /= nn.max(1) as f64;
                sig += (mean as f64 * n as f64 - nf * n as f64).max(0.0);
                noi += nf;
                ns += 1;
            }
            {
                // the phase of one bin advances by 2 pi times the carrier offset from window to window
                let (mut kb, mut bp) = (0usize, -1f64);
                for d in 0..5 {
                    let en: f64 = (1..=jn).map(|j| xs[j * 5 + d].norm_sqr()).sum();
                    if en > bp {
                        bp = en;
                        kb = d;
                    }
                }
                for j in (2..=jn).rev() {
                    if okj[j] && okj[j - 1] {
                        acc += xs[(j - 1) * 5 + kb] * xs[j * 5 + kb].conj();
                    }
                }
            }
            for d in 0..2 {
                let t0 = self.origin + (s + (d * n) as f64) * self.rho;
                if !self.extract(b, t0, self.rho, cfo) {
                    return false;
                }
                self.spectrum(false, false);
                let (mut k, mut bp) = (0i64, 0f32);
                for dd in -2i64..=2 {
                    let v = self.pw[self.wrap(dd)];
                    if v > bp {
                        bp = v;
                        k = dd;
                    }
                }
                eps_dn += (k as f64 + self.frac(k)) * bp as f64;
                w_dn += bp as f64;
            }
            if w_up <= 0.0 || w_dn <= 0.0 {
                return false;
            }
            eps_dn /= w_dn;
            let eps_up = {
                // the up-chirps' peak against the window index (a clock error moves it), taken where the down-chirps are (j = -2.5)
                let (mut sw, mut sx, mut sy, mut sxx, mut sxy, mut cnt) =
                    (0f64, 0f64, 0f64, 0f64, 0f64, 0);
                for j in 1..=jn {
                    if okj[j] {
                        let ww = wj[j];
                        let jf = j as f64;
                        sw += ww;
                        sx += ww * jf;
                        sy += ww * ej[j];
                        sxx += ww * jf * jf;
                        sxy += ww * jf * ej[j];
                        cnt += 1;
                    }
                }
                slope = 0.0;
                if cnt >= 4 {
                    let den = sw * sxx - sx * sx;
                    if den > 0.0 {
                        slope = (sw * sxy - sx * sy) / den;
                    }
                }
                let lim = 2.5e-4 * n as f64;
                slope = slope.clamp(-lim, lim);
                (sy - slope * sx) / sw + slope * -2.5
            };
            let mut dres = 0.5 * (eps_up + eps_dn);
            let tres = 0.5 * (eps_dn - eps_up) - 0.5 * slope;
            if acc.norm() > 0.0 {
                let ph = acc.arg() / (2.0 * PI);
                let mut dd = ph - dres;
                dd -= dd.round();
                dres += dd;
            }
            if !dres.is_finite() || !tres.is_finite() {
                return false;
            }
            cfo += dres;
            s += tres;
            if ns > 0 {
                let s_mean = sig / ns as f64;
                let n_mean = noi / ns as f64;
                self.snr_lin = (s_mean / (n as f64 * n_mean.max(1e-30))).max(1e-4);
                self.level_lin = s_mean / (n as f64 * n as f64);
                self.sig_pw = s_mean;
            }
        }
        self.cfo_bins = cfo;
        self.drift = slope;
        self.chip_s = self.rho * (1.0 + self.drift / n as f64);
        self.per_s = n as f64 * self.chip_s;
        self.pos_s = self.origin
            + (s + (2.25 + sfd_extra_symbols(self.sf) as f64) * (n as f64 + self.drift)) * self.rho;
        self.frame_start = self.origin + (s - (2.0 + self.p.preamble as f64) * n as f64) * self.rho;
        self.loop_int = 0.0;
        self.pos_s0 = self.pos_s;
        self.retried = 0;
        self.start_fd();
        self.state = State::Data;
        true
    }
}
