// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Ofdm {
    pub(super) fn equalize(&mut self, t: i64, out: &mut Vec<LogicalFrame>) {
        let Some(tr) = &mut self.tr else { return };
        if tr.ring[(t as usize) % RING].idx != t {
            return;
        }
        let s = tr.s_of(t);
        let occ = self.be.layout().map(|l| l.occ).unwrap_or(-1);
        if occ != tr.grid_occ {
            tr.setup_lattice(&self.be);
        }
        let nj = (tr.j_hi - tr.j_lo + 1).max(0) as usize;
        if nj < 4 {
            return;
        }
        tr.g1.clear();
        tr.g1.resize(nj, Complex32::default());
        tr.gvalid.clear();
        tr.gvalid.resize(nj, false);
        let (mut acc_n, mut cnt_n) = (0f64, 0usize);
        for j in tr.j_lo..=tr.j_hi {
            let qj = pos_mod(j + tr.q_off, tr.gy);
            let d = pos_mod(s as i32 % tr.gy - qj, tr.gy) as i64;
            let ju = j as usize;
            let a = tr.rec(t - d).map(|r| r.hr[ju]);
            let b = tr.rec(t - d + tr.gy as i64).map(|r| r.hr[ju]);
            let v = if d == 0 {
                if let (Some(av), Some(p), Some(bv)) =
                    (a, tr.rec(t - tr.gy as i64).map(|r| r.hr[ju]), b)
                {
                    acc_n += (av - (p + bv) * 0.5).norm_sqr() as f64;
                    cnt_n += 1;
                }
                a
            } else {
                match (a, b) {
                    (Some(av), Some(bv)) => {
                        let f = d as f32 / tr.gy as f32;
                        Some(av * (1.0 - f) + bv * f)
                    }
                    (x, y) => x.or(y),
                }
            };
            if let Some(v) = v {
                tr.g1[(j - tr.j_lo) as usize] = v;
                tr.gvalid[(j - tr.j_lo) as usize] = true;
            }
        }
        for j in 0..nj {
            if !tr.gvalid[j] {
                let mut best = None;
                for o in 1..nj {
                    if j >= o && tr.gvalid[j - o] {
                        best = Some(j - o);
                        break;
                    }
                    if j + o < nj && tr.gvalid[j + o] {
                        best = Some(j + o);
                        break;
                    }
                }
                if let Some(bi) = best {
                    tr.g1[j] = tr.g1[bi];
                }
            }
        }
        if cnt_n >= 3 {
            let s2 = acc_n / (1.5 * cnt_n as f64);
            tr.sigma2 = if tr.sigma2 > 0.0 {
                tr.sigma2 + (s2 - tr.sigma2) * 0.12
            } else {
                s2
            };
        }
        // the delay of the channel from the phase slope over the pilots; the window follows it in whole samples
        let mut sl = Complex32::default();
        for j in 0..nj - 1 {
            sl += tr.g1[j + 1] * tr.g1[j].conj();
        }
        let nf = tr.n as f64;
        let mut tau_now = tr.tau_ref;
        if sl.norm() > 0.0 {
            let sl = sl
                * Complex32::from_polar(
                    1.0,
                    (2.0 * PI * tr.gx as f64 * tr.dacc as f64 / nf) as f32,
                );
            tau_now = tr.dacc as f64 - sl.arg() as f64 * nf / (2.0 * PI * tr.gx as f64);
        }
        tr.tau_ref += (tau_now - tr.tau_ref) * 0.15;
        let err = (tr.tau_ref - tr.back as f64) - tr.dacc as f64;
        if err > 1.0 {
            tr.dacc += 1;
        } else if err < -1.0 {
            tr.dacc -= 1;
        }
        let ramp = 2.0 * PI * tr.tau_ref / nf;
        for j in 0..nj {
            let k = tr.k_g0 + (tr.j_lo + j as i32) * tr.gx;
            tr.g1[j] *= Complex32::from_polar(1.0, (ramp * k as f64) as f32);
        }
        let w = (tr.k_eq_hi - tr.k_eq_lo + 1) as usize;
        tr.hhat.clear();
        let mut hp = 0f64;
        for k in tr.k_eq_lo..=tr.k_eq_hi {
            let j0 = (k - tr.k_g0).div_euclid(tr.gx);
            let i = (k - tr.k_g0) - j0 * tr.gx;
            let kk = &tr.kern[i as usize];
            let mut acc = Complex32::default();
            for m in -3..=4 {
                let jj = (j0 + m).clamp(tr.j_lo, tr.j_hi);
                acc += tr.g1[(jj - tr.j_lo) as usize] * kk[(m + 3) as usize];
            }
            acc *= Complex32::from_polar(1.0, (-ramp * k as f64) as f32);
            tr.hhat.push(acc);
            hp += acc.norm_sqr() as f64;
        }
        hp /= w as f64;
        tr.h_pow += (hp - tr.h_pow) * 0.1;
        let n0 = (2.0 * tr.sigma2).max(1e-9 * tr.h_pow.max(1e-30));
        if tr.sigma2 > 0.0 {
            let snr = tr.h_pow / (2.0 * tr.sigma2).max(1e-30);
            tr.snr_db += (10.0 * snr.max(1e-3).log10() - tr.snr_db) * 0.1;
        }
        let r = &tr.ring[(t as usize) % RING];
        let gw = tr.grid.width();
        for k in tr.k_eq_lo..=tr.k_eq_hi {
            let h = tr.hhat[(k - tr.k_eq_lo) as usize];
            let p = h.norm_sqr();
            let idx = s * gw + (k - tr.k_eq_lo) as usize;
            if p > 1e-20 && p.is_finite() {
                tr.grid.z[idx] = r.y[(k - tr.k_lo_w) as usize] / h;
                tr.grid.w[idx] = (p as f64 / n0) as f32;
            } else {
                tr.grid.z[idx] = Complex32::default();
                tr.grid.w[idx] = 0.0;
            }
        }
        if s == tr.ns - 1 {
            self.frame_done(out);
        }
    }

    pub(super) fn frame_done(&mut self, out: &mut Vec<LogicalFrame>) {
        let Some(tr) = &mut self.tr else { return };
        let (ok0, bad0, rej0) = (self.be.fac_ok, self.be.fac_bad, self.be.fac_rejected);
        self.be.frame(&tr.grid, out);
        self.log.append(&mut self.be.log);
        tr.frames_sync += 1;
        if self.be.fac_ok != ok0 {
            tr.fac_ok_since += 1;
            tr.fac_bad_run = 0;
        } else if self.be.fac_bad != bad0 || self.be.fac_rejected != rej0 {
            tr.fac_bad_run += 1;
        }
        let occ = self.be.layout().map(|l| l.occ).unwrap_or(-1);
        if occ != tr.grid_occ {
            tr.setup_lattice(&self.be);
        }
        let k = if tr.mode == MODE_E { 3 } else { 1 };
        if tr.fac_ok_since == 0 && tr.frames_sync >= 14 * k {
            self.restart("the FAC cannot be decoded");
        } else if tr.fac_bad_run >= 12 * k {
            self.restart("the FAC is lost");
        }
    }
}
