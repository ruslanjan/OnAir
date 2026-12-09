// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl HighRateRx {
    /// The channel at symbol m: Lagrange interpolation over up to two usable probes on each side.
    pub(super) fn interp_h(&self, m: f64) -> [Cf; CIR_N] {
        let mut out = [Cf::default(); CIR_N];
        let after = self.prs.iter().position(|p| p.c > m);
        let start = after.unwrap_or(self.prs.len());
        let usable =
            |i: usize| self.prs[i].e > 1e-9 && (self.prs[i].c - m).abs() < 2.5 * FRAME as f64;
        let mut idx: Vec<usize> = Vec::with_capacity(4);
        let mut c = 0;
        for i in (0..start).rev() {
            if c >= 2 {
                break;
            }
            if usable(i) {
                idx.push(i);
                c += 1;
            }
        }
        if let Some(a) = after {
            let mut c = 0;
            for i in a..self.prs.len() {
                if c >= 2 {
                    break;
                }
                if usable(i) {
                    idx.push(i);
                    c += 1;
                }
            }
        }
        let n = idx.len();
        if n == 0 {
            return out;
        }
        if n == 1 {
            return self.prs[idx[0]].h;
        }
        if n == 2 && (self.prs[idx[0]].c < m) == (self.prs[idx[1]].c < m) {
            let closest = if (self.prs[idx[0]].c - m).abs() < (self.prs[idx[1]].c - m).abs() {
                idx[0]
            } else {
                idx[1]
            };
            return self.prs[closest].h;
        }
        idx.sort_unstable();
        // the mean rotation between the probes is taken out before the interpolation
        let (mut om, mut ow) = (0.0, 0.0);
        for a in 0..n - 1 {
            let p = &self.prs[idx[a]];
            let q = &self.prs[idx[a + 1]];
            let cc: Cf = (0..CIR_N).map(|l| q.h[l] * p.h[l].conj()).sum();
            let w = cc.norm() as f64;
            om += w * cc.arg() as f64 / (q.c - p.c);
            ow += w;
        }
        let om = if ow > 0.0 { om / ow } else { 0.0 };
        for a in 0..n {
            let mut wgt = 1.0;
            for b in 0..n {
                if b != a {
                    wgt *= (m - self.prs[idx[b]].c) / (self.prs[idx[a]].c - self.prs[idx[b]].c);
                }
            }
            let ph = om * (m - self.prs[idx[a]].c);
            let r = Cf::new(ph.cos() as f32, ph.sin() as f32) * wgt as f32;
            for l in 0..CIR_N {
                out[l] += self.prs[idx[a]].h[l] * r;
            }
        }
        out
    }

    /// MMSE decision-feedback filters for the channel h; the reference is the first path within 10 dB of the
    /// strongest.
    pub(super) fn mmse(&self, h: &[Cf; CIR_N]) -> Filters {
        let mx = h.iter().map(|v| v.norm_sqr()).fold(0.0f32, f32::max);
        let l0 = self.cir_l0;
        let mut l1 = l0;
        for (l, v) in h.iter().enumerate() {
            if v.norm_sqr() >= 0.1 * mx {
                l1 = l as i64 + l0;
                break;
            }
        }
        let tap = |l: i64| -> Cd {
            let l = l + l1;
            if l >= l0 && l < l0 + CIR_N as i64 {
                let v = h[(l - l0) as usize];
                Cd::new(v.re as f64, v.im as f64)
            } else {
                Cd::default()
            }
        };
        let l_min = l0 - l1;
        let l_max = l0 + CIR_N as i64 - 1 - l1;
        let nfb = (l_max - FF_LO).clamp(0, MAX_FB as i64) as usize;
        let mut r = [[Cd::default(); NFF]; NFF];
        for d in 0..=(FF_HI - l_min) {
            let c: [Cd; NFF] = std::array::from_fn(|k| tap(FF_LO + k as i64 - d));
            for i in 0..NFF {
                if c[i] != Cd::default() {
                    for j in 0..NFF {
                        r[i][j] += c[i] * c[j].conj();
                    }
                }
            }
        }
        for (i, row) in r.iter_mut().enumerate() {
            row[i] += self.eq_noise.max(1e-4);
        }
        let c0: [Cd; NFF] = std::array::from_fn(|k| tap(FF_LO + k as i64));
        // Cholesky R = L L^H, then w = R^-1 c0
        let mut lm = [[Cd::default(); NFF]; NFF];
        for j in 0..NFF {
            let mut sum = r[j][j];
            for k in 0..j {
                sum -= lm[j][k] * lm[j][k].conj();
            }
            let dj = sum.re.max(1e-12).sqrt();
            lm[j][j] = Cd::new(dj, 0.0);
            for i in j + 1..NFF {
                let mut v = r[i][j];
                for k in 0..j {
                    v -= lm[i][k] * lm[j][k].conj();
                }
                lm[i][j] = v / dj;
            }
        }
        let mut yv = [Cd::default(); NFF];
        for i in 0..NFF {
            let mut v = c0[i];
            for k in 0..i {
                v -= lm[i][k] * yv[k];
            }
            yv[i] = v / lm[i][i];
        }
        let mut w = [Cd::default(); NFF];
        for i in (0..NFF).rev() {
            let mut v = yv[i];
            for k in i + 1..NFF {
                v -= lm[k][i].conj() * w[k];
            }
            w[i] = v / lm[i][i].conj();
        }
        let gg: Cd = (0..NFF).map(|k| w[k].conj() * c0[k]).sum();
        let mut b = [Cd::default(); MAX_FB];
        for j in 1..=nfb {
            b[j - 1] = (0..NFF)
                .map(|k| w[k].conj() * tap(FF_LO + k as i64 + j as i64))
                .sum();
        }
        Filters {
            w,
            b,
            nfb,
            g: gg.re.max(1e-6),
            l1,
        }
    }

    /// Symbol m through the filters; `prev(j)` gives s(m - j).
    pub(super) fn eq_symbol(&self, m: i64, f: &Filters, prev: impl Fn(usize) -> Cf) -> Cf {
        let mut z = Cd::default();
        for k in 0..NFF {
            let v = self.sample_at(m + f.l1 + FF_LO + k as i64);
            z += f.w[k].conj() * Cd::new(v.re as f64, v.im as f64);
        }
        for j in 1..=f.nfb {
            let p = prev(j);
            z -= f.b[j - 1] * Cd::new(p.re as f64, p.im as f64);
        }
        z /= f.g;
        Cf::new(z.re as f32, z.im as f32)
    }

    /// A new channel estimate: its quality, the frequency error, the window of lags, the noise.
    pub(super) fn add_probe(&mut self, mut e: ProbeEst) {
        let mut ea: f64 = e.h.iter().map(|v| v.norm_sqr() as f64).sum();
        e.ok = ea > 1e-6;
        if let (Some(p), true) = (self.prs.last().copied(), e.ok) {
            let a: Cf = (0..CIR_N).map(|l| e.h[l] * p.h[l].conj()).sum();
            let eb: f64 = p.h.iter().map(|v| v.norm_sqr() as f64).sum();
            let rho = if eb > 0.0 {
                a.norm() as f64 / (ea * eb).sqrt()
            } else {
                0.0
            };
            e.ok = ea > 4.0 * self.eq_noise.max(1e-4) && rho > 0.3;
            if e.ok && p.ok {
                let dt = (e.c - p.c) * self.sps / FS;
                if dt > 0.0 {
                    let f = self.cfo + 0.15 * a.arg() as f64 / (2.0 * PI * dt);
                    self.set_cfo(f, self.pos_of(e.c as i64));
                }
            }
        }
        if e.ok {
            // where the window of lags should start: in the middle of the longest run of lags (modulo 16) with little
            // averaged power, so that no path is split
            for l in 0..CIR_N {
                let c = ((l as i64 + self.cir_l0).rem_euclid(16)) as usize;
                let v = e.h[l].norm_sqr() as f64 / ea;
                self.prof_c[c] = if self.good_est == 0 {
                    v
                } else {
                    0.9 * self.prof_c[c] + 0.1 * v
                };
            }
            let mxp = self.prof_c.iter().cloned().fold(0.0, f64::max);
            let (mut run_start, mut run_len) = (None, 0usize);
            for s0 in 0..16 {
                if self.prof_c[(s0 + 15) % 16] < 0.03 * mxp || self.prof_c[s0] >= 0.03 * mxp {
                    continue;
                }
                let mut len = 0;
                while len < 16 && self.prof_c[(s0 + len) % 16] < 0.03 * mxp {
                    len += 1;
                }
                if len > run_len {
                    run_len = len;
                    run_start = Some(s0);
                }
            }
            let mut best_l = self.cir_l0;
            if let Some(rs) = run_start.filter(|_| run_len < 16) {
                let cut = ((rs + (run_len - 1) / 2) % 16) as i64;
                best_l = ((cut + 1) % 16) - 16;
                if best_l < -12 {
                    best_l += 16;
                }
            }
            self.l0_votes = if best_l != self.cir_l0 {
                self.l0_votes + 1
            } else {
                0
            };
            if self.l0_votes >= 2 || (self.good_est == 0 && best_l != self.cir_l0) {
                // move the window and estimate the stored probes again (their samples are still here)
                self.cir_l0 = best_l;
                self.l0_votes = 0;
                for i in 0..self.prs.len() {
                    let ok = self.prs[i].ok;
                    self.prs[i] = self.estimate(self.prs[i].p0);
                    self.prs[i].ok = ok;
                }
                let ok = e.ok;
                e = self.estimate(e.p0);
                e.ok = ok;
                ea = e.h.iter().map(|v| v.norm_sqr() as f64).sum();
                self.good_est = self.good_est.min(1);
            }
            let _ = ea;
            self.good_est += 1;
        }
        self.prs.push(e);
        if self.prs.len() > 12 {
            self.prs.remove(0);
        }
        // the noise: the probe two back against the cubic through its neighbours
        let n = self.prs.len();
        if n >= 5 && self.prs[n - 5..].iter().all(|p| p.ok) {
            let q = self.prs[n - 3];
            let ids = [n - 5, n - 4, n - 2, n - 1];
            let mut num = 0.0;
            for l in 0..CIR_N {
                let mut pr = Cf::default();
                for a in 0..4 {
                    let mut wgt = 1.0;
                    for b in 0..4 {
                        if b != a {
                            wgt *= (q.c - self.prs[ids[b]].c)
                                / (self.prs[ids[a]].c - self.prs[ids[b]].c);
                        }
                    }
                    pr += self.prs[ids[a]].h[l] * wgt as f32;
                }
                num += (pr - q.h[l]).norm_sqr() as f64;
            }
            let nz = num * 16.0 / (CIR_N as f64 * 2.0);
            let al = if self.noise_updates < 5 { 0.5 } else { 0.2 };
            self.noise_updates += 1;
            self.cv_noise = (1.0 - al) * self.cv_noise + al * nz.clamp(1e-5, 2.0);
        }
    }

    /// The probes after frame k (a mini-probe, or after frame 72 the next 103 block and its D values).
    pub(super) fn probes_after(&mut self, k: i64) -> bool {
        let s_idx = ((k - 1) / FRAMES_PER_SUPER as i64) as usize;
        let f = (k - 1) % FRAMES_PER_SUPER as i64 + 1;
        if f < FRAMES_PER_SUPER as i64 {
            let p0 = Self::data_start_of(k) + DATA as i64;
            if self.pos_of(p0 + 31 + 12) + 4.0 >= self.ny as f64 {
                return false;
            }
            let e = self.estimate(p0);
            self.add_probe(e);
            return true;
        }
        let bs = (s_idx as i64 + 1) * SUPER as i64;
        if self.pos_of(bs + BLOCK as i64 + 12) + 4.0 >= self.ny as f64 {
            return false;
        }
        if self.supers.len() <= s_idx + 1 {
            let mut ni = self.supers[s_idx];
            ni.blk = block103([0, 0, 0]);
            for v in &mut ni.blk[32..71] {
                *v = 0;
            }
            self.supers.push(ni);
        }
        let e = self.estimate(bs);
        self.add_probe(e);
        let e = self.estimate(bs + 72);
        self.add_probe(e);
        let blk = self.supers[s_idx + 1].blk;
        let dv = self.read_d_eq(bs, &blk);
        let ni = &mut self.supers[s_idx + 1];
        if let Some((r, fr)) = from_d(dv) {
            ni.bps = r;
            ni.frames = fr;
        }
        ni.blk = block103(d_values(ni.bps, ni.frames));
        true
    }

    /// D0 D1 D2 of the 103 block at symbol bs, equalised with the channel of its probes; decisions on the four even
    /// phases.
    pub(super) fn read_d_eq(&self, bs: i64, blk: &[u8; BLOCK]) -> [u8; 3] {
        let mut dec = [0u8; 39];
        let mut zd = [Cf::default(); 39];
        let mut flt = self.mmse(&self.interp_h((bs + 32 + 6) as f64));
        for k2 in 32..71usize {
            if (k2 - 32) % 13 == 0 {
                flt = self.mmse(&self.interp_h((bs + k2 as i64 + 6) as f64));
            }
            let z = self.eq_symbol(bs + k2 as i64, &flt, |j| {
                let r = k2 as i64 - j as i64;
                if r >= 32 {
                    psk8(dec[(r - 32) as usize] as i32)
                } else if r >= 0 {
                    psk8(blk[r as usize] as i32)
                } else {
                    Cf::default()
                }
            });
            let q = (z.arg() as f64 / (PI / 2.0)).round() as i64;
            dec[k2 - 32] = (q.rem_euclid(4) * 2) as u8;
            zd[k2 - 32] = z;
        }
        std::array::from_fn(|i| {
            let a: Cf = (0..13)
                .map(|k| zd[13 * i + k] * psk8(BARKER[k] as i32).conj())
                .sum();
            let q = (a.arg() as f64 / (PI / 2.0)).round() as i64;
            (q.rem_euclid(4) * 2) as u8
        })
    }

    /// At an acquisition: the channel of the block's two probes must agree (else it was data that looked like the
    /// block), and D0 D1 D2 through the equaliser.
    pub(super) fn eq_acquire(&mut self, dv: &mut [u8; 3], hh: Cf) -> bool {
        self.in_scale = 1.0 / hh.norm().max(1e-6);
        self.prs.clear();
        self.supers.clear();
        self.cir_l0 = -6;
        self.sync_before = false;
        self.supers.push(SuperInfo {
            bps: 0,
            frames: 0,
            blk: block103([0, 0, 0]),
        });
        let mut a = self.estimate(0);
        let mut b = self.estimate(72);
        let ea: f64 = a.h.iter().map(|v| v.norm_sqr() as f64).sum();
        let eb: f64 = b.h.iter().map(|v| v.norm_sqr() as f64).sum();
        let c: Cf = (0..CIR_N).map(|l| b.h[l] * a.h[l].conj()).sum();
        let rho = if ea > 0.0 && eb > 0.0 {
            c.norm() as f64 / (ea * eb).sqrt()
        } else {
            0.0
        };
        if rho < 0.6 {
            return false;
        }
        a.ok = true;
        b.ok = true;
        self.prs.push(a);
        self.prs.push(b);
        self.eq_noise = 0.02;
        let blk = self.supers[0].blk;
        *dv = self.read_d_eq(0, &blk);
        true
    }

    /// At a lock: the rate, the known symbols of the lock block and its two channel estimates.
    pub(super) fn eq_start(&mut self, start: bool, dv: [u8; 3], hh: Cf) {
        self.in_scale = 1.0 / hh.norm().max(1e-6);
        self.prs.clear();
        self.supers.clear();
        self.good_est = 0;
        self.cir_l0 = -6;
        self.l0_votes = 0;
        self.prof_c = [0.0; 16];
        self.sync_before = start;
        self.supers.push(SuperInfo {
            bps: self.bps,
            frames: self.frames,
            blk: block103(dv),
        });
        self.frame_k = 1;
        self.probed_frames = 0;
        self.block_bad = 0;
        self.eq_noise = 0.05;
        let e = self.estimate(0);
        self.add_probe(e);
        let e = self.estimate(72);
        self.add_probe(e);
        // the first noise figure: the two estimates of the lock block against each other, the common turn taken out
        if self.prs.len() >= 2 {
            let a = self.prs[0];
            let b = self.prs[1];
            let c: Cf = (0..CIR_N).map(|l| b.h[l] * a.h[l].conj()).sum();
            let r = if c.norm() > 0.0 {
                c.conj() / c.norm()
            } else {
                Cf::new(1.0, 0.0)
            };
            let d: f64 = (0..CIR_N)
                .map(|l| (b.h[l] * r - a.h[l]).norm_sqr() as f64)
                .sum();
            let v = (d * 16.0 / (CIR_N as f64 * 2.0)).clamp(1e-5, 0.5);
            self.eq_noise = v;
            self.cv_noise = v;
        }
        self.dd_noise = -1.0;
        self.noise_updates = 0;
    }
}
