// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The preamble search: matched filter, block correlations and the peak.

use super::*;

impl BurstRx {
    pub(super) fn extend_filter(&mut self) {
        let l = self.taps.len();
        let c = (l - 1) / 2;
        if self.raw.len() <= c {
            return;
        }
        let target = self.raw.len() - c;
        let n0 = self.mf.len();
        if target <= n0 {
            return;
        }
        self.mf.reserve(target - n0);
        self.cs.reserve(target - n0);
        for n in n0..target {
            let lo = (n + c).saturating_sub(l - 1);
            let hi = n + c;
            let mut acc = Complex32::new(0.0, 0.0);
            for i in lo..=hi {
                acc += self.raw[i] * self.taps[n + c - i];
            }
            self.mf.push(acc);
            let p = f64::from(acc.norm_sqr());
            let prev = if n >= SPS { self.cs[n - SPS] } else { 0.0 };
            self.cs.push(p + prev);
        }
    }

    pub(super) fn strided_energy(&self, n: usize, count: usize) -> f64 {
        let last = n + SPS * (count - 1);
        self.cs[last] - if n >= SPS { self.cs[n - SPS] } else { 0.0 }
    }

    pub(super) fn corr_half(&self, n: usize, half: usize) -> f32 {
        let z = &self.zc[half];
        let base = n + SPS * ZC_LEN * half;
        let mut acc = Complex32::new(0.0, 0.0);
        for (k, r) in z.iter().enumerate() {
            acc += self.mf[base + SPS * k] * r.conj();
        }
        let e = self.strided_energy(base, ZC_LEN);
        if e < 1e-12 {
            return 0.0;
        }
        (f64::from(acc.norm_sqr()) / (e * self.zc_e[half])) as f32
    }

    pub(super) fn metric_at(&self, n: usize) -> f32 {
        self.corr_half(n, 0) + self.corr_half(n, 1)
    }

    pub(super) fn block_sums(&self, n: usize) -> Option<[Cd; NBLK]> {
        let pre = frame::preamble();
        if n + SPS * (NBLK * BLK) >= self.mf.len() {
            return None;
        }
        let mut b = [Cd::new(0.0, 0.0); NBLK];
        for (j, bj) in b.iter_mut().enumerate() {
            for i in 0..BLK {
                let k = j * BLK + i;
                *bj += c64(self.mf[n + SPS * k]) * c64(pre[k]).conj();
            }
        }
        Some(b)
    }

    pub(super) fn block_metric_half(&self, n: usize) -> f64 {
        let pre = frame::preamble();
        let mut sum = 0.0;
        for j in 0..HALF_BLK {
            let mut acc = Cd::new(0.0, 0.0);
            for i in 0..BLK {
                let k = j * BLK + i;
                acc += c64(self.mf[n + SPS * k]) * c64(pre[k]).conj();
            }
            sum += acc.norm_sqr();
        }
        let e = self.strided_energy(n, HALF_BLK * BLK);
        if e < 1e-12 { 0.0 } else { sum / e }
    }

    pub(super) fn block_metric_full(&self, n: usize) -> f64 {
        let Some(b) = self.block_sums(n) else {
            return 0.0;
        };
        let sum: f64 = b.iter().map(|v| v.norm_sqr()).sum();
        let e = self.strided_energy(n, NBLK * BLK);
        if e < 1e-12 { 0.0 } else { sum / e }
    }

    pub(super) fn block_omega(&self, n: usize) -> f64 {
        let Some(b) = self.block_sums(n) else {
            return 0.0;
        };
        let mut acc = Cd::new(0.0, 0.0);
        for j in 0..NBLK - 1 {
            acc += b[j + 1] * b[j].conj();
        }
        acc.arg() / BLK as f64
    }

    pub(super) fn coh_metric(&self, n: usize, wh: f64) -> f64 {
        let pre = frame::preamble();
        if n + SPS * PRE_SYMS >= self.mf.len() {
            return 0.0;
        }
        let mut acc = Cd::new(0.0, 0.0);
        for (k, p) in pre.iter().enumerate() {
            acc += c64(self.mf[n + SPS * k]) * c64(*p).conj() * Cd::from_polar(1.0, -wh * k as f64);
        }
        let e = self.strided_energy(n, PRE_SYMS);
        if e < 1e-12 {
            0.0
        } else {
            acc.norm_sqr() / (e * PRE_SYMS as f64)
        }
    }

    pub(super) fn refine_peak(&mut self, coarse: usize) {
        let search = |wh: f64| -> (usize, f64) {
            let mut best = coarse;
            let mut bv = -1.0;
            let r = (SPS / 2) as i64;
            for d in -r..=r {
                let k = coarse as i64 + d;
                if k < SPS as i64 {
                    continue;
                }
                let v = self.coh_metric(k as usize, wh);
                if v > bv {
                    bv = v;
                    best = k as usize;
                }
            }
            (best, bv)
        };
        let (b0, v0) = search(0.0);
        let wh_blk = self.block_omega(coarse);
        let (b1, v1) = search(wh_blk);
        let (mut best, mut wh) = (b0, 0.0);
        if v1 > 1.5 * v0 {
            best = b1;
            wh = self.block_omega(b1);
        }
        let mut fr = 0.0;
        if best > SPS {
            let (mm, m0, mp) = (
                self.coh_metric(best - 1, wh),
                self.coh_metric(best, wh),
                self.coh_metric(best + 1, wh),
            );
            let d = mm - 2.0 * m0 + mp;
            if d < 0.0 {
                fr = (0.5 * (mm - mp) / d).clamp(-0.5, 0.5);
            }
        }
        self.peak = best;
        self.frac = fr;
        self.wh = wh;
    }

    pub(super) fn scan_for_peak(&mut self) -> bool {
        let need = SPS * (2 * ZC_LEN - 1) + 6 * SPS;
        let mut n = self.scan;
        while n + need < self.mf.len() {
            let mut found = false;
            let mut best = n;
            let a = self.corr_half(n, 0);
            if a > 0.4 * DETECT_TH && a + self.corr_half(n, 1) > DETECT_TH {
                found = true;
                let mut bm = self.metric_at(n);
                for k in n + 1..=n + 3 * SPS {
                    let m = self.metric_at(k);
                    if m > bm {
                        bm = m;
                        best = k;
                    }
                }
            } else if n & 1 == 0
                && self.block_metric_half(n) > 2.2
                && self.block_metric_full(n) > 2.4
            {
                found = true;
                let mut bm = 0.0;
                for k in n..=n + 3 * SPS {
                    let m = self.block_metric_full(k);
                    if m > bm {
                        bm = m;
                        best = k;
                    }
                }
            }
            if found {
                self.refine_peak(best);
                self.have_peak = true;
                self.need_mf = self.peak + SPS * (PRE_SYMS + HDR_SYMS + 4) + SPS;
                self.scan = self.peak;
                self.stats.detections += 1;
                return true;
            }
            n += 1;
        }
        self.scan = n;
        false
    }

    /// Cubic Lagrange interpolation of the matched-filter output.
    pub(super) fn sym_at(&self, pos: f64) -> Complex32 {
        if !pos.is_finite() {
            return Complex32::new(0.0, 0.0);
        }
        let i = pos.floor() as i64;
        let t = pos - i as f64;
        let get = |k: i64| -> Complex32 {
            if k < 0 || k as usize >= self.mf.len() {
                Complex32::new(0.0, 0.0)
            } else {
                self.mf[k as usize]
            }
        };
        let cm1 = (-t * (t - 1.0) * (t - 2.0) / 6.0) as f32;
        let c0 = ((t + 1.0) * (t - 1.0) * (t - 2.0) / 2.0) as f32;
        let c1 = (-(t + 1.0) * t * (t - 2.0) / 2.0) as f32;
        let c2 = ((t + 1.0) * t * (t - 1.0) / 6.0) as f32;
        get(i - 1) * cm1 + get(i) * c0 + get(i + 1) * c1 + get(i + 2) * c2
    }
}
