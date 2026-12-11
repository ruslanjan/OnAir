// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Demod {
    pub fn new(c: DemodConfig) -> Self {
        let mut d = Demod::default();
        d.configure(c);
        d
    }

    pub fn configure(&mut self, c: DemodConfig) {
        self.c = c;
        self.c.sps = c.sps.max(1.5);
        self.mf = if c.alpha > 0.0 {
            rrc_taps(self.c.sps, c.alpha.min(1.0), 10)
        } else {
            let l = (self.c.sps.round() as usize).max(1);
            vec![(1.0 / (l as f64).sqrt()) as f32; l]
        };
        (self.t_kp, self.t_ki) = loop_gains(c.timing_bn);
        (self.c_kp, self.c_ki) = loop_gains(c.carrier_bn);
        self.reset();
    }

    pub fn reset(&mut self) {
        self.mf_hist = vec![Cf::default(); self.mf.len() * 2];
        self.mf_pos = 0;
        self.buf.clear();
        self.buf_base = 0.0;
        self.next_t = self.c.sps * 2.0 + 4.0;
        self.sps_adj = 0.0;
        self.phase = 0.0;
        self.freq = self.c.init_freq;
        self.agc = 0.0;
        self.prev_sym = Cf::default();
        self.prev_m = Cf::default();
        self.have_prev = false;
        self.evm_acc = 0.0;
        self.ph_var = 1.0;
        self.n_sym = 0;
    }

    pub fn stats(&self) -> DemodStats {
        DemodStats {
            freq: self.freq,
            sps_now: self.c.sps + self.sps_adj,
            evm: self.evm_acc.max(0.0).sqrt(),
            lock_metric: (1.0 - self.ph_var / 0.33).clamp(0.0, 1.0),
            symbols: self.n_sym,
        }
    }

    /// The channel ahead was retuned: keep the carrier where it is.
    pub fn add_freq(&mut self, rad_per_sample: f64) {
        self.freq += rad_per_sample;
    }

    pub(super) fn at(&self, t: f64) -> Cf {
        let rel = t - self.buf_base;
        let mut i = rel.floor() as i64;
        if i < 1 {
            i = 1;
        }
        if i + 2 >= self.buf.len() as i64 {
            i = self.buf.len() as i64 - 3;
        }
        let i = i.max(1) as usize;
        interp_cubic(&self.buf[i - 1..i + 3], rel - i as f64)
    }

    pub(super) fn aligned(&self, t: f64) -> Cf {
        if self.c.order != Order::Oqpsk {
            return self.at(t);
        }
        Cf::new(self.at(t).re, self.at(t + self.c.sps / 2.0).im)
    }

    /// Appends the symbols.
    pub fn process(&mut self, x: &[Cf], sym: &mut Vec<Cf>) {
        let l = self.mf.len();
        let sps = self.c.sps;
        let oq = self.c.order == Order::Oqpsk;
        let half = sps / 2.0;
        let m = self.c.order.points().max(2);
        for &xv in x {
            let xv = if xv.re.is_finite() && xv.im.is_finite() {
                xv
            } else {
                Cf::default()
            };
            self.mf_hist[self.mf_pos] = xv;
            self.mf_hist[self.mf_pos + l] = xv;
            self.mf_pos = (self.mf_pos + 1) % l;
            let hp = &self.mf_hist[self.mf_pos..self.mf_pos + l];
            let (mut re, mut im) = (0f32, 0f32);
            for k in 0..l {
                re += hp[k].re * self.mf[k];
                im += hp[k].im * self.mf[k];
            }
            let rot = Cf::new(self.phase.cos() as f32, -self.phase.sin() as f32);
            self.buf.push(Cf::new(re, im) * rot);
            self.phase = wrap_pi(self.phase + self.freq);
            while self.next_t + if oq { half } else { 0.0 } + 3.0
                < self.buf_base + self.buf.len() as f64
            {
                if self.agc <= 0.0 {
                    let p: f64 = self.buf.iter().map(|v| v.norm_sqr() as f64).sum();
                    self.agc = (p / self.buf.len() as f64).max(1e-20);
                }
                let g = (1.0 / self.agc.sqrt()) as f32;
                let raw = self.aligned(self.next_t);
                let z = raw * g;
                let mid = self.aligned(self.next_t - half) * g;
                self.agc = 0.995 * self.agc + 0.005 * raw.norm_sqr() as f64;
                let mut te = 0.0;
                if self.have_prev {
                    te = ((mid.conj() * (z - self.prev_sym)).re as f64).clamp(-1.0, 1.0);
                }
                let (d, _) = decide(z, self.c.order);
                let mut pe = (z * d.conj()).arg() as f64;
                if z.norm() < 0.2 {
                    pe = 0.0;
                }
                let mut zm = z;
                for _ in 1..m {
                    zm *= z;
                }
                let fe = if self.have_prev && self.c.fll_gain > 0.0 {
                    (zm * self.prev_m.conj()).arg() as f64 / m as f64
                } else {
                    0.0
                };
                let fll = self.c.fll_gain * if self.ph_var < 0.08 { 0.25 } else { 1.0 };
                self.freq += (self.c_ki * pe + fll * fe) / sps;
                self.phase = wrap_pi(self.phase + self.c_kp * pe);
                self.ph_var = 0.99 * self.ph_var + 0.01 * pe * pe;
                let ev = (z - d).norm_sqr() as f64;
                self.evm_acc = if self.n_sym < 20 {
                    ev
                } else {
                    0.99 * self.evm_acc + 0.01 * ev
                };
                sym.push(z);
                self.prev_sym = z;
                self.prev_m = zm;
                self.have_prev = true;
                self.n_sym += 1;
                self.sps_adj = (self.sps_adj - self.t_ki * te * sps).clamp(-0.02 * sps, 0.02 * sps);
                self.next_t += sps + self.sps_adj - self.t_kp * te * sps;
            }
            if self.buf.len() > 4096 + (4.0 * sps) as usize {
                let keep_from = self.next_t - 3.0 * sps - 4.0;
                let drop = (keep_from - self.buf_base).floor() as i64;
                if drop > 2048 {
                    self.buf.drain(..drop as usize);
                    self.buf_base += drop as f64;
                }
            }
        }
    }
}

pub(super) fn measure(
    pw: &[f64],
    fs: f64,
    near_only: bool,
    near_hz: f64,
    max_dist: f64,
    band_hz: f64,
) -> (Carrier, usize) {
    let mut c = Carrier::default();
    let n = pw.len();
    if n < 32 {
        return (c, 0);
    }
    let hz_bin = fs / n as f64;
    let mut p = pw.to_vec();
    {
        let m = n / 2;
        let side = 0.5 * (p[m - 4] + p[m + 4]);
        for v in &mut p[m - 1..=m + 1] {
            if *v > 10.0 * side && side > 0.0 {
                *v = side;
            }
        }
    }
    let mut s: Vec<f64> = (0..n)
        .map(|i| {
            let (a, b) = (i.saturating_sub(2), (i + 2).min(n - 1));
            p[a..=b].iter().sum::<f64>() / (b - a + 1) as f64
        })
        .collect();
    let (mut i0, mut i1) = (n / 32, n - n / 32);
    if band_hz > 0.0 && band_hz < fs {
        let h = (0.5 * band_hz / hz_bin * 0.97) as usize;
        i0 = i0.max(n / 2 - h.min(n / 2 - 1));
        i1 = i1.min(n / 2 + h.min(n / 2 - 1));
    }
    let mut sorted = s[i0..i1].to_vec();
    let q = sorted.len() * 3 / 10;
    let floor = sorted
        .select_nth_unstable_by(q, f64::total_cmp)
        .1
        .max(1e-30);
    let thr = floor * 4.0;
    let mut regs: Vec<(usize, usize, f64)> = Vec::new();
    let mut i = i0;
    while i < i1 {
        if s[i] <= thr {
            i += 1;
            continue;
        }
        let a = i;
        let (mut gap, mut j) = (0, i);
        while j < i1 {
            if s[j] > thr {
                gap = 0;
            } else {
                gap += 1;
                if gap > 3 {
                    break;
                }
            }
            j += 1;
        }
        let b = j - gap;
        let pow: f64 = (a..=b.min(n - 1)).map(|k| (p[k] - floor).max(0.0)).sum();
        if b > a {
            regs.push((a, b, pow));
        }
        i = j + 1;
    }
    if regs.is_empty() {
        return (c, 0);
    }
    let best = if near_only {
        let mut best = None;
        let mut best_d = f64::INFINITY;
        for r in &regs {
            let fa = (r.0 as f64 - n as f64 / 2.0) * hz_bin;
            let fb = (r.1 as f64 - n as f64 / 2.0) * hz_bin;
            let d = if near_hz < fa {
                fa - near_hz
            } else if near_hz > fb {
                near_hz - fb
            } else {
                0.0
            };
            if d < best_d && (max_dist <= 0.0 || d <= max_dist) {
                best_d = d;
                best = Some(*r);
            }
        }
        best
    } else {
        regs.iter().copied().max_by(|a, b| a.2.total_cmp(&b.2))
    };
    let Some((ra, rb, _)) = best else {
        return (c, 0);
    };
    {
        let ws = ((rb - ra) / 48).max(2);
        let mut cs = vec![0.0; n + 1];
        for k in 0..n {
            cs[k + 1] = cs[k] + p[k];
        }
        for k in 0..n {
            let (a, b) = (k.saturating_sub(ws), (k + ws).min(n - 1));
            s[k] = (cs[b + 1] - cs[a]) / (b - a + 1) as f64;
        }
    }
    let (mut sw, mut swf, mut top, mut pk) = (0.0, 0.0, 0.0, ra);
    for k in ra..=rb {
        let v = (p[k] - floor).max(0.0);
        sw += v;
        swf += v * k as f64;
        if s[k] > top {
            top = s[k];
            pk = k;
        }
    }
    let cbin = if sw > 0.0 { swf / sw } else { pk as f64 };
    let width_at = |frac: f64| {
        let lvl = floor + (top - floor) * frac;
        let (mut a, mut b) = (pk, pk);
        while a > 0 && s[a - 1] > lvl {
            a -= 1;
        }
        while b + 1 < n && s[b + 1] > lvl {
            b += 1;
        }
        (b - a + 1) as f64 * hz_bin
    };
    c.found = true;
    c.offset_hz = (cbin - n as f64 / 2.0) * hz_bin;
    c.bw3_hz = width_at(0.5);
    c.bw10_hz = width_at(0.1);
    {
        let ext = (rb - ra) / 2 + 2;
        let (a, b) = (ra.saturating_sub(ext), (rb + ext).min(n - 1));
        let tot: f64 = (a..=b).map(|k| (p[k] - floor).max(0.0)).sum();
        let (mut lo, mut hi, mut acc) = (a, b, 0.0);
        for k in a..=b {
            acc += (p[k] - floor).max(0.0);
            if acc >= 0.005 * tot {
                lo = k;
                break;
            }
        }
        acc = 0.0;
        for k in (a..=b).rev() {
            acc += (p[k] - floor).max(0.0);
            if acc >= 0.005 * tot {
                hi = k;
                break;
            }
        }
        let nb = if hi >= lo { hi - lo + 1 } else { 1 } as f64;
        c.occ_hz = nb * hz_bin;
        c.snr_db = 10.0 * (0.99 * tot / (floor * nb.max(1.0))).max(1e-12).log10();
    }
    c.peak_db = 10.0 * (top / floor).max(1e-12).log10();
    (c, rb - ra + 1)
}

pub(super) fn find(
    x: &[Cf],
    fs: f64,
    near_only: bool,
    near_hz: f64,
    max_dist: f64,
    band_hz: f64,
    depth: usize,
) -> Carrier {
    if x.len() < 64 || fs <= 0.0 {
        return Carrier::default();
    }
    let nfft = next_pow2(x.len() / 32).clamp(256, 16384);
    let p = psd(x, nfft);
    let (c, wb) = measure(&p, fs, near_only, near_hz, max_dist, band_hz);
    if !c.found || depth >= 3 {
        return c;
    }
    let width = c.occ_hz.max(c.bw10_hz);
    let span = (width * 6.0).max(64.0 * fs / nfft as f64);
    if wb < 40 && span < fs * 0.4 && x.len() / ((fs / span).max(1.0) as usize).max(1) >= 2048 {
        let (z, fsz) = channelise(x, fs, c.offset_hz, span / 2.0);
        let mut zc = find(&z, fsz, true, 0.0, width, span, depth + 1);
        if zc.found {
            zc.offset_hz += c.offset_hz;
            return zc;
        }
    }
    c
}

/// The strongest (or with `near_only` the nearest to near_hz) narrow signal.
pub fn find_carrier(
    x: &[Cf],
    fs: f64,
    near_only: bool,
    near_hz: f64,
    max_dist: f64,
    band_hz: f64,
) -> Carrier {
    find(x, fs, near_only, near_hz, max_dist, band_hz, 0)
}

impl Default for AnalyseOptions {
    fn default() -> Self {
        AnalyseOptions {
            force_order: Order::Auto,
            force_baud: 0.0,
            force_alpha: -2.0,
            snap_standard: true,
            band_hz: 0.0,
            near_centre: false,
            near_max_hz: 0.0,
            max_seconds: 30.0,
        }
    }
}

/// Averaged power spectrum, zero padded x2, DC at bin 0.
pub(super) fn spectrum(v: &[Cd]) -> Vec<f64> {
    let blk = next_pow2((v.len() / 2).max(64)).min(65536);
    let n = blk * 2;
    let mut acc = vec![0.0; n];
    let plan = FftPlanner::<f64>::new().plan_fft_forward(n);
    let mut b = vec![Cd::default(); n];
    let (mut used, mut st) = (0usize, 0usize);
    while st + blk / 2 <= v.len() && used < (1 << 21) {
        let e = v.len().min(st + blk);
        b.iter_mut().for_each(|x| *x = Cd::default());
        for i in st..e {
            let w = 0.5 - 0.5 * (2.0 * PI * (i - st) as f64 / blk as f64).cos();
            b[i - st] = v[i] * w;
        }
        plan.process(&mut b);
        for i in 0..n {
            acc[i] += b[i].norm_sqr();
        }
        used += e - st;
        st += blk;
    }
    acc
}

pub(super) fn at_wrap(s: &[f64], i: i64) -> f64 {
    let n = s.len() as i64;
    s[i.rem_euclid(n) as usize]
}

pub(super) fn line_db(s: &[f64], k: i64, w: i64) -> f64 {
    let pk = at_wrap(s, k - 1) + at_wrap(s, k) + at_wrap(s, k + 1);
    let (mut m, mut c) = (0.0, 0);
    for i in k - w..=k + w {
        if (i - k).abs() > 4 {
            m += at_wrap(s, i);
            c += 1;
        }
    }
    let m = if c > 0 { 3.0 * m / c as f64 } else { 0.0 };
    10.0 * (pk.max(1e-30) / m.max(1e-30)).log10()
}

pub(super) fn argmax_range(s: &[f64], a: i64, b: i64) -> i64 {
    let (mut best, mut bv) = (a, -1.0);
    for i in a..=b {
        let v = at_wrap(s, i);
        if v > bv {
            bv = v;
            best = i;
        }
    }
    best
}

pub(super) fn interp_peak(s: &[f64], k: i64) -> f64 {
    let (a, b, c) = (at_wrap(s, k - 1), at_wrap(s, k), at_wrap(s, k + 1));
    let d = a - 2.0 * b + c;
    if d != 0.0 {
        (0.5 * (a - c) / d).clamp(-0.5, 0.5)
    } else {
        0.0
    }
}

pub(super) fn bin_hz(k: f64, n: usize, fs: f64) -> f64 {
    let mut f = k * fs / n as f64;
    if f > fs / 2.0 {
        f -= fs;
    }
    if f < -fs / 2.0 {
        f += fs;
    }
    f
}
