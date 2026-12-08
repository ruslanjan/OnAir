// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The power spectrum of the input and what it says about the carriers (centre, symbol rate, roll-off), and the
//! symbol rate from the cyclic line of the squared envelope. Port of `core/src/dvbs/dvbs_spec.cpp` and `cyclicRate`
//! of `dvbs_rx.cpp`.

use onair_core::Complex32;
use rustfft::{Fft, FftPlanner, num_complex::Complex};
use std::sync::Arc;

/// A carrier found in the spectrum.
#[derive(Clone, Copy, Debug, Default)]
pub struct SpectrumResult {
    pub valid: bool,
    /// Centre relative to the centre of the input, Hz.
    pub center_hz: f64,
    /// Symbol rate: the -3 dB width of a root raised cosine pair.
    pub rate_hz: f64,
    pub roll_off: f64,
    pub plateau_db: f32,
    pub floor_db: f32,
    pub snr_db: f32,
    /// How far the carrier stands out of the noise (standard deviations of the averaged spectrum).
    pub zscore: f32,
    /// Misfit of the raised cosine model (about 0.1 for a good average).
    pub fit_rms: f32,
}

/// Averaged power spectrum of the input.
pub struct SpectrumEstimator {
    fs: f64,
    n: usize,
    acc: Vec<f64>,
    win: Vec<f32>,
    part: Vec<Complex<f32>>,
    segs: usize,
    fft: Arc<dyn Fft<f32>>,
}

impl SpectrumEstimator {
    pub fn new(fs: f64, n: usize) -> Self {
        let n = n.next_power_of_two().clamp(256, 1 << 16);
        let win: Vec<f32> = (0..n)
            .map(|i| (0.5 - 0.5 * (2.0 * std::f64::consts::PI * i as f64 / n as f64).cos()) as f32)
            .collect();
        let e: f32 = win.iter().map(|w| w * w).sum::<f32>() / n as f32;
        let win = win.iter().map(|w| w / e.sqrt()).collect();
        SpectrumEstimator {
            fs,
            n,
            acc: vec![0.0; n],
            win,
            part: Vec::with_capacity(n),
            segs: 0,
            fft: FftPlanner::new().plan_fft_forward(n),
        }
    }

    pub fn reset(&mut self) {
        self.acc.fill(0.0);
        self.part.clear();
        self.segs = 0;
    }

    pub fn segments(&self) -> usize {
        self.segs
    }

    pub fn fs(&self) -> f64 {
        self.fs
    }

    pub fn push(&mut self, x: &[Complex32]) {
        for &v in x {
            let v = if v.re.is_finite() && v.im.is_finite() {
                v
            } else {
                Complex32::new(0.0, 0.0)
            };
            let w = self.win[self.part.len()];
            self.part.push(Complex::new(v.re * w, v.im * w));
            if self.part.len() == self.n {
                self.fft.process(&mut self.part);
                let n = self.n;
                for j in 0..n {
                    let sh = (j + n / 2) % n;
                    self.acc[sh] += self.part[j].norm_sqr() as f64 / n as f64;
                }
                self.segs += 1;
                self.part.clear();
            }
        }
    }

    /// Linear power per bin, fft shifted (index n/2 = 0 Hz).
    pub fn averaged(&self) -> Vec<f64> {
        let s = self.segs.max(1) as f64;
        self.acc.iter().map(|v| v / s).collect()
    }

    /// The carrier nearest the centre among the strong ones (or nearest `pick` Hz).
    pub fn analyse(&self, pick: Option<f64>) -> SpectrumResult {
        analyse_psd(&self.averaged(), self.fs, self.segs.max(1), pick)
    }

    /// Every carrier found, by frequency.
    pub fn analyse_all(&self, max: usize) -> Vec<SpectrumResult> {
        let mut v = collect(
            &self.averaged(),
            self.fs,
            self.segs.max(1),
            max.clamp(1, 32),
        );
        v.sort_by(|a, b| a.center_hz.total_cmp(&b.center_hz));
        v
    }
}

fn boxcar(x: &[f64], w: usize) -> Vec<f64> {
    let n = x.len();
    let mut cs = vec![0f64; n + 1];
    for i in 0..n {
        cs[i + 1] = cs[i] + x[i];
    }
    (0..n)
        .map(|i| {
            let a = i.saturating_sub(w);
            let b = (i + w).min(n - 1);
            (cs[b + 1] - cs[a]) / (b - a + 1) as f64
        })
        .collect()
}

fn median5(x: &[f64]) -> Vec<f64> {
    let n = x.len();
    let mut y = x.to_vec();
    for i in 2..n.saturating_sub(2) {
        let mut v = [x[i - 2], x[i - 1], x[i], x[i + 1], x[i + 2]];
        v.sort_by(|a, b| a.total_cmp(b));
        y[i] = v[2];
    }
    y
}

fn analyse_one(
    psd: &[f64],
    fs: f64,
    segments: usize,
    region: &mut (usize, usize),
) -> SpectrumResult {
    let mut r = SpectrumResult::default();
    let n = psd.len();
    if n < 256 {
        return r;
    }
    let mut p = psd.to_vec();
    {
        let c = n / 2;
        let w = 3;
        for k in c - w..=c + w {
            p[k] = p[c - w - 1]
                + (p[c + w + 1] - p[c - w - 1]) * (k - (c - w - 1)) as f64 / (2 * w + 2) as f64;
        }
    }
    let sm = boxcar(&median5(&p), 2);
    let wide = boxcar(&p, (n / 128).max(8));
    let mut s = sm.clone();
    s.sort_by(|a, b| a.total_cmp(b));
    let mut floor = s[(n as f64 * 0.15) as usize] / (1.0 - 1.04 / (4.0 * segments as f64).sqrt());
    if !(floor > 0.0) {
        floor = 1e-30;
    }
    let mut kpk = n / 2;
    for k in 4..n - 4 {
        if wide[k] > wide[kpk] {
            kpk = k;
        }
    }
    let mut lp = wide[kpk];
    {
        let lvl = floor + 0.4 * (lp - floor);
        let (mut a, mut b) = (kpk, kpk);
        while a > 0 && wide[a - 1] > lvl {
            a -= 1;
        }
        while b < n - 1 && wide[b + 1] > lvl {
            b += 1;
        }
        *region = (a, b);
    }
    let mut lo;
    let mut hi;
    let mut templ = false;
    if lp < 4.0 * floor {
        // a weak carrier: rectangles of every width and position against the floor
        let mut cs = vec![0f64; n + 1];
        for i in 0..n {
            cs[i + 1] = cs[i] + p[i];
        }
        let (mut bz, mut bw, mut bk) = (0f64, 0usize, 0usize);
        let mut w = 24f64;
        while w < 0.92 * n as f64 {
            let wi = w as usize;
            let stp = (wi / 48).max(1);
            let mut k0 = wi / 2 + 2;
            while k0 + wi / 2 + 2 < n {
                let mean = (cs[k0 + wi / 2] - cs[k0 - wi / 2]) / wi as f64;
                if mean > floor {
                    let z = (mean - floor) / floor * (segments as f64 * wi as f64 / 2.0).sqrt();
                    if z > bz {
                        bz = z;
                        bw = wi;
                        bk = k0;
                    }
                }
                k0 += stp;
            }
            w *= 1.02;
        }
        r.zscore = bz as f32;
        if bz < 8.0 || bw < 24 {
            return r;
        }
        lo = bk as f64 - bw as f64 / 2.0;
        hi = bk as f64 + bw as f64 / 2.0;
        lp = (cs[bk + bw / 2] - cs[bk - bw / 2]) / bw as f64;
        kpk = bk;
        templ = true;
    } else {
        r.zscore = 100.0;
        lo = -1.0;
        hi = -1.0;
    }
    r.floor_db = (10.0 * floor.max(1e-30).log10()) as f32;
    r.plateau_db = (10.0 * lp.max(1e-30).log10()) as f32;
    r.snr_db = r.plateau_db - r.floor_db;
    if !templ && lp < 2.0 * floor {
        return r;
    }
    let cross = |half: f64, dir: i64| -> f64 {
        let run = 8i64;
        let mut i = kpk as i64;
        while i > run && i < n as i64 - run - 1 {
            let iu = i as usize;
            if sm[iu] >= half {
                i += dir;
                continue;
            }
            let stays = (1..=run).all(|j| sm[(i + dir * j) as usize] < half * 1.05);
            if !stays {
                i += dir;
                continue;
            }
            let a = sm[(i - dir) as usize];
            let b = sm[iu];
            let f = if a > b { (a - half) / (a - b) } else { 0.5 };
            return (i - dir) as f64 + dir as f64 * f;
        }
        -1.0
    };
    let mut half = floor + 0.5 * (lp - floor);
    if !templ {
        lo = cross(half, -1);
        hi = cross(half, 1);
        if lo < 0.0 || hi < 0.0 || hi - lo < 6.0 {
            return r;
        }
        for _ in 0..3 {
            let a = (lo + 0.3 * (hi - lo)) as usize;
            let b = (lo + 0.7 * (hi - lo)) as usize;
            let m: f64 = p[a..=b].iter().sum::<f64>() / (b - a + 1) as f64;
            lp = m;
            half = floor + 0.5 * (lp - floor);
            let l2 = cross(half, -1);
            let h2 = cross(half, 1);
            if l2 < 0.0 || h2 < 0.0 || h2 - l2 < 6.0 {
                break;
            }
            lo = l2;
            hi = h2;
        }
    }
    let bin = fs / n as f64;
    r.rate_hz = (hi - lo) * bin;
    r.center_hz = (0.5 * (hi + lo) - n as f64 / 2.0) * bin;
    r.plateau_db = (10.0 * lp.max(1e-30).log10()) as f32;
    r.snr_db = r.plateau_db - r.floor_db;
    // least squares fit of a raised cosine spectrum: centre, rate, level, floor (and the roll-off when strong)
    {
        let mut th = [r.center_hz / bin, r.rate_hz / bin, lp, floor, 0.35];
        let fit_alpha = lp > 15.0 * floor;
        let np = if fit_alpha { 5 } else { 4 };
        let a = ((th[0] + n as f64 / 2.0 - 0.62 * th[1]) as i64).max(3) as usize;
        let b = ((th[0] + n as f64 / 2.0 + 0.62 * th[1]) as i64)
            .min(n as i64 - 4)
            .max(a as i64) as usize;
        let model = |t: &[f64; 5], k: usize| {
            let x = ((k as f64 - n as f64 / 2.0) - t[0]).abs() / t[1];
            let al = t[4].clamp(0.03, 0.6);
            let m = if x <= 0.5 * (1.0 - al) {
                1.0
            } else if x >= 0.5 * (1.0 + al) {
                0.0
            } else {
                let c = (std::f64::consts::PI / (2.0 * al) * (x - 0.5 * (1.0 - al))).cos();
                c * c
            };
            t[3] + t[2] * m
        };
        let wgt: Vec<f64> = (a..=b).map(|k| 1.0 / model(&th, k).powi(2)).collect();
        let cost = |t: &[f64; 5]| {
            (a..=b)
                .map(|k| wgt[k - a] * (p[k] - model(t, k)).powi(2))
                .sum::<f64>()
        };
        let mut lambda = 1e-2;
        let mut cur = cost(&th);
        let c0 = cur;
        for _ in 0..25 {
            let step = [0.5, 0.002 * th[1], 0.01 * th[2], 0.01 * th[3], 0.01];
            let mut jac = vec![vec![0f64; b - a + 1]; np];
            for q in 0..np {
                let mut t2 = th;
                t2[q] += step[q];
                for k in a..=b {
                    jac[q][k - a] = (model(&t2, k) - model(&th, k)) / step[q];
                }
            }
            let mut am = [[0f64; 5]; 5];
            let mut g = [0f64; 5];
            for k in a..=b {
                let res = p[k] - model(&th, k);
                let w = wgt[k - a];
                for i in 0..np {
                    g[i] += w * jac[i][k - a] * res;
                    for j in 0..np {
                        am[i][j] += w * jac[i][k - a] * jac[j][k - a];
                    }
                }
            }
            let mut mm = [[0f64; 6]; 5];
            for i in 0..np {
                for j in 0..np {
                    mm[i][j] = am[i][j] + if i == j { lambda * am[i][i] } else { 0.0 };
                }
                mm[i][np] = g[i];
            }
            let mut ok = true;
            for i in 0..np {
                let mut piv = i;
                for j in i + 1..np {
                    if mm[j][i].abs() > mm[piv][i].abs() {
                        piv = j;
                    }
                }
                if mm[piv][i].abs() < 1e-30 {
                    ok = false;
                    break;
                }
                mm.swap(i, piv);
                for j in i + 1..np {
                    let f = mm[j][i] / mm[i][i];
                    for k in i..=np {
                        mm[j][k] -= f * mm[i][k];
                    }
                }
            }
            if !ok {
                break;
            }
            let mut d = [0f64; 5];
            for i in (0..np).rev() {
                let mut v = mm[i][np];
                for j in i + 1..np {
                    v -= mm[i][j] * d[j];
                }
                d[i] = v / mm[i][i];
            }
            let mut t2 = th;
            for i in 0..np {
                t2[i] += d[i];
            }
            if !(t2[1] > 4.0 && t2[2] > 0.0 && t2[3] > 0.0) {
                lambda *= 10.0;
                continue;
            }
            let c2 = cost(&t2);
            if c2 < cur {
                th = t2;
                cur = c2;
                lambda = (lambda * 0.3).max(1e-6);
                if d[1].abs() < 1e-5 * th[1] && d[0].abs() < 0.01 {
                    break;
                }
            } else {
                lambda *= 8.0;
            }
        }
        if cur < c0 * 1.0001 && th[1] > 8.0 && th.iter().all(|v| v.is_finite()) {
            r.rate_hz = th[1] * bin;
            r.center_hz = th[0] * bin;
            lp = th[2];
            floor = th[3];
            r.plateau_db = (10.0 * lp.max(1e-30).log10()) as f32;
            r.floor_db = (10.0 * floor.max(1e-30).log10()) as f32;
            r.snr_db = r.plateau_db - r.floor_db;
            if fit_alpha {
                r.roll_off = th[4].clamp(0.03, 0.6);
            }
        }
        let mut ms = 0f64;
        for k in a..=b {
            let mv = model(&th, k);
            ms += (p[k] - mv).powi(2) / (mv * mv);
        }
        r.fit_rms = (ms / (b - a + 1) as f64).sqrt() as f32;
    }
    r.valid = r.rate_hz.is_finite() && r.rate_hz > 0.0 && r.center_hz.is_finite();
    r
}

fn collect(psd: &[f64], fs: f64, segments: usize, max: usize) -> Vec<SpectrumResult> {
    let mut p = psd.to_vec();
    let n = p.len();
    let mut found = Vec::new();
    for it in 0..max {
        let mut reg = (0usize, 0usize);
        let r = analyse_one(&p, fs, segments, &mut reg);
        if !r.valid {
            if reg.1 < reg.0 || r.zscore < 8.0 || it == max - 1 {
                break;
            }
            let mut s = p.clone();
            s.sort_by(|a, b| a.total_cmp(b));
            let fl = s[(n as f64 * 0.15) as usize];
            let m = ((reg.1 - reg.0) / 3).max(8);
            for k in reg.0.saturating_sub(m)..=(reg.1 + m).min(n - 1) {
                p[k] = fl;
            }
            continue;
        }
        if r.zscore < 8.0 {
            break;
        }
        found.push(r);
        let bin = fs / n as f64;
        let w = r.rate_hz;
        let lo = r.center_hz - 0.5 * w;
        let hi = r.center_hz + 0.5 * w;
        let a = (((lo - 0.35 * w) / bin + n as f64 / 2.0).floor().max(0.0)) as usize;
        let b = (((hi + 0.35 * w) / bin + n as f64 / 2.0)
            .ceil()
            .min(n as f64 - 1.0))
        .max(0.0) as usize;
        let fl = 10f64.powf(r.floor_db as f64 / 10.0);
        for k in a..=b.max(a) {
            if k < n {
                p[k] = fl;
            }
        }
    }
    found
}

/// The carrier of an averaged spectrum (shifted, linear): the one nearest the centre among those within 12 dB of the
/// strongest, or the one nearest `pick` Hz.
pub fn analyse_psd(psd: &[f64], fs: f64, segments: usize, pick: Option<f64>) -> SpectrumResult {
    let found = collect(psd, fs, segments, if pick.is_some() { 16 } else { 4 });
    if let Some(ph) = pick
        && let Some(b) = found.iter().min_by(|a, b| {
            (a.center_hz - ph)
                .abs()
                .total_cmp(&(b.center_hz - ph).abs())
        })
    {
        return *b;
    }
    if found.is_empty() {
        let mut reg = (0, 0);
        return analyse_one(psd, fs, segments, &mut reg);
    }
    let top = found.iter().map(|r| r.plateau_db).fold(f32::MIN, f32::max);
    *found
        .iter()
        .filter(|r| r.plateau_db >= top - 12.0)
        .min_by(|a, b| a.center_hz.abs().total_cmp(&b.center_hz.abs()))
        .unwrap_or(&found[0])
}

/// The symbol rate from the spectral line that the squared envelope of a linearly modulated carrier has at the
/// symbol rate. `x`: at least `nfft` samples at `fs`; `centre`: the carrier; looks between `lo_f` and 1.25 times
/// `rs0`. 0 when no clear line stands out.
pub fn cyclic_rate(
    x: &[Complex32],
    fs: f64,
    centre: f64,
    rs0: f64,
    nfft: usize,
    min_ratio: f32,
    lo_f: f64,
) -> f64 {
    if x.len() < nfft || nfft < 1024 || !(rs0 > 0.0) {
        return 0.0;
    }
    let mut planner = FftPlanner::<f32>::new();
    let fwd = planner.plan_fft_forward(nfft);
    let inv = planner.plan_fft_inverse(nfft);
    let mut v: Vec<Complex<f32>> = x[x.len() - nfft..]
        .iter()
        .map(|c| {
            if c.re.is_finite() && c.im.is_finite() {
                Complex::new(c.re, c.im)
            } else {
                Complex::new(0.0, 0.0)
            }
        })
        .collect();
    fwd.process(&mut v);
    let half = 0.5 * 1.25 * rs0 * 1.35;
    for (k, c) in v.iter_mut().enumerate() {
        let mut df = ((k as f64 * fs / nfft as f64) - centre).abs() % fs;
        df = df.min(fs - df);
        if df > half {
            *c = Complex::new(0.0, 0.0);
        }
    }
    inv.process(&mut v);
    let mean = v.iter().map(|z| z.norm_sqr() as f64).sum::<f64>() / nfft as f64;
    for z in v.iter_mut() {
        *z = Complex::new((z.norm_sqr() as f64 - mean) as f32, 0.0);
    }
    fwd.process(&mut v);
    let k0 = ((lo_f * rs0 * nfft as f64 / fs).floor() as usize).max(2);
    let k1 = ((1.25 * rs0 * nfft as f64 / fs).ceil() as usize).min(nfft - 2);
    if k1 <= k0 + 8 {
        return 0.0;
    }
    let kr = rs0 * nfft as f64 / fs;
    let mag: Vec<f32> = (k0..=k1).map(|k| v[k].norm()).collect();
    let mut best = k0;
    for k in k0..=k1 {
        let m = mag[k - k0];
        let mb = mag[best - k0];
        if m > mb * 1.0001 || (m >= mb * 0.9999 && (k as f64 - kr).abs() < (best as f64 - kr).abs())
        {
            best = k;
        }
    }
    let mut sorted = mag.clone();
    sorted.sort_by(|a, b| a.total_cmp(b));
    let median = sorted[sorted.len() / 2];
    if !(mag[best - k0] > min_ratio * median) || best <= k0 || best >= k1 {
        return 0.0;
    }
    let (a, b, c) = (
        mag[best - k0 - 1] as f64,
        mag[best - k0] as f64,
        mag[best - k0 + 1] as f64,
    );
    let d = 0.5 * (a - c) / (a - 2.0 * b + c).min(-1e-30);
    (best as f64 + d.clamp(-0.5, 0.5)) * fs / nfft as f64
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::signal::{Signal, SignalConfig};

    #[test]
    fn finds_carrier_and_rate() {
        let c = SignalConfig {
            sample_rate: 10e6,
            symbol_rate: 3e6,
            esn0_db: 10.0,
            cfo_hz: 1.2e6,
            ..Default::default()
        };
        let mut st = 1u32;
        let mut sig = Signal::new(
            c,
            Box::new(move |o: &mut [Complex32]| {
                for v in o.iter_mut() {
                    st = st.wrapping_mul(1103515245).wrapping_add(12345);
                    *v = Complex32::new(
                        if st & 0x10000 != 0 { 0.707 } else { -0.707 },
                        if st & 0x20000 != 0 { 0.707 } else { -0.707 },
                    );
                }
            }),
        );
        let mut x = vec![Complex32::new(0.0, 0.0); 1 << 18];
        sig.generate(&mut x);
        let mut s = SpectrumEstimator::new(10e6, 4096);
        s.push(&x);
        let r = s.analyse(None);
        assert!(r.valid);
        assert!((r.center_hz - 1.2e6).abs() < 30e3, "{r:?}");
        assert!((r.rate_hz / 3e6 - 1.0).abs() < 0.03, "{r:?}");
        let rc = cyclic_rate(&x, 10e6, r.center_hz, r.rate_hz, 1 << 18, 12.0, 0.6);
        assert!((rc / 3e6 - 1.0).abs() < 0.001, "{rc}");
    }
}
