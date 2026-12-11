// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Measurements on one spectrum: a noise floor that may be tilted, the
//! occupied bandwidth at -3 / -20 / -26 dB and 99 %, channel power, peak, SNR
//! and the symbol rate of a flat-topped carrier, and signal detection.
//! Port of core/src/specx/specx_measure.cpp (shared by the explorer and the analyser).

use crate::common::{db, lin};

/// The roll-offs a flat-topped carrier is matched against.
pub const ROLL_OFFS: [f64; 3] = [0.20, 0.25, 0.35];

/// One spectrum: bins of dB, bin k at `f0 + k * bin_hz`. `enbw`: the window's
/// noise bandwidth in bins (channel power divides by it).
#[derive(Clone, Copy, Debug)]
pub struct SpecView<'a> {
    pub db: &'a [f32],
    pub f0: f64,
    pub bin_hz: f64,
    pub enbw: f64,
}

impl SpecView<'_> {
    pub fn freq(&self, bin: f64) -> f64 {
        self.f0 + bin * self.bin_hz
    }
    pub fn bin(&self, hz: f64) -> f64 {
        (hz - self.f0) / self.bin_hz
    }
    fn n(&self) -> usize {
        self.db.len()
    }
    fn v(&self, k: usize) -> f64 {
        let v = self.db[k];
        if v.is_finite() { v as f64 } else { -200.0 }
    }
}

/// The noise floor as a line in dB: `a + b * bin`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Floor {
    pub a: f64,
    pub b: f64,
}

impl Default for Floor {
    fn default() -> Self {
        Floor { a: -200.0, b: 0.0 }
    }
}

impl Floor {
    pub fn at(&self, bin: f64) -> f64 {
        self.a + self.b * bin
    }
}

/// Fit the floor: start from the median, then fit a line to the bins at or
/// below the line + 1.5 dB a few times, then lift it to the mean of the noise.
pub fn fit_floor(v: &SpecView) -> Floor {
    let n = v.n();
    let mut f = Floor::default();
    if n == 0 || !(v.bin_hz > 0.0) {
        return f;
    }
    if n == 1 {
        f.a = v.v(0);
        return f;
    }
    let mut s: Vec<f32> = (0..n).map(|k| v.v(k) as f32).collect();
    f.a = crate::common::percentile(&mut s, 0.5) as f64;
    for it in 0..6 {
        let (mut sx, mut sy, mut sxx, mut sxy, mut cnt) = (0.0, 0.0, 0.0, 0.0, 0.0);
        let hi = if it == 0 { 0.0 } else { 1.5 };
        for k in 0..n {
            let y = v.v(k);
            let x = k as f64;
            if y > f.at(x) + hi || y < -199.0 {
                continue;
            }
            sx += x;
            sy += y;
            sxx += x * x;
            sxy += x * y;
            cnt += 1.0;
        }
        if cnt < 2.0 {
            break;
        }
        let d = cnt * sxx - sx * sx;
        if d.abs() < 1e-9 {
            f.a = sy / cnt;
            f.b = 0.0;
            continue;
        }
        f.b = (cnt * sxy - sx * sy) / d;
        f.a = (sy - f.b * sx) / cnt;
    }
    let (mut acc, mut m) = (0.0, 0);
    for k in 0..n {
        let r = v.v(k) - f.at(k as f64);
        if r < 4.0 && v.v(k) > -199.0 {
            acc += lin(r);
            m += 1;
        }
    }
    if m > 0 {
        f.a += db(acc / m as f64);
    }
    f
}

/// Measurements of one region.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Measure {
    pub valid: bool,
    pub lo_hz: f64,
    pub hi_hz: f64,
    /// Middle of the -3 dB band.
    pub centre_hz: f64,
    pub bw3_hz: f64,
    pub bw20_hz: f64,
    pub bw26_hz: f64,
    /// -20 / -26 dB lie under the floor: the width is where the signal meets floor + 3 dB.
    pub bw20_at_floor: bool,
    pub bw26_at_floor: bool,
    /// 99 % of the power over the floor lies in this width, centred here.
    pub obw_hz: f64,
    pub obw_centre_hz: f64,
    /// Channel power of the region, dBFS.
    pub power_db: f64,
    pub peak_db: f64,
    pub peak_hz: f64,
    /// Mean level across the -3 dB band.
    pub top_db: f64,
    /// Noise floor under the centre (per bin).
    pub floor_db: f64,
    pub snr_db: f64,
    /// A flat-topped (root-raised-cosine shaped digital) carrier.
    pub flat_top: bool,
    pub roll_off: f64,
    /// bw26 / (1 + roll-off) for each of [`ROLL_OFFS`].
    pub sym_rate: [f64; 3],
    /// The symbol rate to use: the -3 dB width.
    pub sym_rate_best: f64,
    pub looks_dvbs: bool,
}

/// Measure the region `lo_hz ..= hi_hz` of `v`. `floor`: a floor fitted
/// already (else it is fitted here).
pub fn measure(v: &SpecView, lo_hz: f64, hi_hz: f64, floor: Option<&Floor>) -> Measure {
    let (lo_hz, hi_hz) = if lo_hz > hi_hz {
        (hi_hz, lo_hz)
    } else {
        (lo_hz, hi_hz)
    };
    let mut r = Measure {
        lo_hz,
        hi_hz,
        power_db: -200.0,
        peak_db: -200.0,
        top_db: -200.0,
        floor_db: -200.0,
        ..Measure::default()
    };
    let nall = v.n();
    if nall < 3 || !(v.bin_hz > 0.0) || !lo_hz.is_finite() || !hi_hz.is_finite() {
        return r;
    }
    let b0 = v.bin(lo_hz).ceil().max(0.0);
    let b1 = v.bin(hi_hz).floor().min((nall - 1) as f64);
    if !(b1 - b0 >= 2.0) {
        return r;
    }
    let (i0, i1) = (b0 as usize, b1 as usize);
    let fl = floor.copied().unwrap_or_else(|| fit_floor(v));
    let n = i1 - i0 + 1;
    let mut p = 0.0;
    let mut pk = i0;
    for k in i0..=i1 {
        p += lin(v.v(k));
        if v.v(k) > v.v(pk) {
            pk = k;
        }
    }
    r.power_db = db(p / v.enbw.max(1e-9));
    r.peak_db = v.v(pk);
    r.peak_hz = v.freq(pk as f64);
    // smoothed copy (power average over about 1/48 of the region) for the edges
    let w = n / 96;
    let sm: Vec<f64> = (0..n)
        .map(|k| {
            let a = k.saturating_sub(w);
            let b = (k + w).min(n - 1);
            let s: f64 = (a..=b).map(|j| lin(v.v(i0 + j))).sum();
            db(s / (b - a + 1) as f64)
        })
        .collect();
    let mut sp = 0;
    for k in 1..n {
        if sm[k] > sm[sp] {
            sp = k;
        }
    }
    let edge = |lvl: f64, dir: i64| -> f64 {
        let mut k = sp as i64;
        let inb = |k: i64| k >= 0 && k < n as i64;
        while inb(k + dir) && sm[(k + dir) as usize] >= lvl {
            k += dir;
        }
        if !inb(k + dir) {
            return k as f64;
        }
        let a = sm[k as usize];
        let b = sm[(k + dir) as usize];
        k as f64 + dir as f64 * (a - lvl) / (a - b).max(1e-9)
    };
    let mut rf = sm[sp];
    let (mut l3, mut h3) = (sp as f64, sp as f64);
    for it in 0..3 {
        l3 = edge(rf - 3.0, -1);
        h3 = edge(rf - 3.0, 1);
        let a = l3.ceil().max(0.0) as usize;
        let b = (h3.floor().max(0.0) as usize).min(n - 1);
        if b < a {
            break;
        }
        let tp: f64 = (a..=b).map(|k| lin(sm[k])).sum();
        let m = db(tp / (b - a + 1) as f64);
        if it == 2 || (m - rf).abs() < 0.01 {
            rf = m;
            break;
        }
        rf = m;
    }
    r.top_db = rf;
    r.bw3_hz = (h3 - l3) * v.bin_hz;
    let cbin = i0 as f64 + (l3 + h3) / 2.0;
    r.centre_hz = v.freq(cbin);
    r.floor_db = fl.at(cbin);
    let mut lv26 = rf - 26.0;
    if lv26 < r.floor_db + 3.0 {
        lv26 = r.floor_db + 3.0;
        r.bw26_at_floor = true;
    }
    r.bw26_hz = (edge(lv26, 1) - edge(lv26, -1)) * v.bin_hz;
    let mut lv20 = rf - 20.0;
    if lv20 < r.floor_db + 3.0 {
        lv20 = r.floor_db + 3.0;
        r.bw20_at_floor = true;
    }
    r.bw20_hz = (edge(lv20, 1) - edge(lv20, -1)) * v.bin_hz;
    r.snr_db = r.top_db - r.floor_db;
    // 99 % occupied bandwidth: 0.5 % of the power over the floor on each side
    let mut cum = vec![0.0; n + 1];
    for k in 0..n {
        cum[k + 1] = cum[k] + (lin(sm[k]) - lin(fl.at((i0 + k) as f64))).max(0.0);
    }
    let tot = cum[n];
    if tot > 0.0 {
        let at = |q: f64| {
            let mut k = 0;
            while k < n && cum[k + 1] < q * tot {
                k += 1;
            }
            let a = cum[k];
            let b = cum[(k + 1).min(n)];
            k as f64 + if b > a { (q * tot - a) / (b - a) } else { 0.0 }
        };
        let (lo, hi) = (at(0.005), at(0.995));
        r.obw_hz = (hi - lo) * v.bin_hz;
        r.obw_centre_hz = v.freq(i0 as f64 + (lo + hi) / 2.0 - 0.5);
    } else {
        r.obw_centre_hz = r.centre_hz;
    }
    // flat top: the inner 70 % of the -3 dB band within 2 dB of its mean
    let span3 = h3 - l3;
    if span3 >= 8.0 && r.snr_db > 3.0 {
        let a = (l3 + 0.15 * span3).ceil().max(0.0) as usize;
        let b = ((h3 - 0.15 * span3).floor().max(0.0) as usize).min(n - 1);
        let (mut bad, mut cnt) = (0, 0);
        for &s in sm.iter().take(b + 1).skip(a) {
            cnt += 1;
            if (s - r.top_db).abs() > 2.0 {
                bad += 1;
            }
        }
        r.flat_top = cnt > 0 && bad <= cnt / 10;
    }
    if r.flat_top {
        for (j, ro) in ROLL_OFFS.iter().enumerate() {
            r.sym_rate[j] = r.bw26_hz / (1.0 + ro);
        }
        let ro = if r.bw3_hz > 0.0 {
            r.bw26_hz / r.bw3_hz - 1.0
        } else {
            0.0
        };
        let mut best = 0;
        for j in 1..3 {
            if (ROLL_OFFS[j] - ro).abs() < (ROLL_OFFS[best] - ro).abs() {
                best = j;
            }
        }
        r.roll_off = ROLL_OFFS[best];
        r.sym_rate_best = r.bw3_hz;
        r.looks_dvbs = r.bw3_hz >= 100e3 && r.bw3_hz <= 72e6 && r.snr_db >= 4.0;
    }
    r.valid = true;
    r
}

/// Signals standing `thr_db` over the floor, at least `min_bins` wide, each
/// measured over its run plus a margin. At most `max` signals (strongest kept).
pub fn detect(v: &SpecView, thr_db: f64, min_bins: usize, max: usize) -> Vec<Measure> {
    let n = v.n();
    if n < 8 || !(v.bin_hz > 0.0) {
        return Vec::new();
    }
    let fl = fit_floor(v);
    let sm: Vec<f64> = (0..n)
        .map(|k| {
            let a = k.saturating_sub(1);
            let b = (k + 1).min(n - 1);
            db((a..=b).map(|j| lin(v.v(j))).sum::<f64>() / (b - a + 1) as f64)
        })
        .collect();
    let mut runs = Vec::new();
    let (mut s, mut gap): (Option<usize>, usize) = (None, 0);
    for k in 0..=n {
        let up = k < n && sm[k] > fl.at(k as f64) + thr_db;
        if up {
            if s.is_none() {
                s = Some(k);
            }
            gap = 0;
        } else if let Some(st) = s {
            gap += 1;
            if gap > 2 || k == n {
                let e = k - gap;
                if e + 1 >= st + min_bins.max(1) {
                    runs.push((st, e));
                }
                s = None;
                gap = 0;
            }
        }
    }
    let mut out: Vec<Measure> = runs
        .iter()
        .filter_map(|&(a, b)| {
            let w = b - a + 1;
            let m = (w / 4).max(2);
            let lo = a.saturating_sub(m);
            let hi = (b + m).min(n - 1);
            let ms = measure(v, v.freq(lo as f64), v.freq(hi as f64), Some(&fl));
            ms.valid.then_some(ms)
        })
        .collect();
    if out.len() > max {
        out.sort_by(|a, b| b.power_db.total_cmp(&a.power_db));
        out.truncate(max);
        out.sort_by(|a, b| a.centre_hz.total_cmp(&b.centre_hz));
    }
    out
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::common::{Rng, Win, rrc_taps, welch};
    use rusty_air_sdr_core::Complex32;
    use std::f64::consts::PI;

    /// 99 % bandwidth of a raised-cosine power spectrum, in symbol rates: (1 + ro) less
    /// twice the width w whose tail holds 0.5 % (pi^2 w^3 / (12 ro^2) = 0.005, small w).
    pub fn rc_obw(ro: f64) -> f64 {
        1.0 + ro - 2.0 * (0.06 * ro * ro / (PI * PI)).cbrt()
    }

    /// A root-raised-cosine QPSK carrier: -3 dB width = Rs, -26 dB = Rs (1 + ro).
    #[test]
    fn flat_top_carrier() {
        let fs = 1.0e6;
        for &ro in &ROLL_OFFS {
            let rs = 100e3;
            let sps = fs / rs;
            let h = rrc_taps(ro, sps, 48);
            let mut rng = Rng::new(3);
            let nsym = 30000;
            let n = (nsym as f64 * sps) as usize;
            let mut x = vec![Complex32::default(); n + h.len()];
            for s in 0..nsym {
                let b = rng.next_u64();
                let sym = Complex32::new(
                    if b & 1 == 1 {
                        std::f32::consts::FRAC_1_SQRT_2
                    } else {
                        -std::f32::consts::FRAC_1_SQRT_2
                    },
                    if b & 2 == 2 {
                        std::f32::consts::FRAC_1_SQRT_2
                    } else {
                        -std::f32::consts::FRAC_1_SQRT_2
                    },
                );
                let p = (s as f64 * sps) as usize;
                for (k, &t) in h.iter().enumerate() {
                    x[p + k] += sym * t;
                }
            }
            // move to -200 kHz, add noise 40 dB under the carrier's density
            let sig_p = 1.0 / sps; // per sample
            let np = sig_p / 10000.0 * (fs / rs);
            for (i, v) in x.iter_mut().enumerate() {
                let ph = -2.0 * std::f64::consts::PI * 200e3 * i as f64 / fs;
                *v = *v * Complex32::new(ph.cos() as f32, ph.sin() as f32) + rng.cnoise(np);
            }
            let (s, enbw) = welch(&x, 4096, Win::BlackmanHarris, 0.5);
            let bin = fs / 4096.0;
            let v = SpecView {
                db: &s,
                f0: -fs / 2.0,
                bin_hz: bin,
                enbw,
            };
            let m = measure(&v, -350e3, -50e3, None);
            assert!(m.valid);
            assert!((m.centre_hz + 200e3).abs() < 2e3, "centre {}", m.centre_hz);
            assert!((m.bw3_hz - rs).abs() < 0.03 * rs, "bw3 {}", m.bw3_hz);
            assert!(
                (m.bw26_hz - rs * (1.0 + ro)).abs() < 0.05 * rs,
                "ro {ro} bw26 {}",
                m.bw26_hz
            );
            assert!(m.flat_top && m.looks_dvbs);
            assert!(
                (m.roll_off - ro).abs() < 1e-9,
                "ro {} for {ro}: bw3 {} bw26 {}",
                m.roll_off,
                m.bw3_hz,
                m.bw26_hz
            );
            assert!((m.snr_db - 40.0).abs() < 2.5, "snr {}", m.snr_db);
            // channel power: the carrier's power plus the noise in the region
            let want = db(sig_p + np * 300e3 / fs);
            assert!(
                (m.power_db - want).abs() < 0.5,
                "power {} want {want}",
                m.power_db
            );
            assert!(
                (m.obw_hz - rs * rc_obw(ro)).abs() < 0.04 * rs,
                "obw {}",
                m.obw_hz
            );
            let d = detect(&v, 6.0, 3, 64);
            assert_eq!(d.len(), 1);
        }
    }

    #[test]
    fn tilted_floor_and_noise_only() {
        let n = 2000;
        let s: Vec<f32> = (0..n).map(|k| -100.0 + 6.0 * k as f32 / n as f32).collect();
        let v = SpecView {
            db: &s,
            f0: 0.0,
            bin_hz: 1.0,
            enbw: 1.0,
        };
        let f = fit_floor(&v);
        assert!((f.at(0.0) + 100.0).abs() < 0.5 && (f.at(n as f64) + 94.0).abs() < 0.5);
        assert!(detect(&v, 6.0, 3, 64).is_empty());
        let bad = [f32::NAN; 20];
        let v = SpecView {
            db: &bad,
            f0: 0.0,
            bin_hz: 1.0,
            enbw: 1.0,
        };
        let _ = measure(&v, 0.0, 20.0, None);
        let _ = detect(&v, 6.0, 3, 64);
        let v = SpecView {
            db: &[],
            f0: 0.0,
            bin_hz: 0.0,
            enbw: 1.0,
        };
        assert!(!measure(&v, 0.0, 20.0, None).valid);
    }
}
