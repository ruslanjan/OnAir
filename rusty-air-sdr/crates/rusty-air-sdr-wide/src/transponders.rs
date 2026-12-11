// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Whole-span DVB-S / S2: the occupied transponders in the averaged
//! spectrum of a wide capture. Port of the C++ `transponders.cpp`.
//!
//! A pure function: a power spectrum in, a list of (centre, bandwidth,
//! symbol rate) out. The noise floor is a line fitted through the quiet
//! parts (an LNB's IF tilts by several dB across the band); every run of
//! bins above floor + threshold is a candidate. A run with a valley of at
//! least `split_db` inside is two carriers and is split at the valley; each
//! part must be wide enough and have a flat top. The 0 Hz spike of an SDR
//! is removed before the search.

/// One transponder (frequencies from the centre of the capture).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Transponder {
    pub center_hz: f64,
    /// Occupied bandwidth, Rs (1 + roll-off).
    pub bw_hz: f64,
    /// Symbol rate estimate: the -3 dB width of a root raised cosine carrier.
    pub rs_hz: f64,
    /// Snapped to 0.05 ..= 0.35 (0: not judged).
    pub roll_off: f64,
    pub level_db: f64,
    pub snr_db: f64,
    /// Runs into the edge of the usable span.
    pub clipped: bool,
}

/// Settings of [`detect_transponders`].
#[derive(Debug, Clone, Copy)]
pub struct TransponderParams {
    /// A run starts this far above the floor and ends 2 dB lower.
    pub threshold_db: f64,
    /// A valley this deep inside a run separates two carriers.
    pub split_db: f64,
    /// Narrower carriers are not transponders.
    pub min_rs_hz: f64,
    pub max_rs_hz: f64,
    /// The usable part of the span: +- this fraction of the rate.
    pub edge_frac: f64,
    /// Fraction of the top part of a carrier within 3 dB of its plateau.
    pub min_flatness: f64,
}

impl Default for TransponderParams {
    fn default() -> Self {
        TransponderParams {
            threshold_db: 5.0,
            split_db: 3.0,
            min_rs_hz: 1e6,
            max_rs_hz: 1e12,
            edge_frac: 0.46,
            min_flatness: 0.7,
        }
    }
}

/// The nearest standard roll-off (0.05 ..= 0.35), or 0 for an absurd value.
pub fn snap_roll_off(a: f64) -> f64 {
    if !(a > 0.0) || a > 0.7 {
        return 0.0;
    }
    let k = [0.05, 0.10, 0.15, 0.20, 0.25, 0.35];
    k.iter().copied().fold(
        k[0],
        |b, v| if (v - a).abs() < (b - a).abs() { v } else { b },
    )
}

fn to_db(v: f64) -> f64 {
    10.0 * v.max(1e-30).log10()
}

/// The transponders in `psd_db` (power per bin in dB, DC in the middle,
/// spanning `rate` Hz), sorted by frequency.
pub fn detect_transponders(psd_db: &[f32], rate: f64, p: &TransponderParams) -> Vec<Transponder> {
    let mut out = Vec::new();
    let n = psd_db.len() as i64;
    if n < 256 || !(rate > 0.0) {
        return out;
    }
    let bin = rate / n as f64;
    let lo = ((n / 2) as f64 - p.edge_frac * n as f64).round().max(0.0) as i64;
    let hi = ((n / 2) as f64 + p.edge_frac * n as f64)
        .round()
        .min(n as f64) as i64;
    if hi - lo < 64 {
        return out;
    }
    let mut lin: Vec<f64> = psd_db
        .iter()
        .map(|&d| {
            if d.is_finite() {
                10f64.powf(d as f64 / 10.0)
            } else {
                1e-30
            }
        })
        .collect();
    // the SDR's DC spike
    {
        let c = n / 2;
        let w = ((15e3 / bin).round() as i64).max(2);
        let side = (w + 3).max(3 * w);
        if c - side > 0 && c + side < n {
            let mut nb: Vec<f64> = ((c - side)..(c - w))
                .chain((c + w + 1)..=(c + side))
                .map(|k| lin[k as usize])
                .collect();
            let mid = nb.len() / 2;
            nb.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
            let med = nb[mid];
            let pk = ((c - w)..=(c + w))
                .map(|k| lin[k as usize])
                .fold(0.0, f64::max);
            if pk > 2.0 * med {
                for k in (c - w)..=(c + w) {
                    lin[k as usize] = med;
                }
            }
        }
    }
    let mut cum = vec![0.0; n as usize + 1];
    for k in 0..n as usize {
        cum[k + 1] = cum[k] + lin[k];
    }
    let boxed = |k: i64, w: i64| {
        let a = (k - w / 2).max(0) as usize;
        let b = (k + w / 2 + 1).min(n) as usize;
        (cum[b] - cum[a]) / (b - a) as f64
    };
    let ws = ((p.min_rs_hz / bin / 16.0).round() as i64).clamp(1, (n / 64).max(1)) | 1;
    let sm: Vec<f64> = (0..n).map(|k| boxed(k, ws)).collect();
    let sm_db: Vec<f64> = sm.iter().map(|&v| to_db(v)).collect();
    // the floor: the 10th percentile of each segment, a line fitted through them
    let seg = ((hi - lo) / 32).max(16);
    let m = ((hi - lo) / seg).max(1);
    let (mut xs, mut ys) = (Vec::new(), Vec::new());
    for s in 0..m {
        let a = lo + s * seg;
        let b = if s == m - 1 { hi } else { a + seg };
        let mut v: Vec<f64> = sm_db[a as usize..b as usize].to_vec();
        let q = v.len() / 10;
        v.select_nth_unstable_by(q, |a, b| a.total_cmp(b));
        xs.push(0.5 * (a + b) as f64);
        ys.push(v[q]);
    }
    let mut act = vec![true; xs.len()];
    let (mut fa, mut fb);
    loop {
        let (mut cnt, mut sx, mut sy, mut sxx, mut sxy) = (0.0, 0.0, 0.0, 0.0, 0.0);
        for i in 0..xs.len() {
            if act[i] {
                cnt += 1.0;
                sx += xs[i];
                sy += ys[i];
                sxx += xs[i] * xs[i];
                sxy += xs[i] * ys[i];
            }
        }
        let den = cnt * sxx - sx * sx;
        fb = if cnt >= 3.0 && den.abs() > 1e-9 {
            (cnt * sxy - sx * sy) / den
        } else {
            0.0
        };
        let max_slope = 20.0 / (hi - lo) as f64;
        fb = fb.clamp(-max_slope, max_slope);
        fa = if cnt > 0.0 {
            (sy - fb * sx) / cnt
        } else {
            -200.0
        };
        let mut worst = None;
        let mut wr = 1.5;
        for i in 0..xs.len() {
            if act[i] {
                let r = ys[i] - (fa + fb * xs[i]);
                if r > wr {
                    wr = r;
                    worst = Some(i);
                }
            }
        }
        match worst {
            Some(i) if cnt > (xs.len() as f64 / 6.0).max(3.0) => act[i] = false,
            _ => break,
        }
    }
    let floor_db = |k: i64| fa + fb * k as f64;
    // runs above floor + threshold, ending 2 dB lower
    let mut runs = Vec::new();
    {
        let mut inside = false;
        let mut s = 0;
        for k in lo..hi {
            let above = sm_db[k as usize] - floor_db(k);
            if !inside && above >= p.threshold_db {
                inside = true;
                s = k;
            } else if inside && above < p.threshold_db - 2.0 {
                inside = false;
                runs.push((s, k));
            }
        }
        if inside {
            runs.push((s, hi));
        }
    }
    // cut at valleys deeper than split_db (judged on a heavier smoothing)
    let w2 = ((p.min_rs_hz / bin / 6.0).round() as i64).max(ws) | 1;
    let hv = |k: i64| to_db(boxed(k, w2));
    let mut parts = Vec::new();
    for &(rs, re) in &runs {
        let mut s = rs;
        let (mut run_max, mut min_v, mut min_k) = (-1e9, 1e9, rs);
        for k in rs..re {
            let v = hv(k);
            if v > run_max {
                run_max = v;
                min_v = v;
                min_k = k;
            } else if v < min_v {
                min_v = v;
                min_k = k;
            } else if v > min_v + p.split_db && run_max - min_v >= p.split_db && min_k - s > w2 {
                parts.push((s, min_k));
                s = min_k;
                run_max = v;
                min_v = v;
                min_k = k;
            }
        }
        parts.push((s, re));
    }
    for &(rs, re) in &parts {
        if re - rs < 4 {
            continue;
        }
        let mut t = Transponder {
            clipped: rs <= lo + 1 || re >= hi - 1,
            ..Transponder::default()
        };
        let q = (re - rs) / 4;
        let mut v: Vec<f64> = ((rs + q)..(re - q)).map(|k| sm_db[k as usize]).collect();
        if v.is_empty() {
            continue;
        }
        let half = v.len() / 2;
        let mut vs = v.clone();
        vs.select_nth_unstable_by(half, |a, b| a.total_cmp(b));
        t.level_db = vs[half];
        let mid = (rs + re) / 2;
        t.snr_db = t.level_db - floor_db(mid);
        if t.snr_db < p.threshold_db {
            continue;
        }
        let flat = v.iter().filter(|&&x| (x - t.level_db).abs() <= 3.0).count();
        if (flat as f64) / (v.len() as f64) < p.min_flatness {
            continue;
        }
        v.clear();
        let pw = 10f64.powf(t.level_db / 10.0) - 10f64.powf(floor_db(mid) / 10.0);
        if pw <= 0.0 {
            continue;
        }
        let sig = |k: i64| {
            if k < 0 || k >= n {
                0.0
            } else {
                sm[k as usize] - 10f64.powf(floor_db(k) / 10.0)
            }
        };
        let a0 = (rs - (2 * ws).max(4)).max(0);
        let b0 = (re + (2 * ws).max(4)).min(n - 1);
        let edge_l = |frac: f64| {
            let th = frac * pw;
            for k in a0..=mid {
                let v1 = sig(k);
                if v1 >= th {
                    let v0 = sig(k - 1);
                    return if v1 > v0 {
                        (k - 1) as f64 + (th - v0) / (v1 - v0)
                    } else {
                        k as f64
                    };
                }
            }
            mid as f64
        };
        let edge_r = |frac: f64| {
            let th = frac * pw;
            let mut k = b0;
            while k >= mid {
                let v1 = sig(k);
                if v1 >= th {
                    let v0 = sig(k + 1);
                    return if v1 > v0 {
                        (k + 1) as f64 - (th - v0) / (v1 - v0)
                    } else {
                        k as f64
                    };
                }
                k -= 1;
            }
            mid as f64
        };
        let wsf = ws as f64;
        let l3 = edge_l(0.5).max(rs as f64 - 0.5 * wsf);
        let r3 = edge_r(0.5).min(re as f64 + 0.5 * wsf);
        t.rs_hz = (r3 - l3) * bin;
        t.center_hz = (0.5 * (l3 + r3) - (n / 2) as f64) * bin;
        let (l9, r9) = (edge_l(0.9), edge_r(0.9));
        let l1 = edge_l(0.1).max(rs as f64 - wsf);
        let r1 = edge_r(0.1).min(re as f64 + wsf);
        let shoulder = (0.5 * ((l9 - l1) + (r1 - r9)) * bin - 0.5 * wsf * bin).max(0.0);
        t.roll_off = if t.snr_db >= 10.0 && t.rs_hz > 0.0 {
            snap_roll_off(shoulder / (0.5904 * t.rs_hz))
        } else {
            0.0
        };
        t.bw_hz = if t.roll_off > 0.0 {
            t.rs_hz * (1.0 + t.roll_off)
        } else {
            (r1 - l1) * bin
        };
        if t.rs_hz < p.min_rs_hz || t.rs_hz > p.max_rs_hz {
            continue;
        }
        out.push(t);
    }
    out.sort_by(|a, b| a.center_hz.total_cmp(&b.center_hz));
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A synthetic spectrum: a tilted floor, raised-cosine carriers, a DC spike.
    fn spectrum(n: usize, rate: f64, carriers: &[(f64, f64, f64, f64)]) -> Vec<f32> {
        let bin = rate / n as f64;
        (0..n)
            .map(|k| {
                let f = (k as f64 - (n / 2) as f64) * bin;
                let mut p = 10f64.powf((-100.0 + 4.0 * k as f64 / n as f64) / 10.0);
                for &(c, rs, a, lvl) in carriers {
                    let x = (f - c).abs();
                    let (f1, f2) = (rs * (1.0 - a) / 2.0, rs * (1.0 + a) / 2.0);
                    let h = if x <= f1 {
                        1.0
                    } else if x <= f2 {
                        0.5 * (1.0 + (std::f64::consts::PI / (a * rs) * (x - f1)).cos())
                    } else {
                        0.0
                    };
                    p += h * 10f64.powf(lvl / 10.0);
                }
                if k == n / 2 {
                    p *= 1000.0;
                }
                (10.0 * p.log10()) as f32
            })
            .collect()
    }

    #[test]
    fn two_adjacent_and_one_alone() {
        let rate = 60e6;
        let s = spectrum(
            8192,
            rate,
            &[
                (-15e6, 22e6 / 1.0e1 * 1.0, 0.35, -80.0),
                (-12e6, 2.2e6, 0.35, -80.0),
                (12e6, 27.5e6 / 2.0, 0.20, -85.0),
            ],
        );
        let t = detect_transponders(&s, rate, &TransponderParams::default());
        assert_eq!(t.len(), 3, "{t:#?}");
        assert!((t[0].center_hz + 15e6).abs() < 0.2e6);
        assert!((t[0].rs_hz - 2.2e6).abs() < 0.2e6, "{}", t[0].rs_hz);
        assert!((t[1].center_hz + 12e6).abs() < 0.2e6);
        assert!((t[2].center_hz - 12e6).abs() < 0.2e6);
        assert!((t[2].rs_hz - 13.75e6).abs() < 0.5e6, "{}", t[2].rs_hz);
        assert!(t[2].snr_db > 10.0);
        assert!(t.iter().all(|x| !x.clipped));
    }

    #[test]
    fn nothing_in_noise_and_bad_input() {
        let s = spectrum(4096, 30e6, &[]);
        assert!(detect_transponders(&s, 30e6, &TransponderParams::default()).is_empty());
        assert!(detect_transponders(&[0.0; 10], 1.0, &TransponderParams::default()).is_empty());
        let nan = vec![f32::NAN; 4096];
        let _ = detect_transponders(&nan, 30e6, &TransponderParams::default());
        assert_eq!(snap_roll_off(0.33), 0.35);
        assert_eq!(snap_roll_off(0.9), 0.0);
        assert_eq!(snap_roll_off(f64::NAN), 0.0);
    }
}
