// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn analyse_one(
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
