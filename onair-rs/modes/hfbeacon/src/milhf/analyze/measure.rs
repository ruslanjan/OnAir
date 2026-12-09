// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// `x`: real audio (upper sideband), fs 8000 - 24500 Hz; needs at least 8192 samples, uses the latest 65536.
pub fn analyze(x: &[f32], fs: f64) -> AnalysisResult {
    let mut r = AnalysisResult::default();
    if !(8000.0..=24500.0).contains(&fs) {
        return r;
    }
    let n = pow2_floor(x.len().min(65536));
    if n < 8192 {
        return r;
    }
    let mut y: Vec<f32> = x[x.len() - n..]
        .iter()
        .map(|v| if v.is_finite() { *v } else { 0.0 })
        .collect();
    let mean = y.iter().map(|&v| v as f64).sum::<f64>() / n as f64;
    for v in &mut y {
        *v -= mean as f32;
    }
    let f = &mut r.f;
    f.duty = 1.0;

    // 1. occupied band from the smoothed averaged spectrum
    let p1 = welch(&y, 2048);
    let bin1 = fs / 2048.0;
    let k0 = (50.0 / bin1) as usize;
    let k1 = ((fs * 0.45).min(6000.0) / bin1) as usize;
    let sm = box_smooth(&p1, 3);
    let mut sorted: Vec<f64> = sm[k0..k1].to_vec();
    sorted.sort_by(f64::total_cmp);
    let floor_p = sorted[sorted.len() / 5].max(1e-18);
    let thr = floor_p * 10f64.powf(0.4);
    let (mut best_a, mut best_b) = (usize::MAX, 0);
    let mut best_pow = 0.0;
    let mut k = k0;
    while k < k1 {
        if sm[k] <= thr {
            k += 1;
            continue;
        }
        let (a, mut b, mut gap) = (k, k, 0);
        let mut pw = 0.0;
        for j in k..k1 {
            if sm[j] > thr {
                b = j;
                gap = 0;
                pw += sm[j] - floor_p;
            } else {
                gap += 1;
                if gap > 4 {
                    break;
                }
            }
        }
        if pw > best_pow {
            best_pow = pw;
            best_a = a;
            best_b = b;
        }
        k = b + 1;
    }
    let band_found = best_a != usize::MAX && (best_b - best_a + 1) as f64 * bin1 >= 150.0;
    if band_found {
        f.lo_hz = best_a as f64 * bin1;
        f.hi_hz = (best_b + 1) as f64 * bin1;
        f.bw_hz = f.hi_hz - f.lo_hz;
        f.centre_hz = 0.5 * (f.lo_hz + f.hi_hz);
        let m = sm[best_a..=best_b].iter().sum::<f64>() / (best_b - best_a + 1) as f64;
        f.snr_db = 10.0 * (m / floor_p - 1.0).max(1e-3).log10();
    }

    // 2. narrow steady lines: a carrier, the Link 11 Doppler and sync tones
    let p3 = welch(&y, 16384);
    let bin3 = fs / 16384.0;
    {
        let a = (40.0 / bin3) as usize;
        let b = ((fs * 0.45).min(6000.0) / bin3) as usize;
        const W: usize = 80;
        let mut k = a.max(W);
        while k < b && k + W < p3.len() {
            let is_max = (1..=3).all(|j| p3[k - j] <= p3[k] && p3[k + j] <= p3[k]);
            if is_max {
                let med = median_of(&p3[k - W..=k + W]).max(1e-20);
                let db = 10.0 * (p3[k] / med).max(1e-30).log10();
                let hz = k as f64 * bin3;
                if db >= 15.0 && db > f.carrier_db {
                    f.carrier_db = db;
                    f.carrier_hz = hz;
                }
                if db >= 12.0 && (hz - 605.0).abs() <= 6.0 && db > f.pilot605_db {
                    f.pilot605 = true;
                    f.pilot605_db = db;
                }
                if db >= 12.0 && (hz - 2915.0).abs() <= 6.0 {
                    f.sync2915 = true;
                }
            }
            k += 1;
        }
    }
    f.signal = band_found || f.carrier_db > 0.0;
    if !f.signal {
        return r;
    }

    // 3. tone comb: periodicity of the spectrum inside the band
    if band_found && f.bw_hz >= 300.0 {
        let p2 = box_smooth(&welch(&y, 4096), 1);
        let bin2 = fs / 4096.0;
        let a = (f.lo_hz / bin2) as usize;
        let b = ((f.hi_hz / bin2) as usize).min(p2.len() - 1);
        let len = b - a + 1;
        let mean = p2[a..=b].iter().sum::<f64>() / len as f64;
        let v: Vec<f64> = p2[a..=b].iter().map(|x| x - mean).collect();
        let var: f64 = v.iter().map(|x| x * x).sum();
        let max_lag = 140.min(len / 3);
        let mut ac = vec![0.0; max_lag + 2];
        for l in 1..(max_lag + 2).min(len) {
            let s: f64 = (0..len - l).map(|i| v[i] * v[i + l]).sum();
            ac[l] = if var > 0.0 { s / var } else { 0.0 };
        }
        let (mut bl, mut bv) = (0usize, 0.0);
        for l in 6..=max_lag {
            if ac[l] > ac[l - 1] && ac[l] >= ac[l + 1] && ac[l] > bv {
                bv = ac[l];
                bl = l;
            }
        }
        if bl > 0 {
            let d = ac[bl - 1] - 2.0 * ac[bl] + ac[bl + 1];
            let off = if d < 0.0 {
                0.5 * (ac[bl - 1] - ac[bl + 1]) / d
            } else {
                0.0
            };
            f.tone_spacing_hz = (bl as f64 + off) * bin2;
            f.comb_score = bv;
            // count the peaks that stand clear of the band average
            let w = 3.max((0.4 * bl as f64) as usize);
            let mut cnt = 0;
            let mut k = a + w;
            while k + w <= b {
                let is_max = (1..=w).all(|j| p2[k - j] <= p2[k] && p2[k + j] <= p2[k]);
                if is_max && p2[k] > mean * 1.1 {
                    cnt += 1;
                }
                k += 1;
            }
            f.n_tones = cnt;
        }
        // two-peak (FSK) signals: the two strongest separated peaks
        if f.bw_hz < 700.0 {
            let mut p1i = a;
            for k in a..=b {
                if p2[k] > p2[p1i] {
                    p1i = k;
                }
            }
            let mut p2i: Option<usize> = None;
            for k in a..=b {
                if (k as f64 - p1i as f64).abs() * bin2 >= 60.0 && p2i.is_none_or(|q| p2[k] > p2[q])
                {
                    p2i = Some(k);
                }
            }
            if let Some(q) = p2i
                && p2[q] > 0.35 * p2[p1i]
            {
                f.shift_hz = (q as f64 - p1i as f64).abs() * bin2;
            }
        }
    }

    // 4. analytic signal in the band: envelope clock, slow envelope modulation, bursts
    let mut z: Vec<Cd> = Vec::new();
    let mut e: Vec<f64> = Vec::new();
    let mut fb = 0.0;
    let fft_n = FftD::new(n);
    if band_found {
        let mut xs: Vec<Cd> = y.iter().map(|&v| Cd::new(v as f64, 0.0)).collect();
        fft_n.forward(&mut xs);
        let ka = ((f.lo_hz - 40.0) / fs * n as f64).max(0.0) as usize;
        let kb = ((fs / 2.0 * 0.98).min(f.hi_hz + 40.0).floor() / fs * n as f64) as usize;
        for (k, v) in xs.iter_mut().enumerate() {
            *v = if k >= ka && k <= kb {
                *v * 2.0
            } else {
                Cd::default()
            };
        }
        fft_n.inverse(&mut xs);
        z = xs;
        e = z.iter().map(|v| v.norm_sqr()).collect();
        let m = e.iter().sum::<f64>() / n as f64;
        let e0 = e.clone();
        for v in &mut e {
            *v -= m;
        }
        let mut ee: Vec<Cd> = e.iter().map(|&v| Cd::new(v, 0.0)).collect();
        fft_n.forward(&mut ee);
        let pe: Vec<f64> = ee[..n / 2].iter().map(|v| v.norm_sqr()).collect();
        let bin_n = fs / n as f64;
        // clock line
        let ca = (40.0 / bin_n) as usize;
        let cb = (3500.0f64.min(fs * 0.4) / bin_n) as usize;
        let mut pk = ca;
        for k in ca..cb {
            if pe[k] > pe[pk] {
                pk = k;
            }
        }
        let win: Vec<f64> = (pk.saturating_sub(400)..(pe.len()).min(pk + 400))
            .filter(|&k| (k as i64 - pk as i64).abs() > 8)
            .map(|k| pe[k])
            .collect();
        let pkv = (pe[pk - 1] + pe[pk] + pe[pk + 1]) / 3.0;
        let med = median_of(&win).max(1e-30);
        f.baud_db = 10.0 * (pkv / med).max(1e-30).log10();
        if f.baud_db >= 10.0 {
            let d = pe[pk - 1] - 2.0 * pe[pk] + pe[pk + 1];
            let off = if d < 0.0 {
                0.5 * (pe[pk - 1] - pe[pk + 1]) / d
            } else {
                0.0
            };
            f.baud_hz = (pk as f64 + off) * bin_n;
            fb = f.baud_hz;
        }
        // slow envelope modulation
        {
            let sa = 2.max((0.5 / bin_n) as usize);
            let sb = (40.0 / bin_n) as usize;
            let mut sp = sa;
            for k in sa..sb {
                if pe[k] > pe[sp] {
                    sp = k;
                }
            }
            let rm = median_of(&pe[sa..(200.0 / bin_n) as usize]).max(1e-30);
            let db = 10.0 * (pe[sp] / rm).max(1e-30).log10();
            if db >= 12.0 {
                f.env_mod_db = db;
                f.env_mod_hz = sp as f64 * bin_n;
            }
        }
        // bursts: 20 ms energy windows
        {
            let w = ((0.02 * fs) as usize).max(1);
            let en: Vec<f64> = e0.chunks_exact(w).map(|c| c.iter().sum()).collect();
            let mut t = en.clone();
            t.sort_by(f64::total_cmp);
            let p10 = t[t.len() / 10];
            let p90 = t[t.len() * 9 / 10];
            if p90 > 2.0 * p10.max(1e-30) {
                let mid = 0.5 * (p10 + p90);
                let mut on = 0;
                let mut was = false;
                for &v in &en {
                    let s = v > mid;
                    on += s as i32;
                    if s && !was {
                        f.bursts += 1;
                    }
                    was = s;
                }
                f.duty = on as f64 / en.len() as f64;
            }
        }
    }

    // 5. single carrier: symbols at the clock, constellation order, repetition period
    let comb_like = f.comb_score >= 0.30 && f.n_tones >= 3;
    if fb >= 100.0 && fb >= f.bw_hz / 2.0 && fb <= f.bw_hz * 1.1 && !z.is_empty() {
        let t_sym = fs / fb;
        let ph = {
            let mut acc = Cd::default();
            for (i, &v) in e.iter().enumerate() {
                acc += Cd::from_polar(v, -2.0 * PI * fb * i as f64 / fs);
            }
            -acc.arg() / (2.0 * PI)
        };
        let w: Vec<Cd> = z
            .iter()
            .enumerate()
            .map(|(i, v)| v * Cd::from_polar(1.0, -2.0 * PI * f.centre_hz * i as f64 / fs))
            .collect();
        let kk = (((n as f64 - 4.0 * t_sym) / t_sym).max(0.0) as usize).min(32768);
        let mut best: Vec<Cd> = Vec::new();
        let mut best_score = -1.0;
        let mut best_order = 99;
        for q in 0..4 {
            let s: Vec<Cd> = (0..kk)
                .map(|k| {
                    let t = (k as f64 + ph + 0.25 * q as f64) * t_sym + 2.0 * t_sym;
                    let i0 = (t.max(0.0) as usize).min(n - 2);
                    let fr = t - i0 as f64;
                    let v = w[i0] * (1.0 - fr) + w[i0 + 1] * fr;
                    let a = v.norm();
                    if a > 1e-12 { v / a } else { Cd::default() }
                })
                .collect();
            let (l2, l4, l8) = (power_line(&s, 2), power_line(&s, 4), power_line(&s, 8));
            let lmax = l2.max(l4).max(l8);
            let thr_l = 40f64.max(0.4 * lmax);
            let ord = if l2 >= thr_l {
                2
            } else if l4 >= thr_l {
                4
            } else if l8 >= thr_l {
                8
            } else {
                99
            };
            if lmax > best_score {
                best_score = lmax;
                best = s;
                best_order = ord;
            }
        }
        f.order = best_order;
        f.order_score = best_score;
        // repetition: autocorrelation of the symbol stream
        let kp = pow2_ceil(2 * kk);
        let mut sv = vec![Cd::default(); kp];
        let mut r0 = 0.0;
        for (o, v) in sv.iter_mut().zip(&best) {
            *o = *v;
            r0 += v.norm_sqr();
        }
        let fk = FftD::new(kp);
        fk.forward(&mut sv);
        for v in &mut sv {
            *v = Cd::new(v.norm_sqr(), 0.0);
        }
        fk.inverse(&mut sv);
        let lmax = 2048.min(kk / 4);
        if lmax >= 8 {
            let mag: Vec<f64> = (8..=lmax).map(|l| sv[l].norm()).collect();
            let mmed = median_of(&mag).max(1e-30);
            let mx = mag.iter().cloned().fold(0.0, f64::max);
            if r0 > 0.0
                && mx / r0 >= 0.08
                && mx >= 5.0 * mmed
                && let Some(i) = mag.iter().position(|&v| v >= 0.7 * mx)
            {
                f.frame_lag_sym = (i + 8) as i32;
                f.frame_corr = mag[i] / r0;
                f.frame_lag_ms = 1000.0 * f.frame_lag_sym as f64 / fb;
            }
        }
    }

    // 6. candidates
    // 6. candidates
    r.cands = candidates(&r.f, comb_like);
    r
}
