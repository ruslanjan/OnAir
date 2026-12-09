// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Military / government HF waveform identifier: measures the physical layer of an audio-rate signal (occupied band,
//! baud rate, tone comb, constellation order, frame periodicity, pilots, bursts) and ranks candidate waveforms.
//! IDENTIFICATION ONLY: nothing is decoded, no message content is read and no encryption is touched. The candidates are
//! estimates from measured features, not decoder results. Clean-room in the C++ (written from the published
//! physical-layer parameters only); port of core/src/milhf/milhf_rx.cpp.

use crate::common::{Cd, FftD};
use std::f64::consts::PI;

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Features {
    /// Something above the noise floor.
    pub signal: bool,
    pub snr_db: f64,
    pub lo_hz: f64,
    pub hi_hz: f64,
    pub bw_hz: f64,
    pub centre_hz: f64,
    /// Envelope clock line (0: none) and its height over its surroundings.
    pub baud_hz: f64,
    pub baud_db: f64,
    /// Constellation guess at the baud: 2, 4, 8, 99 (higher or unclear), 0 (not tried).
    pub order: i32,
    pub order_score: f64,
    /// Repetition period of the symbol stream, symbols; 0 none.
    pub frame_lag_sym: i32,
    pub frame_lag_ms: f64,
    pub frame_corr: f64,
    pub n_tones: i32,
    pub tone_spacing_hz: f64,
    pub comb_score: f64,
    /// Two-peak signals: the distance of the peaks.
    pub shift_hz: f64,
    pub pilot605: bool,
    pub pilot605_db: f64,
    pub sync2915: bool,
    pub carrier_hz: f64,
    pub carrier_db: f64,
    pub env_mod_hz: f64,
    pub env_mod_db: f64,
    /// Fraction of time on and number of bursts (0 bursts: continuous).
    pub duty: f64,
    pub bursts: i32,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Candidate {
    pub name: String,
    /// 0..1, an estimate.
    pub conf: f32,
    pub basis: String,
    pub note: String,
    pub url: String,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct AnalysisResult {
    pub f: Features,
    /// Best first; empty when no signal.
    pub cands: Vec<Candidate>,
}

/// Welch power spectrum, Hann window, 50 % overlap (nfft/2+1 bins, linear power).
fn welch(x: &[f32], nfft: usize) -> Vec<f64> {
    let mut p = vec![0.0; nfft / 2 + 1];
    if nfft < 2 || x.len() < nfft {
        return p;
    }
    let w: Vec<f64> = (0..nfft)
        .map(|i| 0.5 - 0.5 * (2.0 * PI * i as f64 / nfft as f64).cos())
        .collect();
    let fft = FftD::new(nfft);
    let mut b = vec![Cd::default(); nfft];
    let mut cnt = 0;
    let mut s = 0;
    while s + nfft <= x.len() {
        for i in 0..nfft {
            b[i] = Cd::new(x[s + i] as f64 * w[i], 0.0);
        }
        fft.forward(&mut b);
        for k in 0..=nfft / 2 {
            p[k] += b[k].norm_sqr();
        }
        cnt += 1;
        s += nfft / 2;
    }
    if cnt > 0 {
        for v in &mut p {
            *v /= cnt as f64;
        }
    }
    p
}

fn box_smooth(v: &[f64], half: usize) -> Vec<f64> {
    (0..v.len())
        .map(|i| {
            let a = i.saturating_sub(half);
            let b = (v.len() - 1).min(i + half);
            v[a..=b].iter().sum::<f64>() / (b - a + 1) as f64
        })
        .collect()
}

fn median_of(v: &[f64]) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    let mut t = v.to_vec();
    let m = t.len() / 2;
    t.select_nth_unstable_by(m, f64::total_cmp);
    t[m]
}

fn close_to(x: f64, target: f64, tol: f64) -> f64 {
    (1.0 - (x - target).abs() / tol).max(0.0)
}

fn pow2_floor(n: usize) -> usize {
    let mut p = 1;
    while p * 2 <= n {
        p *= 2;
    }
    p
}
fn pow2_ceil(n: usize) -> usize {
    n.max(1).next_power_of_two()
}

/// Largest |P|^2 over its mean for the M-th power of the symbols (a line means the points sit on M phases).
fn power_line(s: &[Cd], m: i32) -> f64 {
    let kp = pow2_ceil(s.len());
    let mut p = vec![Cd::default(); kp];
    for (o, v) in p.iter_mut().zip(s) {
        *o = v.powi(m);
    }
    FftD::new(kp).forward(&mut p);
    let mut mx = 0f64;
    let mut sum = 0.0;
    for v in &p {
        let e = v.norm_sqr();
        mx = mx.max(e);
        sum += e;
    }
    if sum > 0.0 {
        mx / (sum / kp as f64)
    } else {
        0.0
    }
}

/// Averaged power spectrum in dB (nfft/2+1 bins), for the spectrogram.
pub fn psd_db(x: &[f32], nfft: usize) -> Vec<f32> {
    if x.len() < nfft || nfft < 16 {
        return Vec::new();
    }
    welch(x, nfft)
        .iter()
        .map(|p| (10.0 * (p + 1e-20).log10()) as f32)
        .collect()
}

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
    let f = r.f.clone();
    let mut cands: Vec<Candidate> = Vec::new();
    let mut add = |name: &str, conf: f64, basis: &str, note: &str, url: &str| {
        if conf < 0.15 {
            return;
        }
        cands.push(Candidate {
            name: name.into(),
            conf: conf.min(0.95) as f32,
            basis: basis.into(),
            note: note.into(),
            url: url.into(),
        });
    };
    let sigid4285 = "https://www.sigidwiki.com/wiki/STANAG_4285";
    let single = f.baud_hz > 0.0
        && f.baud_hz >= f.bw_hz / 2.0
        && f.baud_hz <= f.bw_hz * 1.1
        && f.bw_hz >= 1000.0;
    if single {
        let valid_order = matches!(f.order, 2 | 4 | 8);
        let base = 0.40 * close_to(f.baud_hz, 2400.0, 80.0)
            + 0.20 * close_to(f.centre_hz, 1800.0, 200.0)
            + 0.15
                * if (2000.0..=3300.0).contains(&f.bw_hz) {
                    1.0
                } else {
                    0.0
                }
            + 0.15 * if valid_order { 1.0 } else { 0.0 }
            + 0.10 * if f.baud_db >= 15.0 { 1.0 } else { 0.0 };
        let basis = format!(
            "{:.0} Bd, band {:.0} - {:.0} Hz (centre {:.0}), order {}, repeat {}",
            f.baud_hz,
            f.lo_hz,
            f.hi_hz,
            f.centre_hz,
            if f.order == 99 {
                "high/unclear".to_string()
            } else {
                f.order.to_string()
            },
            if f.frame_lag_sym != 0 {
                format!("{} sym", f.frame_lag_sym)
            } else {
                "none".into()
            }
        );
        if close_to(f.baud_hz, 2400.0, 80.0) > 0.0 {
            let l256 = (f.frame_lag_sym - 256).abs() <= 1;
            let l48 = f.frame_lag_sym == 48 || f.frame_lag_sym == 96;
            add(
                "2400 Bd serial-tone PSK family",
                base * 0.9,
                &basis,
                "Single-carrier 2400 symbols/s on a 1800 Hz sub-carrier: STANAG 4285, MIL-STD-188-110A/B, STANAG 4539 and others share this physical layer; the repeat period and constellation separate them.",
                sigid4285,
            );
            add(
                "STANAG 4285",
                base * if l256 { 1.0 } else { 0.45 },
                &basis,
                "HF modem, 2400 Bd, BPSK/QPSK/8-PSK, 256-symbol frames (80 known + data) at 106.7 ms. STANAG 5066 data-link users often ride on it (identification of the PHY only).",
                sigid4285,
            );
            add(
                "MIL-STD-188-110A serial tone",
                base * if l48 { 1.0 } else { 0.40 },
                &basis,
                "US HF serial-tone modem, 2400 Bd 8-PSK, known probe symbols between data blocks. Also used under STANAG 5066 (PHY only).",
                "https://en.wikipedia.org/wiki/MIL-STD-188",
            );
            add(
                "MIL-STD-188-110B / STANAG 4539 high rate",
                base * if f.order == 99 { 0.80 } else { 0.22 },
                &basis,
                "Same 2400 Bd tone with higher-order QAM for up to 12.8 kbit/s: a constellation that is not 2/4/8-PSK points here.",
                "https://en.wikipedia.org/wiki/MIL-STD-188",
            );
            add(
                "STANAG 4481 burst (unverified match)",
                base * if f.duty < 0.7 { 0.35 } else { 0.12 },
                &basis,
                "NATO HF burst waveform; only the single-tone burst structure is checked here.",
                sigid4285,
            );
            add(
                "3G-ALE burst (8-PSK, 2400 Bd)",
                base * if f.bursts >= 1 && f.duty < 0.85 {
                    0.70
                } else {
                    0.10
                },
                &basis,
                "Third-generation ALE uses the same 2400 Bd 8-PSK in short bursts; see the HF ALE mode for 2G-ALE.",
                "https://en.wikipedia.org/wiki/Automatic_link_establishment",
            );
        }
    }
    if f.pilot605 || (comb_like && (f.tone_spacing_hz - 110.0).abs() < 8.0) {
        let c = 0.35 * if f.pilot605 { 1.0 } else { 0.0 }
            + 0.30 * close_to(f.tone_spacing_hz, 110.0, 12.0)
            + 0.15
                * if (12..=22).contains(&f.n_tones) {
                    1.0
                } else {
                    0.0
                }
            + 0.10 * if comb_like { 1.0 } else { 0.0 }
            + 0.10 * if f.sync2915 { 1.0 } else { 0.0 };
        let b = format!(
            "605 Hz tone {} ({:.0} dB), {} peaks, spacing {:.0} Hz{}",
            if f.pilot605 { "yes" } else { "no" },
            f.pilot605_db,
            f.n_tones,
            f.tone_spacing_hz,
            if f.sync2915 { ", 2915 Hz tone" } else { "" }
        );
        add(
            "Link 11 CLEW (parallel tones)",
            c,
            &b,
            "HF Link 11 conventional waveform: a comb of DPSK tones with a Doppler tone at 605 Hz and a sync tone at 2915 Hz; the single-tone SLEW variant is a different, serial waveform. Tone count and baud are estimates.",
            "https://en.wikipedia.org/wiki/Link_11",
        );
    }
    if comb_like || f.shift_hz > 0.0 {
        if comb_like && (f.tone_spacing_hz - 250.0).abs() < 35.0 {
            let c = 0.40 * close_to(f.tone_spacing_hz, 250.0, 35.0)
                + 0.25
                    * if (6..=9).contains(&f.n_tones) {
                        1.0
                    } else {
                        0.0
                    }
                + 0.15
                    * if (1500.0..=2400.0).contains(&f.bw_hz) {
                        1.0
                    } else {
                        0.0
                    }
                + 0.20 * if f.bursts >= 1 { 1.0 } else { 0.0 };
            let b = format!(
                "{} tones, spacing {:.0} Hz, {} bursts, band {:.0} Hz",
                f.n_tones, f.tone_spacing_hz, f.bursts, f.bw_hz
            );
            add(
                "2G-ALE (8-FSK, 125 Bd)",
                c,
                &b,
                "Automatic link establishment calls and soundings: 8 tones, 250 Hz apart. The decoder is the HF ALE mode.",
                "https://en.wikipedia.org/wiki/Automatic_link_establishment",
            );
        }
        if comb_like && f.n_tones >= 28 && (f.tone_spacing_hz - 40.0).abs() < 8.0 {
            let b = format!(
                "{} tones, spacing {:.0} Hz, band {:.0} Hz",
                f.n_tones, f.tone_spacing_hz, f.bw_hz
            );
            add(
                "CIS-36-50 (36-tone MFSK)",
                0.35 + 0.35 * close_to(f.tone_spacing_hz, 40.0, 8.0)
                    + 0.2 * close_to(f.n_tones as f64, 36.0, 10.0),
                &b,
                "Russian-origin 36-tone, 50 Bd MFSK; identified here by tone count and spacing only (unverified figures).",
                "https://www.sigidwiki.com/wiki/CIS-36-50",
            );
        } else if comb_like
            && (8..=16).contains(&f.n_tones)
            && (f.tone_spacing_hz - 110.0).abs() >= 8.0
            && (f.tone_spacing_hz - 250.0).abs() >= 35.0
        {
            let b = format!(
                "{} tones, spacing {:.0} Hz, band {:.0} Hz",
                f.n_tones, f.tone_spacing_hz, f.bw_hz
            );
            add(
                "Multi-tone MFSK (CIS-12 / Chinese-style, unverified)",
                0.20 + 0.45 * f.comb_score.min(1.0),
                &b,
                "A regular set of 8 to 16 tones. Several state MFSK systems look like this; tone spacing and rate are the only evidence.",
                "https://www.sigidwiki.com/wiki/Category:Military_Signals",
            );
        }
        if f.shift_hz > 0.0 && f.bw_hz < 700.0 {
            let b = format!(
                "two peaks {:.0} Hz apart, band {:.0} Hz",
                f.shift_hz, f.bw_hz
            );
            add(
                "PACTOR-I / 200 Bd FSK (200 Hz shift)",
                0.55 * close_to(f.shift_hz, 200.0, 40.0) + 0.1,
                &b,
                "Two-tone FSK with a 200 Hz shift (PACTOR-I is 100 or 200 Bd); identification by shift only. Open the PACTOR-I mode to try to read it; PACTOR-II, -III and -IV are proprietary and not supported.",
                "https://en.wikipedia.org/wiki/PACTOR",
            );
            if f.baud_hz > 0.0 && (f.baud_hz - 100.0).abs() < 15.0 {
                add(
                    "PACTOR-II-like (100 Bd DPSK, narrow)",
                    0.30 + 0.2 * close_to(f.baud_hz, 100.0, 15.0),
                    &b,
                    "A 100 baud clock in a band of a few hundred Hz; PACTOR-II uses two DPSK carriers 100 Hz apart (unverified match).",
                    "https://en.wikipedia.org/wiki/PACTOR",
                );
            }
        }
    }
    if f.carrier_db >= 15.0 && !single && !comb_like {
        let b = format!(
            "carrier {:.0} Hz ({:.0} dB over its surroundings), envelope modulation {}",
            f.carrier_hz,
            f.carrier_db,
            if f.env_mod_db > 0.0 {
                format!("{} Hz", f.env_mod_hz.round() as i64)
            } else {
                "none".into()
            }
        );
        if f.env_mod_db >= 12.0 && f.env_mod_hz >= 1.0 {
            add(
                "Buzzer (UVB-76 style: carrier with a periodic buzz)",
                0.30 + 0.30 * ((f.carrier_db - 15.0) / 20.0).min(1.0)
                    + 0.15 * ((f.env_mod_db - 12.0) / 15.0).min(1.0),
                &b,
                "AM/USB voice-channel carrier with a steady repetitive buzz or tone; only the carrier and the buzz rate are measured, nothing is decoded.",
                "https://www.sigidwiki.com/wiki/UVB-76",
            );
        }
        add(
            "AM voice / numbers-station style carrier",
            0.30 + 0.2 * ((f.carrier_db - 15.0) / 20.0).min(1.0),
            &b,
            "A steady carrier with voice-band energy and no digital clock. Tones only; voice content is not decoded.",
            "https://www.sigidwiki.com/wiki/Category:Military_Signals",
        );
    }
    if cands.is_empty() && f.signal {
        cands.push(Candidate {
            name: "Unclassified signal".into(),
            conf: 0.10,
            basis: format!(
                "band {:.0} - {:.0} Hz ({:.0} Hz wide), SNR {:.0} dB",
                f.lo_hz, f.hi_hz, f.bw_hz, f.snr_db
            ),
            note: "Something is there, but none of the known physical-layer patterns match.".into(),
            url: String::new(),
        });
    }
    cands.sort_by(|a, b| b.conf.total_cmp(&a.conf));
    cands.truncate(6);
    r.cands = cands;
    r
}
