// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ROS identifier (port of core/src/ros/ros_detect.cpp): one tone at a time on a fine grid, about 2.25 kHz wide, 4 / 8 /
//! 16 baud. Clean-room, from public descriptions only; nothing of the ROS program was used.
//!
//! The signal's centre is mixed to 0 Hz, filtered and decimated to about 6 kHz; a short-time spectrum (40 ms Hann,
//! 10 ms hop) gives the tone of every frame whose power sits in one tone; consecutive frames on one tone form a
//! segment. The segment frequencies give the tone grid, the span and the grid positions used; the tone changes give
//! the symbol rate.

use crate::common::FftPlan;
use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;

pub struct SubMode {
    pub id: &'static str,
    pub name: &'static str,
    pub baud: f64,
    pub identified: bool,
}

pub const SUB_MODES: [SubMode; 4] = [
    SubMode {
        id: "ros16",
        name: "ROS 16 baud",
        baud: 16.0,
        identified: true,
    },
    SubMode {
        id: "ros8",
        name: "ROS 8 baud",
        baud: 8.0,
        identified: true,
    },
    SubMode {
        id: "ros4",
        name: "ROS 4 baud",
        baud: 4.0,
        identified: true,
    },
    SubMode {
        id: "ros1",
        name: "ROS 1 baud (older versions)",
        baud: 1.0,
        identified: false,
    },
];

#[derive(Debug, Clone, Default)]
pub struct Detection {
    pub valid: bool,
    pub ros: bool,
    pub weak: bool,
    pub score: f64,
    pub sub_id: String,
    pub name: String,
    pub baud: f64,
    pub spacing_hz: f64,
    pub grid_r: f64,
    pub span_hz: f64,
    pub lo_hz: f64,
    pub hi_hz: f64,
    pub purity: f64,
    pub clean_share: f64,
    pub segments: usize,
    pub distinct_tones: usize,
    pub why: String,
}

fn median(mut v: Vec<f64>) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    let m = v.len() / 2;
    v.select_nth_unstable_by(m, |a, b| a.total_cmp(b));
    v[m]
}

fn fir_decimate(y: &[Complex32], fs: f64, fc: f64, trans: f64, d: usize) -> Vec<Complex32> {
    let taps = (((5.5 * fs / trans).ceil() as usize) | 1).min(4001);
    let mut h: Vec<f32> = (0..taps)
        .map(|i| {
            let m = i as f64 - (taps - 1) as f64 / 2.0;
            let sinc = if m == 0.0 {
                2.0 * fc / fs
            } else {
                (2.0 * PI * fc / fs * m).sin() / (PI * m)
            };
            let x = i as f64 / (taps - 1) as f64;
            (sinc * (0.42 - 0.5 * (2.0 * PI * x).cos() + 0.08 * (4.0 * PI * x).cos())) as f32
        })
        .collect();
    let sum: f32 = h.iter().sum();
    for v in h.iter_mut() {
        *v /= sum;
    }
    if y.len() < taps {
        return Vec::new();
    }
    (0..=y.len() - taps)
        .step_by(d)
        .map(|i| y[i..i + taps].iter().zip(&h).map(|(a, b)| *a * *b).sum())
        .collect()
}

#[derive(Clone, Copy, Default)]
struct Seg {
    f: f64,
    w: f64,
    first: usize,
    last: usize,
    n: usize,
}

/// Measures complex samples at `fs` (6 kHz and up, at most about 40 kHz) around `centre` Hz.
pub fn detect(x: &[Complex32], fs: f64, centre: f64, half_width: f64) -> Detection {
    let mut d = Detection::default();
    if !(4000.0..=48000.0).contains(&fs) || x.len() < (fs * 0.5) as usize {
        d.why = "too few samples (half a second at least)".into();
        return d;
    }
    let w = -2.0 * PI * centre / fs;
    let y: Vec<Complex32> = x
        .iter()
        .enumerate()
        .map(|(i, v)| {
            let ph = (w * i as f64).rem_euclid(2.0 * PI);
            *v * Complex32::new(ph.cos() as f32, ph.sin() as f32)
        })
        .collect();
    let hw = half_width.clamp(600.0, 2000.0);
    let d2 = ((fs / 6000f64.max(2.6 * hw)).floor() as usize).max(1);
    let y = fir_decimate(&y, fs, hw + 50.0, 700.0, d2);
    let fsd = fs / d2 as f64;
    let n = (0.040 * fsd).round() as usize;
    let hop = ((0.010 * fsd).round() as usize).max(1);
    let mut nfft = 1;
    while nfft < 8 * n {
        nfft <<= 1;
    }
    if y.len() < n + 10 * hop {
        d.why = "too few samples after filtering".into();
        return d;
    }
    let bin_hz = fsd / nfft as f64;
    let hop_sec = hop as f64 / fsd;
    let kb = (hw / bin_hz).floor() as i64;
    let kp = ((25.0 / bin_hz).round() as i64).max(1);
    let win: Vec<f32> = (0..n)
        .map(|i| (0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / n as f64).cos()) as f32)
        .collect();
    let mut fft = FftPlan::new(nfft);
    let mut b = vec![Complex32::default(); nfft];
    let mut p = vec![0f64; (2 * kb + 1) as usize];
    let frames = (y.len() - n) / hop + 1;
    let mut ff = vec![f64::NAN; frames];
    let mut fw = vec![0f64; frames];
    let mut purities = Vec::new();
    let mut clean = 0;
    for fr in 0..frames {
        b.iter_mut().for_each(|v| *v = Complex32::default());
        for i in 0..n {
            b[i] = y[fr * hop + i] * win[i];
        }
        fft.run(&mut b);
        let mut tot = 0.0;
        let mut pk = -1.0;
        let mut kk = 0i64;
        for k in -kb..=kb {
            let v = b[(k + nfft as i64) as usize % nfft].norm_sqr() as f64;
            p[(k + kb) as usize] = v;
            tot += v;
            if v > pk {
                pk = v;
                kk = k;
            }
        }
        if !(tot > 0.0) {
            continue;
        }
        let med = median(p.clone());
        let nb = med / std::f64::consts::LN_2;
        let mut pe = 0.0;
        let mut np = 0;
        for k in (-kb).max(kk - kp)..=kb.min(kk + kp) {
            pe += p[(k + kb) as usize];
            np += 1;
        }
        let sig_tot = tot - nb * p.len() as f64;
        let sig_pk = pe - nb * np as f64;
        let pur = if sig_tot > 0.0 {
            (sig_pk / sig_tot).min(1.0)
        } else {
            0.0
        };
        if pk < 12.0 * med || pur < 0.3 || kk <= -kb || kk >= kb {
            continue;
        }
        let a = (p[(kk - 1 + kb) as usize] + 1e-30).ln();
        let c0 = (pk + 1e-30).ln();
        let c = (p[(kk + 1 + kb) as usize] + 1e-30).ln();
        let den = a - 2.0 * c0 + c;
        let dk = if den < 0.0 {
            (0.5 * (a - c) / den).clamp(-0.5, 0.5)
        } else {
            0.0
        };
        ff[fr] = (kk as f64 + dk) * bin_hz;
        fw[fr] = pe;
        purities.push(pur);
        clean += 1;
    }
    d.clean_share = clean as f64 / frames as f64;
    d.purity = median(purities);
    if clean < 10 {
        d.why = "no single clear tone in the frames".into();
        return d;
    }
    d.valid = true;
    const GAP: usize = 3;
    let mut segs: Vec<Seg> = Vec::new();
    let mut cur = Seg::default();
    let mut open = false;
    let mut len = 0;
    let close = |cur: &mut Seg, open: &mut bool, len: &mut usize, segs: &mut Vec<Seg>| {
        if *open && *len >= 2 {
            cur.f /= cur.w;
            cur.n = *len;
            segs.push(*cur);
        }
        *open = false;
        *len = 0;
    };
    for fr in 0..frames {
        if ff[fr].is_nan() {
            if open && fr - cur.last > GAP {
                close(&mut cur, &mut open, &mut len, &mut segs);
            }
            continue;
        }
        if open && (ff[fr] - cur.f / cur.w).abs() < 4.0 {
            cur.f += ff[fr] * fw[fr];
            cur.w += fw[fr];
            cur.last = fr;
            len += 1;
            continue;
        }
        close(&mut cur, &mut open, &mut len, &mut segs);
        cur = Seg {
            f: ff[fr] * fw[fr],
            w: fw[fr],
            first: fr,
            last: fr,
            n: 0,
        };
        open = true;
        len = 1;
    }
    close(&mut cur, &mut open, &mut len, &mut segs);
    let lng: Vec<Seg> = segs.iter().copied().filter(|s| s.n >= 3).collect();
    if lng.len() >= 8 {
        segs = lng;
    }
    d.segments = segs.len();
    if segs.len() < 4 {
        d.why = "too few tone segments".into();
        return d;
    }
    // symbol rate: the tone changes fall on a grid of 1 / rate in time
    let mut tc = Vec::new();
    for i in 1..segs.len() {
        if segs[i].first <= segs[i - 1].last + 2 * GAP + 1
            && (segs[i].f - segs[i - 1].f).abs() > 4.0
        {
            tc.push(0.5 * (segs[i].first + segs[i - 1].last) as f64 * hop_sec);
        }
    }
    if tc.len() >= 5 {
        let tspan = tc[tc.len() - 1] - tc[0];
        let dr = 0.05 / (2.0 * PI * tspan.max(1.0));
        let mut rr = Vec::new();
        let mut rv = Vec::new();
        let mut r = 2.0;
        while r <= 40.0 {
            let (mut re, mut im) = (0.0, 0.0);
            for &t in &tc {
                let ph = 2.0 * PI * t * r;
                re += ph.cos();
                im += ph.sin();
            }
            rr.push(r);
            rv.push(re.hypot(im) / tc.len() as f64);
            r += dr;
        }
        let vmax = rv.iter().cloned().fold(0.0, f64::max);
        let mut rate_r = 0.0;
        for i in 1..rv.len().saturating_sub(1) {
            if rv[i] >= 0.85 * vmax && rv[i] >= rv[i - 1] && rv[i] >= rv[i + 1] {
                d.baud = rr[i];
                rate_r = rv[i];
                break;
            }
        }
        if rate_r * (tc.len() as f64).sqrt() < 3.0 {
            d.baud = 0.0;
        }
    }
    // tone grid: the largest spacing on which the segment frequencies sit
    let fq: Vec<f64> = segs.iter().take(200).map(|s| s.f).collect();
    let ds = 0.004;
    let strength = |s: f64| {
        let (mut re, mut im) = (0.0, 0.0);
        for &f in &fq {
            let ph = 2.0 * PI * f / s;
            re += ph.cos();
            im += ph.sin();
        }
        (re, im)
    };
    let nsteps = ((80.0 - 8.0) / ds) as usize + 1;
    let rgrid: Vec<f64> = (0..nsteps)
        .map(|i| {
            let (re, im) = strength(8.0 + i as f64 * ds);
            re.hypot(im) / fq.len() as f64
        })
        .collect();
    let rmax = rgrid.iter().cloned().fold(0.0, f64::max);
    let mut best = 0;
    for i in 1..rgrid.len() - 1 {
        if rgrid[i] >= 0.85 * rmax && rgrid[i] >= rgrid[i - 1] && rgrid[i] >= rgrid[i + 1] {
            best = i;
        }
    }
    d.spacing_hz = 8.0 + best as f64 * ds;
    d.grid_r = rgrid[best];
    {
        let (re, im) = strength(d.spacing_hz);
        let rf = d.spacing_hz * im.atan2(re) / (2.0 * PI);
        let mut idx: Vec<i64> = fq
            .iter()
            .map(|f| ((f - rf) / d.spacing_hz).round() as i64)
            .collect();
        idx.sort_unstable();
        idx.dedup();
        d.distinct_tones = idx.len();
    }
    let mut sf = fq.clone();
    sf.sort_by(|a, b| a.total_cmp(b));
    let cut = if sf.len() >= 12 { 1 } else { 0 };
    d.lo_hz = sf[cut];
    d.hi_hz = sf[sf.len() - 1 - cut];
    d.span_hz = d.hi_hz - d.lo_hz;
    let s = d.segments;
    let exp_span = 2234.0 * (s as f64 - 1.0) / (s as f64 + 1.0);
    let grid = (12.0..=20.0).contains(&d.spacing_hz)
        && d.grid_r >= 0.4
        && d.grid_r * (s as f64).sqrt() >= 4.0;
    let span = d.span_hz >= 0.55 * exp_span && d.span_hz <= 2700.0;
    let single = d.purity >= 0.4;
    let many = d.distinct_tones >= (s / 3).clamp(5, 20);
    let sub = SUB_MODES
        .iter()
        .rfind(|m| m.identified && d.baud > 0.0 && (d.baud / m.baud - 1.0).abs() < 0.18);
    d.why = format!(
        "{s} tone segments, grid {:.2} Hz (R {:.2}), span {:.0} Hz, {} grid positions, purity {:.2}, rate {:.2} Bd",
        d.spacing_hz, d.grid_r, d.span_hz, d.distinct_tones, d.purity, d.baud
    );
    let fail = if !grid {
        Some("no fine tone grid (12 to 20 Hz)")
    } else if !span {
        Some("not about 2.2 kHz wide")
    } else if !single {
        Some("more than one tone at a time")
    } else if !many {
        Some("too few different tones")
    } else if s < 6 {
        Some("too few symbols")
    } else {
        None
    };
    if let Some(f) = fail {
        d.why += "; ";
        d.why += f;
        return d;
    }
    d.ros = true;
    d.weak = s < 14 || sub.is_none();
    match sub {
        Some(m) => {
            d.sub_id = m.id.into();
            d.name = m.name.into();
        }
        None => {
            d.name = format!(
                "ROS-like (rate {:.1} Bd is not a reported sub-mode)",
                d.baud
            )
        }
    }
    d.score = (0.45 * d.grid_r
        + 0.25 * (d.span_hz / 2000.0).min(1.0)
        + 0.15 * (s as f64 / 20.0).min(1.0)
        + if sub.is_some() { 0.15 } else { 0.0 })
    .min(1.0);
    d
}
