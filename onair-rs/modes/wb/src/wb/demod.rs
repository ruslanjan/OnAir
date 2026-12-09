// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Digital demodulation of a band brought to baseband (ASK, 2-FSK, 4-FSK,
//! MSK / GMSK, BPSK, QPSK, 8PSK, and 16-QAM which is new here): the soft
//! stream, the symbol clock, the carrier loop, decisions, SNR from the
//! clusters, the constellation and the eye. Port of core/src/wb/wb_demod.cpp.
//! Also the modulation guess (the C++ app used its signal identifier).

use super::Kind;
use super::signal::qam_level;
use crate::common::{FftBox, boxcar, filter_c, filter_r, interp, phase_step, rrc_taps};
use onair_core::Complex32;
use std::f64::consts::PI;

#[derive(Clone, Debug)]
pub struct DemodParams {
    pub kind: Kind,
    pub baud: f64,
    pub carrier_recovery: bool,
    /// Gardner-style timing loop (else the best fixed phase only).
    pub clock_loop: bool,
    /// Loop bandwidths as a fraction of the symbol rate.
    pub loop_bw: f64,
    /// PSK / QAM matched filter roll-off (0: a boxcar over one symbol).
    pub rolloff: f64,
    pub differential: bool,
    pub invert: bool,
    /// FSK / ASK: the band kept before the discriminator, Hz (0: all).
    pub bw_hz: f64,
}

impl Default for DemodParams {
    fn default() -> Self {
        DemodParams {
            kind: Kind::Fsk2,
            baud: 1200.0,
            carrier_recovery: true,
            clock_loop: true,
            loop_bw: 0.02,
            rolloff: 0.35,
            differential: false,
            invert: false,
            bw_hz: 0.0,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct DemodResult {
    pub ok: bool,
    pub msg: String,
    pub baud: f64,
    pub sps: f64,
    pub cfo_hz: f64,
    pub snr_db: f64,
    pub dev_hz: f64,
    pub bits_per_symbol: usize,
    pub bits: Vec<u8>,
    pub symbols: usize,
    /// PSK / QAM symbols after the loops, unit power.
    pub constellation: Vec<Complex32>,
    /// FSK / ASK soft symbols.
    pub soft: Vec<f32>,
    pub levels: Vec<f32>,
    /// Eye traces of `eye_len` points each.
    pub eye: Vec<f32>,
    pub eye_len: usize,
}

fn mean_power(z: &[Complex32]) -> f64 {
    z.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / z.len().max(1) as f64
}

pub struct Timing {
    pub t: Vec<f64>,
    pub s: Vec<Complex32>,
    pub sps: f64,
}

/// Symbol instants: the best phase from the first symbols, then (with
/// `clock_loop`) a Gardner-style loop that follows a clock-rate offset.
pub fn recover_timing(z: &[Complex32], sps: f64, clock_loop: bool, loop_bw: f64) -> Timing {
    let mut r = Timing {
        t: Vec::new(),
        s: Vec::new(),
        sps,
    };
    let n = z.len();
    if !(sps > 1.0) || (n as f64) < 8.0 * sps {
        return r;
    }
    let max_syms = (4000usize).min((n as f64 / sps) as usize - 2);
    let (mut best_m, mut best_phi) = (-1.0, 0.0);
    for p in 0..32 {
        let phi = sps * p as f64 / 32.0;
        let m: f64 = (1..max_syms)
            .map(|k| interp(z, phi + k as f64 * sps).norm_sqr() as f64)
            .sum();
        if m > best_m {
            best_m = m;
            best_phi = phi;
        }
    }
    let pw = mean_power(z).max(1e-20);
    let mut t = best_phi + sps;
    let mut integ = 0.0;
    let g = loop_bw.max(0.0005);
    let (kp, ki) = (4.0 * 0.707 * g, 4.0 * g * g);
    let mut prev = interp(z, t - sps);
    let mut step = sps;
    let cap = (n as f64 / sps * 1.2) as usize + 16;
    while t < n as f64 - 2.0 && r.t.len() < cap {
        let cur = interp(z, t);
        if clock_loop {
            let mid = interp(z, t - step / 2.0);
            let e = (((cur - prev) * mid.conj()).re as f64 / pw).clamp(-1.0, 1.0);
            integ = (integ + ki * e).clamp(-0.05, 0.05);
            step = (sps * (1.0 - (kp * e + integ))).clamp(sps * 0.9, sps * 1.1);
        }
        r.t.push(t);
        r.s.push(cur);
        prev = cur;
        t += step;
    }
    // the mean spacing over the second half (after the loop has pulled in)
    if r.t.len() > 3 {
        let h = r.t.len() / 2;
        r.sps = (r.t[r.t.len() - 1] - r.t[h]) / (r.t.len() - 1 - h) as f64;
    }
    r
}

/// k level centres of `v` (k-means in one dimension), sorted.
pub fn level_centres(v: &[f32], k: usize) -> Vec<f32> {
    let mut s: Vec<f32> = v.iter().cloned().filter(|x| x.is_finite()).collect();
    s.sort_by(|a, b| a.total_cmp(b));
    if s.is_empty() || k == 0 {
        return vec![0.0; k];
    }
    let mut c: Vec<f32> = (0..k)
        .map(|i| {
            let q = 0.05
                + 0.9
                    * if k == 1 {
                        0.5
                    } else {
                        i as f64 / (k - 1) as f64
                    };
            s[(q * (s.len() - 1) as f64) as usize]
        })
        .collect();
    for _ in 0..25 {
        let mut sum = vec![0f64; k];
        let mut cnt = vec![0usize; k];
        for &x in &s {
            let b = nearest(&c, x);
            sum[b] += x as f64;
            cnt[b] += 1;
        }
        for i in 0..k {
            if cnt[i] > 0 {
                c[i] = (sum[i] / cnt[i] as f64) as f32;
            }
        }
        c.sort_by(|a, b| a.total_cmp(b));
    }
    c
}

pub fn nearest(c: &[f32], x: f32) -> usize {
    let mut b = 0;
    for i in 1..c.len() {
        if (x - c[i]).abs() < (x - c[b]).abs() {
            b = i;
        }
    }
    b
}

/// Signal over the clusters' spread, dB, for levels `c` of soft values `v`.
pub fn cluster_snr(v: &[f32], c: &[f32]) -> f64 {
    if c.len() < 2 {
        return 0.0;
    }
    let mut var = 0f64;
    for &x in v {
        let l = nearest(c, x);
        var += ((x - c[l]) as f64).powi(2);
    }
    var /= v.len().max(1) as f64;
    // half the smallest spacing
    let half = c
        .windows(2)
        .map(|w| (w[1] - w[0]) as f64)
        .fold(f64::MAX, f64::min)
        / 2.0;
    10.0 * (half * half / var.max(1e-20)).max(1e-6).log10()
}

/// The frequency of the strongest line of x^m (the carrier of an m-ary
/// PSK times m), Hz / m. `amp`: keep the amplitude (QAM) or not (PSK).
pub fn mth_power_cfo(x: &[Complex32], rate: f64, m: u32, amp: bool) -> (f64, f64) {
    let l = 1usize << ((x.len().min(1 << 18) as f64).log2().floor() as u32).max(4);
    if x.len() < l || l < 16 {
        return (0.0, 0.0);
    }
    let mut u: Vec<Complex32> = (0..l)
        .map(|i| {
            let v = x[i];
            let a = v.norm();
            let v = if amp {
                v
            } else if a > 0.0 {
                v / a
            } else {
                Complex32::default()
            };
            let mut q = v;
            for _ in 1..m {
                q *= v;
            }
            q * (0.5 - 0.5 * (2.0 * PI * i as f64 / l as f64).cos()) as f32
        })
        .collect();
    FftBox::new(l).run(&mut u);
    let mags: Vec<f64> = u.iter().map(|v| v.norm_sqr() as f64).collect();
    let mut best = 0;
    for i in 0..l {
        if mags[i] > mags[best] {
            best = i;
        }
    }
    // a line stands over its neighbourhood (a broad hump of x^m near DC is not a line)
    let w = (l / 64).max(16) as i64;
    let mut nb: Vec<f32> = (-w..=w)
        .filter(|d| d.abs() > 3)
        .map(|d| mags[(best as i64 + d).rem_euclid(l as i64) as usize] as f32)
        .collect();
    let med = crate::common::percentile(&mut nb, 0.5) as f64;
    let lg = |i: i64| (mags[i.rem_euclid(l as i64) as usize]).max(1e-30).ln();
    let (a, b, c) = (lg(best as i64 - 1), lg(best as i64), lg(best as i64 + 1));
    let den = a - 2.0 * b + c;
    let off = if den.abs() > 1e-12 {
        0.5 * (a - c) / den
    } else {
        0.0
    };
    let mut bin = best as f64 + off;
    if bin > l as f64 / 2.0 {
        bin -= l as f64;
    }
    (
        bin * rate / l as f64 / m as f64,
        10.0 * (mags[best] / med.max(1e-30)).log10(),
    )
}

fn rotate(x: &mut [Complex32], rate: f64, f: f64) {
    let w = -2.0 * PI * f / rate;
    for (i, v) in x.iter_mut().enumerate() {
        let p = (w * i as f64) % (2.0 * PI);
        *v *= Complex32::new(p.cos() as f32, p.sin() as f32);
    }
}

/// Demodulate the baseband `x` (rate `rate`, the signal near DC).
pub fn demodulate(x: &[Complex32], rate: f64, p: &DemodParams) -> DemodResult {
    let mut r = DemodResult {
        baud: p.baud,
        ..DemodResult::default()
    };
    let n = x.len();
    if n < 64 || !(rate > 0.0) {
        r.msg = "too short".into();
        return r;
    }
    if !(p.baud > 0.0) || !p.kind.has_bits() {
        r.msg = "no baud rate, or not a digital kind".into();
        return r;
    }
    let sps = rate / p.baud;
    if sps < 3.5 {
        r.msg = "the baseband rate is too low for this baud rate".into();
        return r;
    }
    let k = p.kind;
    let coherent = k.is_psk() || k == Kind::Qam16;
    let m: u32 = match k {
        Kind::Bpsk => 2,
        Kind::Psk8 => 8,
        _ => 4,
    };
    let z: Vec<Complex32>;
    if coherent {
        let mut w = x.to_vec();
        let mut cfo = 0.0;
        if p.carrier_recovery {
            cfo = mth_power_cfo(x, rate, m, k == Kind::Qam16).0;
            rotate(&mut w, rate, cfo);
        }
        z = filter_c(
            &w,
            &if p.rolloff > 0.0 {
                rrc_taps(p.rolloff, sps, 10)
            } else {
                boxcar(sps)
            },
        );
        r.cfo_hz = cfo;
    } else {
        // the band only: a discriminator in wide noise clicks
        let pre;
        let x = if p.bw_hz > 0.0 && p.bw_hz < 0.9 * rate {
            let c = 0.5 * p.bw_hz / rate;
            pre = filter_c(
                x,
                &onair_dsp::fir::lowpass_taps(c as f32, (0.3 * c).max(0.002) as f32),
            );
            &pre[..]
        } else {
            x
        };
        let mut y: Vec<f32> = if k == Kind::Ask {
            x.iter().map(|v| v.norm()).collect()
        } else {
            let mut y = vec![0f32; n];
            for i in 1..n {
                y[i] = (phase_step(x[i - 1], x[i]) as f64 * rate / (2.0 * PI)) as f32;
            }
            y[0] = y.get(1).copied().unwrap_or(0.0);
            y
        };
        let cut = match k {
            Kind::Ask => 0.8,
            Kind::Msk | Kind::Gmsk => 0.6,
            _ => 0.7,
        };
        let fcn = (cut * p.baud / rate).min(0.45);
        y = filter_r(
            &y,
            &onair_dsp::fir::lowpass_taps(fcn as f32, (fcn * 0.8).max(0.01) as f32),
        );
        let mean = y.iter().map(|&v| v as f64).sum::<f64>() / n as f64;
        y.iter_mut().for_each(|v| *v = (*v as f64 - mean) as f32);
        r.cfo_hz = if k == Kind::Ask { 0.0 } else { mean };
        z = y.iter().map(|&v| Complex32::new(v, 0.0)).collect();
    }
    let tm = recover_timing(&z, sps, p.clock_loop, p.loop_bw);
    if tm.s.len() < 8 {
        r.msg = "too few symbols".into();
        return r;
    }
    r.sps = tm.sps;
    r.baud = rate / tm.sps;
    let ns = tm.s.len();
    r.symbols = ns;
    let half = 16usize;
    let estep = (ns / 300).max(1);
    if coherent {
        let pw = (tm.s.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / ns as f64)
            .sqrt()
            .max(1e-20);
        let g = p.loop_bw.max(0.0005);
        let (kp, ki) = (4.0 * 0.707 * g, 4.0 * g * g);
        let qam = k == Kind::Qam16;
        let qs = 1.0 / 10f32.sqrt(); // 16-QAM unit power
        let decide = |s: Complex32| -> Complex32 {
            if qam {
                let q = |v: f32| ((v / qs + 3.0) / 2.0).round().clamp(0.0, 3.0) * 2.0 - 3.0;
                Complex32::new(q(s.re) * qs, q(s.im) * qs)
            } else {
                let ph = s.im.atan2(s.re) as f64;
                let a = match m {
                    2 => (ph / PI).round() * PI,
                    4 => ((ph - PI / 4.0) / (PI / 2.0)).round() * PI / 2.0 + PI / 4.0,
                    _ => (ph / (PI / 4.0)).round() * PI / 4.0,
                };
                Complex32::new(a.cos() as f32, a.sin() as f32)
            }
        };
        let mth = |s: Complex32| {
            let mut q = s;
            for _ in 1..m {
                q *= s;
            }
            q
        };
        let (mut th, mut fr) = (0.0f64, 0.0f64);
        if p.carrier_recovery {
            let acc: Complex32 = tm.s.iter().take(256).map(|&s| mth(s)).sum();
            let a = if m == 4 { -acc } else { acc };
            th = a.im.atan2(a.re) as f64 / m as f64;
        }
        let mut thetas = Vec::with_capacity(ns);
        let mut sy = Vec::with_capacity(ns);
        for (i, &s0) in tm.s.iter().enumerate() {
            let s = s0 / pw as f32 * Complex32::new(th.cos() as f32, -th.sin() as f32);
            sy.push(s);
            thetas.push(th);
            if p.carrier_recovery {
                // M-th power error for PSK; decision directed for QAM after the first symbols
                let e = if qam && i >= 64 {
                    let d = s * decide(s).conj();
                    d.im.atan2(d.re) as f64
                } else {
                    let q = mth(s);
                    let q = if m == 4 { -q } else { q };
                    q.im.atan2(q.re) as f64 / m as f64
                };
                fr += ki * e;
                th += kp * e + fr;
            }
        }
        r.cfo_hz += if p.carrier_recovery {
            fr * r.baud / (2.0 * PI)
        } else {
            0.0
        };
        r.bits_per_symbol = match k {
            Kind::Bpsk => 1,
            Kind::Qpsk => 2,
            Kind::Psk8 => 3,
            _ => 4,
        };
        let mut ev = 0f64;
        let mut prev = 0usize;
        for &s in &sy {
            let d = decide(s);
            ev += (s - d).norm_sqr() as f64;
            if qam {
                let lv = |v: f32| (((v / qs + 3.0) / 2.0).round().clamp(0.0, 3.0)) as usize;
                // levels -3 -1 +1 +3 carry 00 01 11 10
                const B: [[u8; 2]; 4] = [[0, 0], [0, 1], [1, 1], [1, 0]];
                let (i, q) = (B[lv(d.re)], B[lv(d.im)]);
                debug_assert_eq!(qam_level(i[0], i[1]), (lv(d.re) * 2) as f32 - 3.0);
                r.bits.extend_from_slice(&[i[0], i[1], q[0], q[1]]);
                continue;
            }
            let ph = d.im.atan2(d.re) as f64;
            let idx = match m {
                2 => usize::from(d.re <= 0.0),
                4 => (((ph - PI / 4.0) / (PI / 2.0)).round() as i64).rem_euclid(4) as usize,
                _ => ((ph / (PI / 4.0)).round() as i64).rem_euclid(8) as usize,
            };
            let mut dd = idx;
            if p.differential {
                dd = (idx + m as usize - prev) % m as usize;
                prev = idx;
            }
            let v = match m {
                2 => usize::from(dd == 0),
                4 => [0, 2, 3, 1][dd],
                _ => dd ^ (dd >> 1),
            };
            for b in (0..r.bits_per_symbol).rev() {
                r.bits.push(((v >> b) & 1) as u8);
            }
        }
        ev /= ns as f64;
        r.snr_db = -10.0 * ev.max(1e-9).log10();
        r.constellation = sy.iter().take(20000).cloned().collect();
        r.eye_len = 2 * half + 1;
        let mut i = 2;
        while i + 2 < ns {
            let rot = Complex32::new(thetas[i].cos() as f32, -thetas[i].sin() as f32) / pw as f32;
            for j in -(half as i64)..=half as i64 {
                r.eye
                    .push((interp(&z, tm.t[i] + j as f64 / half as f64 * tm.sps) * rot).re);
            }
            i += estep;
        }
        r.ok = true;
        return r;
    }
    let soft: Vec<f32> = tm.s.iter().map(|v| v.re).collect();
    let c;
    if k == Kind::Fsk4 {
        c = level_centres(&soft, 4);
        r.bits_per_symbol = 2;
        const BITS_OF: [u8; 4] = [3, 2, 0, 1]; // -3: 11, -1: 10, +1: 00, +3: 01
        for &s in &soft {
            let l = nearest(&c, s);
            let v = if p.invert { BITS_OF[3 - l] } else { BITS_OF[l] };
            r.bits.push(v >> 1);
            r.bits.push(v & 1);
        }
        r.dev_hz = ((c[3] - c[0]) / 2.0) as f64;
    } else {
        c = level_centres(&soft, 2);
        r.bits_per_symbol = 1;
        let thr = 0.5 * (c[0] + c[1]);
        for &s in &soft {
            r.bits.push(u8::from((s > thr) != p.invert));
        }
        r.dev_hz = ((c[1] - c[0]) / 2.0) as f64;
        if k != Kind::Ask {
            r.cfo_hz += thr as f64;
        }
    }
    r.snr_db = cluster_snr(&soft, &c);
    let mid = 0.5 * (c[0] + c[c.len() - 1]);
    let sc = (0.5 * (c[c.len() - 1] - c[0])).max(1e-12);
    r.eye_len = 2 * half + 1;
    let mut i = 2;
    while i + 2 < ns {
        for j in -(half as i64)..=half as i64 {
            r.eye
                .push((interp(&z, tm.t[i] + j as f64 / half as f64 * tm.sps).re - mid) / sc);
        }
        i += estep;
    }
    r.levels = c;
    r.soft = soft;
    r.ok = true;
    r
}

/// A modulation guess with the reasons.
#[derive(Clone, Debug, Default)]
pub struct Guess {
    pub kind: Option<Kind>,
    pub confidence: f64,
    pub why: String,
}

/// Guess the modulation of the baseband `x` (rate `rate`, the signal at DC,
/// occupied width `obw`) at symbol rate `baud` (if known). `band_snr`: the
/// linear SNR in 1.2 `obw` (for the envelope test); `es_snr_db`: the spectral
/// top over the floor (about Es / N0 of a root-raised-cosine carrier, for C42).
///
/// Constant envelope: FM family (2-FSK, 4-FSK, MSK from the deviation). Else
/// ASK when the symbol amplitudes have a level near zero, else BPSK / QPSK /
/// 8PSK from the strongest line of x^2, x^4, x^8, and QPSK against 16-QAM from
/// the fourth-order cumulant C42 (-1 for QPSK, -0.68 for 16-QAM). Without a
/// symbol rate: CW (a narrow line), FM, AM.
pub fn guess(
    x: &[Complex32],
    rate: f64,
    obw: f64,
    band_snr: f64,
    es_snr_db: f64,
    baud: Option<f64>,
) -> Guess {
    let n = x.len();
    if n < 1024 || !(rate > 0.0) {
        return Guess {
            why: "too short".into(),
            ..Guess::default()
        };
    }
    // the envelope over the band only (a low-pass at the occupied width)
    let fc = (0.6 * obw / rate).clamp(0.01, 0.45);
    let y = filter_c(
        &x[..n.min(1 << 18)],
        &onair_dsp::fir::lowpass_taps(fc as f32, (fc * 0.5) as f32),
    );
    let y = &y[y.len() / 16..y.len() - y.len() / 16];
    let a: Vec<f64> = y.iter().map(|v| v.norm() as f64).collect();
    let am = a.iter().sum::<f64>() / a.len() as f64;
    let cv =
        (a.iter().map(|v| (v - am).powi(2)).sum::<f64>() / a.len() as f64).sqrt() / am.max(1e-20);
    // the noise alone makes the envelope move: about 1 / sqrt(2 snr)
    let cv_noise = (1.0 / (2.0 * band_snr.max(1e-3))).sqrt();
    let snr = 10f64.powf(es_snr_db / 10.0).max(1e-3);
    let constant = cv < 0.12 + 1.2 * cv_noise;
    let Some(baud) = baud.filter(|b| b.is_finite() && *b > 0.0 && rate / b >= 3.5) else {
        let (_, carrier) = mth_power_cfo(x, rate, 1, true);
        return if obw < rate / 200.0 && constant {
            Guess {
                kind: Some(Kind::Cw),
                confidence: 0.6,
                why: "a narrow steady line".into(),
            }
        } else if constant {
            Guess {
                kind: Some(Kind::Fm),
                confidence: 0.4,
                why: format!("constant envelope (cv {cv:.2}), no symbol rate"),
            }
        } else if carrier > 30.0 {
            Guess {
                kind: Some(Kind::Am),
                confidence: 0.4,
                why: format!("a carrier line {carrier:.0} dB and a moving envelope"),
            }
        } else {
            Guess {
                kind: None,
                confidence: 0.0,
                why: format!("no symbol rate, envelope cv {cv:.2}"),
            }
        };
    };
    if constant {
        // FM family: the levels of the frequency at the symbol instants
        let mut p = DemodParams {
            kind: Kind::Fsk2,
            baud,
            bw_hz: obw * 1.2,
            ..DemodParams::default()
        };
        let r2 = demodulate(x, rate, &p);
        p.kind = Kind::Fsk4;
        let r4 = demodulate(x, rate, &p);
        if !r2.ok {
            return Guess {
                kind: Some(Kind::Fsk2),
                confidence: 0.3,
                why: "constant envelope".into(),
            };
        }
        // 4 levels: the 4-level fit is much tighter than the 2-level one, and the levels are evenly spread
        let even = r4.ok && {
            let c = &r4.levels;
            let (d1, d2, d3) = (c[1] - c[0], c[2] - c[1], c[3] - c[2]);
            let mean = (d1 + d2 + d3) / 3.0;
            [d1, d2, d3].iter().all(|d| (d - mean).abs() < 0.35 * mean)
        };
        if even && r4.snr_db > r2.snr_db + 3.0 {
            return Guess {
                kind: Some(Kind::Fsk4),
                confidence: 0.7,
                why: format!(
                    "constant envelope, 4 even frequency levels (outer deviation {:.0} Hz)",
                    r4.dev_hz
                ),
            };
        }
        let h = 2.0 * r2.dev_hz / baud;
        if (h - 0.5).abs() < 0.12 {
            return Guess {
                kind: Some(Kind::Msk),
                confidence: 0.7,
                why: format!(
                    "constant envelope, 2 frequency levels, index h = {h:.2} (MSK / GMSK)"
                ),
            };
        }
        return Guess {
            kind: Some(Kind::Fsk2),
            confidence: 0.7,
            why: format!(
                "constant envelope, 2 frequency levels, deviation {:.0} Hz (h = {h:.2})",
                r2.dev_hz
            ),
        };
    }
    // ASK: symbol amplitudes with a level near zero
    let p = DemodParams {
        kind: Kind::Ask,
        baud,
        bw_hz: obw * 1.2,
        ..DemodParams::default()
    };
    let ra = demodulate(x, rate, &p);
    if ra.ok {
        let mut lv: Vec<f32> = ra.soft.clone();
        let c = level_centres(&lv, 2);
        let mean = lv.iter().map(|&v| v as f64).sum::<f64>() / lv.len().max(1) as f64;
        // soft values have the mean taken out: the low level near zero amplitude sits at -mean of the amplitude
        let amp_mean = a.iter().sum::<f64>() / a.len() as f64;
        let (lo, hi) = (c[0] as f64 + amp_mean - mean, c[1] as f64 + amp_mean - mean);
        let low_frac = lv
            .iter_mut()
            .filter(|v| (**v - c[0]).abs() < (**v - c[1]).abs())
            .count() as f64
            / ra.soft.len() as f64;
        if lo < 0.3 * hi && (0.15..0.85).contains(&low_frac) && ra.snr_db > 6.0 {
            return Guess {
                kind: Some(Kind::Ask),
                confidence: 0.7,
                why: format!("on-off amplitude levels ({:.2} of {:.2})", lo.max(0.0), hi),
            };
        }
    }
    // PSK / QAM: lines of x^M
    let (_, s2) = mth_power_cfo(x, rate, 2, true);
    let (_, s4) = mth_power_cfo(x, rate, 4, true);
    let (_, s8) = mth_power_cfo(x, rate, 8, true);
    let line = 15.0;
    if s2 > line {
        return Guess {
            kind: Some(Kind::Bpsk),
            confidence: 0.75,
            why: format!("a line in x^2 ({s2:.0} dB)"),
        };
    }
    if s4 > line {
        // C42 of the symbols, corrected for the noise
        let p = DemodParams {
            kind: Kind::Qpsk,
            baud,
            ..DemodParams::default()
        };
        let r = demodulate(x, rate, &p);
        if r.ok && r.constellation.len() > 64 {
            let s = &r.constellation;
            let nn = s.len() as f64;
            let p2 = s.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / nn;
            let p4 = s.iter().map(|v| (v.norm_sqr() as f64).powi(2)).sum::<f64>() / nn;
            let m2: Complex32 = s.iter().map(|v| v * v).sum::<Complex32>() / nn as f32;
            let c42 = (p4 - m2.norm_sqr() as f64 - 2.0 * p2 * p2) / (p2 * p2);
            let corr = ((snr + 1.0) / snr).powi(2);
            let c42 = c42 * corr;
            return if c42 > -0.84 {
                Guess {
                    kind: Some(Kind::Qam16),
                    confidence: 0.6,
                    why: format!("a line in x^4 ({s4:.0} dB), C42 {c42:.2} (16-QAM -0.68)"),
                }
            } else {
                Guess {
                    kind: Some(Kind::Qpsk),
                    confidence: 0.7,
                    why: format!("a line in x^4 ({s4:.0} dB), C42 {c42:.2} (QPSK -1)"),
                }
            };
        }
        return Guess {
            kind: Some(Kind::Qpsk),
            confidence: 0.5,
            why: format!("a line in x^4 ({s4:.0} dB)"),
        };
    }
    if s8 > line {
        return Guess {
            kind: Some(Kind::Psk8),
            confidence: 0.6,
            why: format!("a line in x^8 ({s8:.0} dB)"),
        };
    }
    Guess {
        kind: None,
        confidence: 0.0,
        why: format!(
            "no line in x^2 / x^4 / x^8 ({s2:.0} / {s4:.0} / {s8:.0} dB), envelope cv {cv:.2}"
        ),
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::wb::signal::{GenSpec, generate};

    /// Fewest bit errors over alignments of up to ±24 bits and an inversion;
    /// the first 50 bits (the loops' start) are left out.
    pub fn bit_errors(sent: &[u8], got: &[u8]) -> (usize, usize) {
        let mut best = (usize::MAX, 0);
        for d in -24i64..=24 {
            for inv in [false, true] {
                let idx: Vec<(usize, usize)> = (50..got.len())
                    .filter_map(|i| {
                        let j = i as i64 + d;
                        (j >= 0 && (j as usize) < sent.len()).then_some((i, j as usize))
                    })
                    .collect();
                if idx.len() < 100 {
                    continue;
                }
                let e = idx
                    .iter()
                    .filter(|&&(i, j)| (got[i] != sent[j]) != inv)
                    .count();
                if e < best.0 {
                    best = (e, idx.len());
                }
            }
        }
        best
    }

    #[test]
    fn demodulates_known_signals() {
        // (kind, baud, Es/N0 dB, differential)
        let cases = [
            (Kind::Fsk2, 1200.0, 15.0, false),
            (Kind::Fsk4, 2400.0, 20.0, false),
            (Kind::Msk, 2400.0, 15.0, false),
            (Kind::Ask, 1000.0, 15.0, false),
            (Kind::Bpsk, 2400.0, 12.0, true),
            (Kind::Qpsk, 2400.0, 15.0, true),
            (Kind::Psk8, 2400.0, 20.0, true),
        ];
        for (kind, baud, snr, diff) in cases {
            let rate = 16.0 * baud;
            let g = GenSpec {
                kind,
                rate,
                baud,
                nbits: 6000,
                snr_db: snr,
                differential: diff,
                offset_hz: 0.0,
                ..GenSpec::default()
            };
            let s = generate(&g);
            let p = DemodParams {
                kind,
                baud,
                differential: diff,
                bw_hz: 3.5 * baud,
                ..DemodParams::default()
            };
            let r = demodulate(&s.x, rate, &p);
            assert!(r.ok, "{kind:?}: {}", r.msg);
            let (e, n) = bit_errors(&s.bits, &r.bits);
            assert!(
                (e as f64) < 0.002 * n as f64,
                "{kind:?}: {e} of {n} bits wrong"
            );
            assert!((r.baud - baud).abs() < 0.005 * baud);
            assert!(r.eye_len == 33 && r.eye.len() >= 33);
        }
    }

    #[test]
    fn qam16_constellation() {
        let baud = 2400.0;
        let rate = 16.0 * baud;
        let s = generate(&GenSpec {
            kind: Kind::Qam16,
            rate,
            baud,
            nbits: 16000,
            snr_db: 25.0,
            offset_hz: 150.0,
            ..GenSpec::default()
        });
        let r = demodulate(
            &s.x,
            rate,
            &DemodParams {
                kind: Kind::Qam16,
                baud,
                ..DemodParams::default()
            },
        );
        assert!(r.ok);
        assert!(r.snr_db > 20.0, "qam snr {}", r.snr_db);
        assert!((r.cfo_hz - 150.0).abs() < 5.0, "cfo {}", r.cfo_hz);
    }
}
