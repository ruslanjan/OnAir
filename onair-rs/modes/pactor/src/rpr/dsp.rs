// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Robust Packet (RPR) physical layer (port of core/src/rpr/rpr_dsp.cpp), on 8 kHz real audio (the upper sideband).
//!
//! Confirmed by the public SCS / Wavecom descriptions: eight-carrier pulse-shaped OFDM, audio centre 1500 Hz, carrier
//! spacing 60 Hz (500 Hz bandwidth), every carrier D-BPSK (speed level 1, R = 1/2) or D-QPSK (level 2, R = 3/4) at
//! 50 baud, a 160 ms preamble of 64 DPSK symbols. NOT public: the code polynomials, the puncturing, the scrambler, the
//! interleaver, the callsign compression, the packet types and the CRC. So this finds the bursts, the comb, the symbol
//! clock and the speed level and delivers the differential symbols; it does not produce AX.25 frames.
//!
//! 1. The comb: the average spectrum of the strongest frames against a template (+1 inside +-240 Hz, -1 in a guard
//!    band to +-372 Hz). 2. Bursts: every carrier integrated over the active part of the symbol (1/60 s, which nulls
//!    the neighbours), the summed power against the 20th percentile. 3. Each burst: the symbol clock from the 50 baud
//!    line of the envelope (two halves give the clock error), the differential phase per carrier, the speed level from
//!    the concentration of d^2 and d^4, the per-carrier turn removed.

use num_complex::Complex64 as Cd;
use rustfft::FftPlanner;
use std::f64::consts::PI;

pub const FS: f64 = 8000.0;
pub const BAUD: f64 = 50.0;
pub const SPACING_HZ: f64 = 60.0;
pub const CARRIERS: usize = 8;
pub const NOMINAL_CENTRE_HZ: f64 = 1500.0;
const SPS: usize = 160;
const WIN: usize = 133;

#[derive(Clone, Debug, Default)]
pub struct Burst {
    pub start_sec: f64,
    pub len_sec: f64,
    /// 2 (D-BPSK), 4 (D-QPSK), 0 not decided.
    pub order: u32,
    pub level: u32,
    pub snr_db: f64,
    pub r: f64,
    pub carriers: usize,
    pub n_syms: usize,
    pub clock_ppm: f64,
    /// [carrier low to high][symbol]: phase step index 0 .. order-1.
    pub sym: Vec<Vec<u8>>,
}

#[derive(Clone, Debug, Default)]
pub struct Analysis {
    pub found: bool,
    pub centre_hz: f64,
    pub comb_db: f64,
    pub carriers_seen: usize,
    pub snr_db: f64,
    pub carrier_hz: Vec<f64>,
    pub bursts: Vec<Burst>,
    pub note: String,
}

pub fn carriers_for(centre: f64) -> Vec<f64> {
    (0..CARRIERS)
        .map(|k| centre + (k as f64 - 3.5) * SPACING_HZ)
        .collect()
}

pub fn bits_of(order: u32) -> u32 {
    if order <= 2 { 1 } else { 2 }
}

/// The comb centre and the template contrast.
fn find_comb(x: &[f32]) -> Option<(f64, f64)> {
    const N: usize = 4096;
    const H: usize = 2048;
    if x.len() < N * 2 {
        return None;
    }
    let nf = (x.len() - N) / H + 1;
    let win: Vec<f64> = (0..N)
        .map(|i| 0.5 - 0.5 * (2.0 * PI * i as f64 / N as f64).cos())
        .collect();
    let b0 = (900.0 / FS * N as f64) as usize;
    let b1 = (2100.0 / FS * N as f64) as usize;
    let fft = FftPlanner::new().plan_fft_forward(N);
    let mut a = vec![Cd::default(); N];
    let mut frames = Vec::with_capacity(nf);
    let mut fp = Vec::with_capacity(nf);
    for f in 0..nf {
        for i in 0..N {
            a[i] = Cd::new(x[f * H + i] as f64 * win[i], 0.0);
        }
        fft.process(&mut a);
        let mut p = vec![0.0f64; b1 - b0 + 200];
        let mut tot = 0.0;
        for b in b0 - 100..b1 + 100 {
            let v = a[b].norm_sqr();
            p[b - (b0 - 100)] = v;
            if b >= b0 && b < b1 {
                tot += v;
            }
        }
        frames.push(p);
        fp.push(tot);
    }
    let mut sorted = fp.clone();
    sorted.sort_by(f64::total_cmp);
    let thr = sorted[(sorted.len() as f64 * 0.6) as usize];
    let mut pp = vec![0.0f64; frames[0].len()];
    let mut used = 0;
    for (f, fr) in frames.iter().enumerate() {
        if fp[f] >= thr {
            for (o, v) in pp.iter_mut().zip(fr) {
                *o += v;
            }
            used += 1;
        }
    }
    if used == 0 {
        return None;
    }
    let bin_hz = FS / N as f64;
    let at = |hz: f64| {
        let b = hz / bin_hz - (b0 - 100) as f64;
        let i = b.floor() as i64;
        if i < 0 || i + 1 >= pp.len() as i64 {
            return 0.0;
        }
        let fr = b - i as f64;
        pp[i as usize] * (1.0 - fr) + pp[i as usize + 1] * fr
    };
    let (mut best, mut best_fc, mut best_in, mut best_out) = (f64::MIN, 0.0, 0.0, 1.0);
    let mut fc = 1000.0;
    while fc <= 2000.0 {
        let (mut sin, mut sout, mut ni, mut no) = (0.0, 0.0, 0, 0);
        let mut d = -240.0;
        while d <= 240.0 {
            sin += at(fc + d);
            ni += 1;
            d += bin_hz;
        }
        let mut d = 252.0;
        while d <= 372.0 {
            sout += at(fc + d) + at(fc - d);
            no += 2;
            d += bin_hz;
        }
        let sc = sin / ni as f64 - sout / no as f64;
        if sc > best {
            best = sc;
            best_fc = fc;
            best_in = sin / ni as f64;
            best_out = sout / no as f64;
        }
        fc += 1.0;
    }
    Some((best_fc, best_in / best_out.max(1e-30)))
}

/// One active symbol part (1/60 s) integrated at every sample, centred.
fn symbol_integrate(x: &[f32], f: f64) -> Vec<Cd> {
    let n = x.len();
    let rot = Cd::from_polar(1.0, -2.0 * PI * f / FS);
    let mut ph = Cd::new(1.0, 0.0);
    let z: Vec<Cd> = x
        .iter()
        .enumerate()
        .map(|(i, &v)| {
            let r = ph * v as f64;
            ph *= rot;
            if i & 1023 == 1023 {
                ph /= ph.norm();
            }
            r
        })
        .collect();
    let mut out = vec![Cd::default(); n];
    let mut acc = Cd::default();
    for i in 0..n + WIN / 2 {
        if i < n {
            acc += z[i];
        }
        if i >= WIN {
            acc -= z[i - WIN];
        }
        let o = i as i64 - (WIN / 2) as i64;
        if i + 1 >= WIN && o >= 0 && (o as usize) < n {
            out[o as usize] = acc / WIN as f64;
        }
    }
    out
}

fn interp(s: &[Cd], t: f64) -> Cd {
    let i = t.floor() as i64;
    if i < 0 || i as usize + 1 >= s.len() {
        return Cd::default();
    }
    let fr = t - i as f64;
    s[i as usize] * (1.0 - fr) + s[i as usize + 1] * fr
}

fn demod_burst(s: &[Vec<Cd>], env: &[f64], a: usize, b: usize) -> Option<Burst> {
    let len = b - a;
    if len < SPS * 8 {
        return None;
    }
    let line = |a: usize, b: usize| {
        let mean = env[a..b].iter().sum::<f64>() / (b - a) as f64;
        let mut c = Cd::default();
        for i in a..b {
            c += Cd::from_polar(env[i] - mean, -2.0 * PI * i as f64 / SPS as f64);
        }
        c
    };
    let c = line(a, b);
    let phase = -c.arg() / (2.0 * PI) * SPS as f64;
    let mut ppm = 0.0;
    if len > SPS * 150 {
        let mid = a + len / 2;
        let p1 = -line(a, mid).arg() / (2.0 * PI);
        let p2 = -line(mid, b).arg() / (2.0 * PI);
        let mut d = p2 - p1;
        d -= d.round();
        ppm = (d / ((len / 2) as f64 / SPS as f64) * 1e6).clamp(-500.0, 500.0);
    }
    let sps = SPS as f64 * (1.0 + ppm * 1e-6);
    let mut t0 = phase - ((phase - a as f64) / SPS as f64).floor() * SPS as f64;
    while t0 < a as f64 + 1.0 {
        t0 += SPS as f64;
    }
    let mut t = Vec::new();
    let mut q = t0;
    while q < b as f64 - SPS as f64 / 2.0 {
        t.push(q);
        q += sps;
    }
    if t.len() < 8 {
        return None;
    }
    let k_n = t.len();
    let mut dd = vec![vec![Cd::default(); k_n - 1]; CARRIERS];
    let mut r2 = [0.0f64; CARRIERS];
    let mut r4 = [0.0f64; CARRIERS];
    for k in 0..CARRIERS {
        let mut prev = interp(&s[k], t[0]);
        let (mut a2, mut a4) = (Cd::default(), Cd::default());
        for m in 1..k_n {
            let sv = interp(&s[k], t[m]);
            let mut d = sv * prev.conj();
            let ab = d.norm();
            d = if ab > 1e-30 {
                d / ab
            } else {
                Cd::new(1.0, 0.0)
            };
            dd[k][m - 1] = d;
            a2 += d * d;
            a4 += d * d * d * d;
            prev = sv;
        }
        r2[k] = a2.norm() / (k_n - 1) as f64;
        r4[k] = a4.norm() / (k_n - 1) as f64;
    }
    let m2 = r2.iter().sum::<f64>() / CARRIERS as f64;
    let m4 = r4.iter().sum::<f64>() / CARRIERS as f64;
    let (order, r) = if m2 > 0.4 {
        (2u32, m2)
    } else if m4 > 0.25 {
        (4, m4)
    } else {
        return None;
    };
    let st = 2.0 * PI / order as f64;
    let mut sym = vec![vec![0u8; k_n - 1]; CARRIERS];
    let (mut err2, mut ne) = (0.0, 0usize);
    for k in 0..CARRIERS {
        let a: Cd = dd[k]
            .iter()
            .map(|&d| if order == 2 { d * d } else { d * d * d * d })
            .sum();
        let off = a.arg() / order as f64;
        let rot = Cd::from_polar(1.0, -off);
        for m in 0..k_n - 1 {
            let ang = (dd[k][m] * rot).arg();
            let q = (ang / st).round();
            let e = ang - q * st;
            err2 += e * e;
            ne += 1;
            sym[k][m] = (q as i64).rem_euclid(order as i64) as u8;
        }
    }
    let carriers = (0..CARRIERS)
        .filter(|&k| (if order == 2 { r2[k] } else { r4[k] }) >= 0.3)
        .count();
    Some(Burst {
        order,
        level: if order == 2 { 1 } else { 2 },
        r,
        n_syms: k_n - 1,
        clock_ppm: ppm,
        sym,
        carriers,
        snr_db: 10.0 * (1.0 / (err2 / ne as f64).max(1e-4)).log10(),
        ..Burst::default()
    })
}

/// Analyses a stretch of 8 kHz audio.
pub fn analyse(x: &[f32]) -> Analysis {
    let mut res = Analysis::default();
    let Some((fc, contrast)) = find_comb(x) else {
        res.note = "too little audio".into();
        return res;
    };
    if contrast < 2.0 {
        res.note = "no eight-carrier comb".into();
        return res;
    }
    res.centre_hz = fc;
    res.comb_db = 10.0 * contrast.log10();
    res.carrier_hz = carriers_for(fc);
    let s: Vec<Vec<Cd>> = res
        .carrier_hz
        .iter()
        .map(|&f| symbol_integrate(x, f))
        .collect();
    let n = x.len();
    let env: Vec<f64> = (0..n)
        .map(|i| s.iter().map(|c| c[i].norm_sqr()).sum())
        .collect();
    // gate: frames of 5 ms against the 20th percentile
    const FR: usize = 40;
    let nf = n / FR;
    if nf < 100 {
        return res;
    }
    let fe: Vec<f64> = (0..nf)
        .map(|f| env[f * FR..(f + 1) * FR].iter().sum::<f64>() / FR as f64)
        .collect();
    let mut srt = fe.clone();
    srt.sort_by(f64::total_cmp);
    let floor_p = srt[nf / 5];
    // the second term: a noise-free recording has a floor of exactly 0
    let thr = (floor_p * 3.0).max(srt[nf * 19 / 20] * 0.01);
    let mut segs = Vec::new();
    let mut f = 0;
    while f < nf {
        if fe[f] < thr {
            f += 1;
            continue;
        }
        let (a, mut b, mut gap) = (f, f, 0);
        while f < nf {
            if fe[f] >= thr {
                b = f;
                gap = 0;
            } else {
                gap += 1;
                if gap > 12 {
                    break;
                }
            }
            f += 1;
        }
        segs.push((a * FR, (b + 1) * FR));
    }
    let ramp = SPS * 3 / 2;
    for (ga, gb) in segs {
        let ha = ga + ramp;
        let hb = if gb > ramp { gb - ramp } else { gb };
        if hb <= ha + SPS * 8 {
            continue;
        }
        let Some(mut bu) = demod_burst(&s, &env, ha, hb) else {
            continue;
        };
        if bu.carriers < 5 || bu.n_syms < 20 {
            continue;
        }
        bu.start_sec = ga as f64 / FS;
        bu.len_sec = (gb - ga) as f64 / FS;
        res.bursts.push(bu);
    }
    res.carriers_seen = res.bursts.iter().map(|b| b.carriers).max().unwrap_or(0);
    res.snr_db = res.bursts.iter().map(|b| b.snr_db).fold(0.0, f64::max);
    res.found = !res.bursts.is_empty();
    res
}
