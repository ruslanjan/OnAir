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
use rusty_air_sdr_core::Complex32;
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
                &rusty_air_sdr_dsp::fir::lowpass_taps(c as f32, (0.3 * c).max(0.002) as f32),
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
            &rusty_air_sdr_dsp::fir::lowpass_taps(fcn as f32, (fcn * 0.8).max(0.01) as f32),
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

mod guess;
mod sync;
#[cfg(test)]
pub(crate) mod tests;

pub use guess::*;
pub use sync::*;
