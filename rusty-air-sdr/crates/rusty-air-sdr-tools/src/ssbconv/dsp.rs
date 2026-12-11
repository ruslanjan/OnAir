// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The DSP helpers of the SSB scanner (port of `scanner.cpp` stage 1 and 2
//! and of the sideband filter).

use super::Cf;
use std::cell::RefCell;
use std::f64::consts::PI;
use std::sync::Arc;

thread_local! {
    static PLANNER: RefCell<rustfft::FftPlanner<f32>> = RefCell::new(rustfft::FftPlanner::new());
}

/// Forward FFT in place (no scaling).
pub(super) fn fft(a: &mut [Cf]) {
    if a.len() < 2 {
        return;
    }
    let plan: Arc<dyn rustfft::Fft<f32>> =
        PLANNER.with(|p| p.borrow_mut().plan_fft_forward(a.len()));
    plan.process(a);
}

pub(super) fn hann(n: usize) -> Vec<f32> {
    (0..n)
        .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos()) as f32)
        .collect()
}

fn blackman(i: usize, n: usize) -> f64 {
    let d = (n - 1) as f64;
    0.42 - 0.5 * (2.0 * PI * i as f64 / d).cos() + 0.08 * (4.0 * PI * i as f64 / d).cos()
}

fn sinc_lp(fc: f64, m: f64) -> f64 {
    if m == 0.0 {
        2.0 * fc
    } else {
        (2.0 * PI * fc * m).sin() / (PI * m)
    }
}

/// A rotating phasor that mixes by `hz` (renormalised now and then).
struct Rot {
    v: Cf,
    step: Cf,
}

impl Rot {
    fn new(hz: f64, rate: f64) -> Rot {
        let w = -2.0 * PI * hz / rate;
        Rot {
            v: Cf::new(1.0, 0.0),
            step: Cf::new(w.cos() as f32, w.sin() as f32),
        }
    }
    fn next(&mut self, i: usize) -> Cf {
        let r = self.v;
        self.v *= self.step;
        if i & 255 == 255 {
            self.v /= self.v.norm();
        }
        r
    }
}

/// Mix by `mix_hz` and decimate by `d` with a CIC3 (exact integer
/// arithmetic with wrap-around), unit gain.
pub(super) fn stage1(x: &[Cf], rate: f64, mix_hz: f64, d: usize) -> Vec<Cf> {
    let d = d.max(1);
    let mut out = Vec::with_capacity(x.len() / d + 4);
    let mut rot = Rot::new(mix_hz, rate);
    let q = 1_048_576.0;
    let norm = 1.0 / (q * (d * d * d) as f64);
    let qz = |v: f32| (f64::from(v) * q).clamp(-1e9, 1e9).round() as i64 as u64;
    let (mut i1, mut i2, mut i3) = ([0u64; 2], [0u64; 2], [0u64; 2]);
    let (mut z1, mut z2, mut z3) = ([0u64; 2], [0u64; 2], [0u64; 2]);
    let (mut cnt, mut skip) = (0, 3);
    for (i, &s) in x.iter().enumerate() {
        let m = s * rot.next(i);
        for (k, v) in [m.re, m.im].into_iter().enumerate() {
            i1[k] = i1[k].wrapping_add(qz(v));
            i2[k] = i2[k].wrapping_add(i1[k]);
            i3[k] = i3[k].wrapping_add(i2[k]);
        }
        cnt += 1;
        if cnt == d {
            cnt = 0;
            let mut c = [0u64; 2];
            for k in 0..2 {
                let a = i3[k].wrapping_sub(z1[k]);
                z1[k] = i3[k];
                let b = a.wrapping_sub(z2[k]);
                z2[k] = a;
                c[k] = b.wrapping_sub(z3[k]);
                z3[k] = b;
            }
            if skip > 0 {
                skip -= 1;
                continue;
            }
            out.push(Cf::new(
                (c[0] as i64 as f64 * norm) as f32,
                (c[1] as i64 as f64 * norm) as f32,
            ));
        }
    }
    out
}

fn lp_taps(rate1: f64) -> Vec<f32> {
    let (pass, stop) = (3200.0, 4800.0);
    let fc = 0.5 * (pass + stop) / rate1;
    let tr = (stop - pass) / rate1;
    let n = ((4.0 / tr).ceil() as usize) | 1;
    let mut h: Vec<f64> = (0..n)
        .map(|i| sinc_lp(fc, i as f64 - (n - 1) as f64 / 2.0) * blackman(i, n))
        .collect();
    let s: f64 = h.iter().sum();
    h.iter_mut().for_each(|v| *v /= s);
    h.into_iter().map(|v| v as f32).collect()
}

/// Mix by `-off_hz` (the carrier to 0), low-pass (3.2 kHz) and decimate by
/// `q`.
pub(super) fn stage2(x1: &[Cf], rate1: f64, off_hz: f64, q: usize) -> Vec<Cf> {
    let h = lp_taps(rate1);
    let n = h.len();
    let q = q.max(1);
    if x1.len() < n + q * 4 {
        return Vec::new();
    }
    let mut rot = Rot::new(off_hz, rate1);
    let m: Vec<Cf> = x1
        .iter()
        .enumerate()
        .map(|(i, &s)| s * rot.next(i))
        .collect();
    (0..=m.len() - n)
        .step_by(q)
        .map(|p| {
            let (mut ar, mut ai) = (0.0f32, 0.0f32);
            for (k, &hk) in h.iter().enumerate() {
                ar += hk * m[p + k].re;
                ai += hk * m[p + k].im;
            }
            Cf::new(ar, ai)
        })
        .collect()
}

const SB_TAPS: usize = 121;

/// Keep only the wanted sideband (the carrier at 0, the voice at +150 ..
/// +3150 Hz) of a baseband window. 'Valid' output only.
pub(super) fn sideband_filter(x: &[Cf], rate: f64) -> Vec<Cf> {
    thread_local! {
        static CACHE: RefCell<(f64, Vec<Cf>)> = const { RefCell::new((0.0, Vec::new())) };
    }
    if x.len() < SB_TAPS + 8 {
        return Vec::new();
    }
    let h = CACHE.with(|c| {
        let mut c = c.borrow_mut();
        if c.0 != rate {
            let (fc, shift) = (1500.0 / rate, 1650.0 / rate);
            let lp: Vec<f64> = (0..SB_TAPS)
                .map(|k| sinc_lp(fc, k as f64 - (SB_TAPS - 1) as f64 / 2.0) * blackman(k, SB_TAPS))
                .collect();
            let sum: f64 = lp.iter().sum();
            c.1 = (0..SB_TAPS)
                .map(|k| {
                    let a = -2.0 * PI * shift * (k as f64 - (SB_TAPS - 1) as f64 / 2.0);
                    Cf::new(
                        (lp[k] / sum * a.cos()) as f32,
                        (lp[k] / sum * a.sin()) as f32,
                    )
                })
                .collect();
            c.0 = rate;
        }
        c.1.clone()
    });
    (0..=x.len() - SB_TAPS)
        .map(|i| {
            let mut acc = Cf::new(0.0, 0.0);
            for (k, hk) in h.iter().enumerate() {
                acc += hk * x[i + k];
            }
            acc
        })
        .collect()
}

pub(super) fn median_of(v: &[f64]) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    let mut w = v.to_vec();
    let k = w.len() / 2;
    *w.select_nth_unstable_by(k, f64::total_cmp).1
}
