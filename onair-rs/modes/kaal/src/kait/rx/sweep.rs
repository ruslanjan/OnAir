// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The sweep correlation: burst start, carrier offset and sample clock.

use super::*;

pub(super) struct Templates {
    pub(super) fft: Arc<dyn Fft<f32>>,
    pub(super) ifft: Arc<dyn Fft<f32>>,
    pub(super) up: Vec<Complex32>,
    pub(super) dn: Vec<Complex32>,
}

pub(super) fn templates() -> &'static Templates {
    static T: OnceLock<Templates> = OnceLock::new();
    T.get_or_init(|| {
        let mut planner = FftPlanner::new();
        let fft = planner.plan_fft_forward(FFT_N);
        let ifft = planner.plan_fft_inverse(FFT_N);
        let spec = |t: &[Complex32]| {
            let mut v = vec![Complex32::new(0.0, 0.0); FFT_N];
            v[..t.len()].copy_from_slice(t);
            fft.process(&mut v);
            v.iter().map(|c| c.conj()).collect::<Vec<_>>()
        };
        let (up, dn) = (spec(sweep_up()), spec(sweep_down()));
        Templates { fft, ifft, up, dn }
    })
}

/// |correlation|^2 of x with a sweep at every start index (zero where it does not fit).
pub(super) fn corr_power(x: &[Complex32], up: bool) -> Vec<f32> {
    let t = templates();
    let tspec = if up { &t.up } else { &t.dn };
    let step = FFT_N - SWEEP_SAMPLES + 1;
    let mut out = vec![0f32; x.len()];
    let mut buf = vec![Complex32::new(0.0, 0.0); FFT_N];
    let norm = 1.0 / FFT_N as f32;
    let mut b = 0;
    while b + SWEEP_SAMPLES <= x.len() {
        let have = FFT_N.min(x.len() - b);
        buf[..have].copy_from_slice(&x[b..b + have]);
        buf[have..].fill(Complex32::new(0.0, 0.0));
        for v in buf[..have].iter_mut() {
            if !v.re.is_finite() || !v.im.is_finite() {
                *v = Complex32::new(0.0, 0.0);
            }
        }
        t.fft.process(&mut buf);
        for (v, s) in buf.iter_mut().zip(tspec) {
            *v *= s;
        }
        t.ifft.process(&mut buf);
        let valid = step.min(x.len() - b - SWEEP_SAMPLES + 1);
        for m in 0..valid {
            let p = buf[m].norm_sqr() * norm * norm;
            out[b + m] = if p.is_finite() { p } else { 0.0 };
        }
        b += step;
    }
    out
}

pub(super) fn refine_peak(p: &[f32], i: usize) -> f64 {
    if i == 0 || i + 1 >= p.len() {
        return i as f64;
    }
    let (a, b, c) = (
        f64::from(p[i - 1]).sqrt(),
        f64::from(p[i]).sqrt(),
        f64::from(p[i + 1]).sqrt(),
    );
    let den = a - 2.0 * b + c;
    if den.abs() < 1e-12 {
        return i as f64;
    }
    i as f64 + (0.5 * (a - c) / den).clamp(-0.5, 0.5)
}

pub(super) fn argmax_in(p: &[f32], lo: i64, hi: i64) -> usize {
    if p.is_empty() {
        return 0;
    }
    let lo = lo.max(0) as usize;
    let hi = (hi.min(p.len() as i64 - 1)).max(0) as usize;
    let mut best = lo.min(p.len() - 1);
    for i in lo..=hi {
        if p[i] > p[best] {
            best = i;
        }
    }
    best
}

#[derive(Default)]
pub(super) struct Sweep {
    pub(super) found: bool,
    pub(super) start: f64,
    pub(super) cfo_hz: f64,
}

pub(super) fn locate_sweep(
    up: &[f32],
    dn: &[f32],
    expect: i64,
    win: i64,
    mean: f64,
    ratio: f32,
) -> Sweep {
    let mut s = Sweep::default();
    let iu = argmax_in(up, expect - win, expect + win);
    if f64::from(up[iu]) < f64::from(ratio) * mean {
        return s;
    }
    let nu = refine_peak(up, iu);
    let cfo_samples = (2.0 * MAX_CFO_HZ / CHIRP_RATE * RATE) as i64 + 8;
    let c = iu as i64 + SWEEP_SAMPLES as i64;
    let id = argmax_in(dn, c - cfo_samples, c + cfo_samples);
    if f64::from(dn[id]) < f64::from(ratio) * mean * 0.5 {
        return s;
    }
    let nd = refine_peak(dn, id);
    s.start = 0.5 * (nu + nd - SWEEP_SAMPLES as f64);
    s.cfo_hz = CHIRP_RATE * (nd - SWEEP_SAMPLES as f64 - nu) / (2.0 * RATE);
    s.found = s.cfo_hz.abs() <= MAX_CFO_HZ;
    s
}
