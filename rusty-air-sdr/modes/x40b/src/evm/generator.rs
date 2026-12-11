// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The generator: M-PSK signals with noise.

use super::*;

/// M-PSK at `rs` Bd, RRC roll-off `alpha`, unit power, carrier `hz`, symbol clock error `ppm`; `rotated` puts the points at pi / M.
pub fn mpsk(
    m: u32,
    rs: f64,
    alpha: f64,
    fs: f64,
    seconds: f64,
    hz: f64,
    ppm: f64,
    seed: u64,
    rotated: bool,
) -> Vec<C32> {
    let n = (fs * seconds) as usize;
    let t_sym = 1.0 / rs * (1.0 + ppm * 1e-6);
    let nsym = (seconds / t_sym) as i64 + 20;
    let mut g = Rng::new(seed * 7919 + 3);
    let a: Vec<C32> = (0..nsym)
        .map(|_| {
            let k = (g.next_u64() % m as u64) as f64;
            let ph = 2.0 * PI * k / m as f64 + if rotated { PI / m as f64 } else { 0.0 };
            C32::new(ph.cos() as f32, ph.sin() as f32)
        })
        .collect();
    let span = 6;
    let mut x: Vec<C32> = (0..n)
        .map(|i| {
            let t = i as f64 / fs / t_sym;
            let k0 = t.floor() as i64;
            let mut s = C32::default();
            for k in (k0 - span).max(0)..=(k0 + span).min(nsym - 1) {
                s += a[k as usize] * rrc(t - k as f64, alpha) as f32;
            }
            s
        })
        .collect();
    let pw = x.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / n.max(1) as f64;
    let sc = (1.0 / pw.max(1e-30).sqrt()) as f32;
    for (i, v) in x.iter_mut().enumerate() {
        let p = 2.0 * PI * hz * i as f64 / fs;
        *v *= C32::new(p.cos() as f32, p.sin() as f32) * sc;
    }
    x
}

/// Noise sigma per quadrature for a stated Es/N0 of a unit-power signal at `rs`.
pub fn sigma_esn0(esn0: f64, rs: f64, fs: f64) -> f64 {
    (fs / (rs * 10f64.powf(esn0 / 10.0)) / 2.0).sqrt()
}

pub fn generator() -> Box<dyn Generator> {
    let x = mpsk(4, 9600.0, 0.35, RATE, 6.0, 2000.0, 0.0, 1, true);
    Box::new(LoopGen::new(ID, x, sigma_esn0(25.0, 9600.0, RATE), 1))
}
