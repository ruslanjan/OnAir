// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The generator: PWM, PPM and Manchester pulse trains.

use super::*;

/// Level segments (seconds, high?).
pub type Segs = Vec<(f64, bool)>;

pub(super) fn jit(r: &mut Rng, j: f64) -> f64 {
    1.0 + j * (2.0 * r.uniform() - 1.0)
}

/// PT2262-style PWM: 0 = 1T high 3T low, 1 = 3T high 1T low, then the sync pulse 1T high 31T low.
pub fn pwm(bits: &str, t: f64, j: f64, seed: u64) -> Segs {
    let mut r = Rng::new(seed);
    let mut s = Vec::new();
    for b in bits.chars() {
        let (h, l) = if b == '0' { (1.0, 3.0) } else { (3.0, 1.0) };
        s.push((h * t * jit(&mut r, j), true));
        s.push((l * t * jit(&mut r, j), false));
    }
    s.push((t * jit(&mut r, j), true));
    s.push((31.0 * t * jit(&mut r, j), false));
    s
}

/// PPM: pulses of `pw`, the gap is the bit.
pub fn ppm(bits: &str, pw: f64, g0: f64, g1: f64, j: f64, seed: u64) -> Segs {
    let mut r = Rng::new(seed);
    let mut s = vec![(pw * jit(&mut r, j), true)];
    for b in bits.chars() {
        s.push((if b == '0' { g0 } else { g1 } * jit(&mut r, j), false));
        s.push((pw * jit(&mut r, j), true));
    }
    s.push((20e-3, false));
    s
}

/// Manchester: 1 = high-low, 0 = low-high half bits.
pub fn manchester(bits: &str, th: f64, j: f64, seed: u64) -> Segs {
    let mut r = Rng::new(seed);
    let half: Vec<bool> = bits
        .chars()
        .flat_map(|b| {
            if b == '1' {
                [true, false]
            } else {
                [false, true]
            }
        })
        .collect();
    let mut s = Vec::new();
    let mut i = 0;
    while i < half.len() {
        let mut k = i;
        while k < half.len() && half[k] == half[i] {
            k += 1;
        }
        s.push(((k - i) as f64 * th * jit(&mut r, j), half[i]));
        i = k;
    }
    s.push((20e-3, false));
    s
}

pub fn repeat(f: &Segs, n: usize, gap: f64) -> Segs {
    let mut s = Vec::new();
    for _ in 0..n {
        s.extend_from_slice(f);
        s.push((gap, false));
    }
    s
}

/// Render segments starting at `start` s, carrier at `lo` Hz, total `seconds`, noise sigma per quadrature.
pub fn render(
    segs: &Segs,
    fs: f64,
    seconds: f64,
    start: f64,
    lo: f64,
    sigma: f64,
    seed: u64,
) -> Vec<C32> {
    let n = (fs * seconds) as usize;
    let mut x = vec![C32::default(); n];
    let mut t = start;
    let mut fm = FmMod::default();
    let mut lvl = vec![false; n];
    for &(d, h) in segs {
        let a = ((t * fs) as usize).min(n);
        let b = (((t + d) * fs) as usize).min(n);
        for v in &mut lvl[a..b] {
            *v = h;
        }
        t += d;
    }
    let mut r = Rng::new(seed);
    for i in 0..n {
        let c = fm.step(lo, fs);
        x[i] = if lvl[i] { c } else { C32::default() } + r.cnoise(sigma);
    }
    x
}

pub fn generator() -> Box<dyn Generator> {
    let f = repeat(&pwm("101100101001110010100110", 350e-6, 0.0, 3), 4, 0.0);
    let x = render(&f, RATE, 0.4, 0.2, 0.0, 0.0, 1);
    Box::new(LoopGen::new(ID, x, 0.05, 2))
}
