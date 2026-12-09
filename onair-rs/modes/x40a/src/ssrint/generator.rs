// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The generator: interrogation pulse trains.

use super::*;

/// One interrogator: kind 0..5 Mode 1, 2, A, B, C, D; 6 / 7 Mode S 56 / 112 bit; p4: 0 none, 1 short, 2 long;
/// p2: P2 amplitude relative to P1 (0: none).
#[derive(Clone, Copy)]
pub struct SsrTrain {
    pub kind: usize,
    pub prf: f64,
    pub amp: f64,
    pub p2: f64,
    pub p4: u8,
}

/// The envelope of interrogations (raised-cosine edges of 0.1 us) on a carrier at `lo` Hz with noise power `noise`.
pub fn ssr_scene(
    fs: f64,
    seconds: f64,
    trains: &[SsrTrain],
    noise: f64,
    lo: f64,
    seed: u64,
) -> Vec<C32> {
    let n = (fs * seconds) as usize;
    let mut env = vec![0f32; n];
    let mut rng = Rng::new(seed);
    let mut pulse = |t0us: f64, wus: f64, amp: f64, t0s: f64| {
        let a = t0s + t0us * 1e-6;
        let b = a + wus * 1e-6;
        let r = 0.1e-6;
        let i0 = ((a - r) * fs).max(0.0) as usize;
        let i1 = (((b + r) * fs) as usize + 1).min(n);
        for i in i0..i1 {
            let t = i as f64 / fs;
            let g = if t < a - r || t > b + r {
                0.0
            } else if t < a {
                0.5 - 0.5 * (PI * (t - (a - r)).max(0.0) / r).cos()
            } else if t > b {
                0.5 + 0.5 * (PI * ((t - b) / r).min(1.0)).cos()
            } else {
                1.0
            };
            env[i] = env[i].max((amp * g) as f32);
        }
    };
    const SP: [f64; 6] = [3.0, 5.0, 8.0, 17.0, 21.0, 25.0];
    for tr in trains {
        let per = 1.0 / tr.prf;
        let mut t0 = 0.01;
        while t0 < seconds - 1e-4 {
            let j = 0.05 * rng.gauss() * 0.5;
            pulse(0.0, 0.8, tr.amp, t0);
            if tr.p2 > 0.0 {
                pulse(2.0, 0.8, tr.amp * tr.p2, t0);
            }
            if tr.kind < 6 {
                pulse(SP[tr.kind] + j, 0.8, tr.amp, t0);
                if tr.p4 > 0 {
                    pulse(
                        SP[tr.kind] + 2.0 + j,
                        if tr.p4 == 2 { 1.6 } else { 0.8 },
                        tr.amp,
                        t0,
                    );
                }
            } else {
                pulse(2.0, 0.8, tr.amp, t0);
                pulse(
                    4.75 + j,
                    if tr.kind == 6 { 16.25 } else { 30.25 },
                    tr.amp,
                    t0,
                );
            }
            t0 += per * (1.0 + 0.04 * (rng.gauss() * 0.5).clamp(-1.0, 1.0));
        }
    }
    let sg = (noise / 2.0).sqrt();
    let mut ph = 0f64;
    env.iter()
        .map(|&e| {
            ph = (ph + 2.0 * PI * lo / fs).rem_euclid(2.0 * PI);
            C32::new(e * ph.cos() as f32, e * ph.sin() as f32) + rng.cnoise(sg)
        })
        .collect()
}

pub fn generator() -> Box<dyn Generator> {
    let tr = [
        SsrTrain {
            kind: 2,
            prf: 250.0,
            amp: 1.0,
            p2: 0.1,
            p4: 0,
        },
        SsrTrain {
            kind: 4,
            prf: 180.0,
            amp: 0.7,
            p2: 0.0,
            p4: 2,
        },
        SsrTrain {
            kind: 6,
            prf: 50.0,
            amp: 0.8,
            p2: 0.0,
            p4: 0,
        },
    ];
    Box::new(LoopGen::new(
        ID,
        ssr_scene(RATE, 4.0, &tr, 1e-4, 50e3, 2),
        0.0,
        1,
    ))
}
