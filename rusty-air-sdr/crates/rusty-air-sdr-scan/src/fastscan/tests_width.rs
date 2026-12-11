// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The width of a channel (finding F23: a 25 kHz TETRA carrier read 62-94
//! kHz, a 6 kHz channel 84-94 kHz, and the values moved pass to pass).
//! Signals as the band simulator makes them: 5 carriers over the width.

use super::*;
use rusty_air_sdr_core::Complex32;

/// (MHz, width Hz, level dBFS)
const SIGNALS: [(f64, f64, f32); 4] = [
    (400.3, 0.0, -45.0),
    (400.9, 6_000.0, -40.0),
    (401.5, 25_000.0, -35.0),
    (402.1, 60_000.0, -40.0),
];

fn carriers() -> Vec<(f64, f32)> {
    let mut v = Vec::new();
    for (mhz, w, db) in SIGNALS {
        let amp = 10f32.powf(db / 20.0);
        if w > 0.0 {
            for k in 0..5 {
                let f = mhz * 1e6 - w * 0.4 + w * 0.2 * f64::from(k);
                v.push((f, amp / 5f32.sqrt()));
            }
        } else {
            v.push((mhz * 1e6, amp));
        }
    }
    v
}

/// Widths of the channels after each of `passes` passes, by signal.
fn scan(step_khz: f64, passes: usize) -> Vec<Vec<f64>> {
    let mut r = radio_profile("bandsim");
    r.rate_hz = 2.4e6;
    let c = to_config(
        &ScanProfile {
            bands: "400-402.5".into(),
            step_khz,
            min_dur_s: 0.0,
            ..ScanProfile::default()
        },
        false,
    );
    let mut sc = FastScanner::new(&c, &r).unwrap();
    let hops = sc.plan().hops.clone();
    let cs = carriers();
    let (mut seed, mut t, mut n0) = (7u32, 10.0, 0u64);
    let mut out = vec![Vec::new(); SIGNALS.len()];
    for _ in 0..passes {
        sc.begin_pass();
        for (i, h) in hops.iter().enumerate() {
            let x: Vec<Complex32> = (0..sc.plan().samples_per_hop)
                .map(|n| {
                    seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12345);
                    let a = (seed >> 8) as f32 / (1u32 << 24) as f32 - 0.5;
                    seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12345);
                    let b = (seed >> 8) as f32 / (1u32 << 24) as f32 - 0.5;
                    let mut v = Complex32::new(a, b) * 0.003;
                    let tn = (n0 + n as u64) as f64 / r.rate_hz;
                    for &(f, amp) in &cs {
                        let d = f - h.center_hz;
                        if d.abs() < r.rate_hz * 0.45 {
                            let ph =
                                (std::f64::consts::TAU * d * tn).rem_euclid(std::f64::consts::TAU);
                            v += Complex32::from_polar(amp, ph as f32);
                        }
                    }
                    v
                })
                .collect();
            n0 += x.len() as u64;
            sc.process_hop(i, &x, h.center_hz, t);
            t += 0.01;
        }
        let ch = sc.channels(false);
        for (k, (mhz, _, _)) in SIGNALS.iter().enumerate() {
            if let Some(c) = ch.iter().find(|c| (c.hit.freq_hz - mhz * 1e6).abs() < 30e3) {
                out[k].push(c.hit.bw_hz);
            }
        }
    }
    out
}

#[test]
fn widths_are_near_the_signal_and_steady() {
    for step in [12.5, 25.0] {
        let w = scan(step, 4);
        // the tone and the 6 kHz channel: under one bin; 25 and 60 kHz near
        let lim = [(0.0, 8e3), (0.0, 13e3), (17e3, 33e3), (48e3, 72e3)];
        for (k, (lo, hi)) in lim.iter().enumerate() {
            assert_eq!(
                w[k].len(),
                4,
                "step {step}: signal {k} not seen in each pass: {w:?}"
            );
            for v in &w[k] {
                assert!(
                    v >= lo && v <= hi,
                    "step {step}: signal {k} reads {v} Hz: {w:?}"
                );
            }
            let (a, b) = w[k]
                .iter()
                .fold((f64::MAX, 0.0f64), |(a, b), v| (a.min(*v), b.max(*v)));
            assert!(
                b - a < 0.35 * step * 1e3,
                "step {step}: signal {k} moves {a}..{b}"
            );
        }
    }
}
