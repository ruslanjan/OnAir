// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::testutil::*;

const PWM: &str = "101100101001110010100110";
const PPM: &str = "1100101001101011";
const MAN: &str = "10110010111000101101";

/// Noise sigma per quadrature for a carrier-to-noise ratio in 100 kHz.
fn sigma(cnr: f64) -> f64 {
    (10f64.powf(-cnr / 10.0) * RATE / 100_000.0 / 2.0).sqrt()
}

fn frames(o: &rusty_air_sdr_core::RxOutput) -> Vec<(String, String)> {
    o.decodes
        .iter()
        .map(|d| {
            let f = |k: &str| {
                d.fields
                    .iter()
                    .find(|x| x.0 == k)
                    .map(|x| x.1.clone())
                    .unwrap_or_default()
            };
            (f("id"), f("bits"))
        })
        .collect()
}

#[test]
fn pwm_ppm_manchester() {
    for lo in [0.0, 12_000.0, -30_000.0] {
        for j in [0.0, 0.03] {
            let s = render(
                &repeat(&pwm(PWM, 350e-6, j, 3), 4, 0.0),
                RATE,
                0.7,
                0.2,
                lo,
                sigma(25.0),
                1,
            );
            let mut rx = receiver();
            let o = run(rx.as_mut(), &s, 4096);
            let f = frames(&o);
            assert!(f.len() >= 3, "PWM {lo} {j}: {f:?}");
            for (id, b) in &f {
                assert!(id.starts_with("PWM 24 bits"), "{id}");
                assert_eq!(b, PWM);
            }
            assert!(fact_num(&o, "repeats of this frame") >= 3.0);
            let tm = fact(&o, "timing");
            assert!(
                tm.contains("short pulse 3") || tm.contains("short pulse 4"),
                "{tm}"
            );

            let s = render(
                &repeat(&ppm(PPM, 300e-6, 500e-6, 1000e-6, j, 4), 3, 0.015),
                RATE,
                0.7,
                0.2,
                lo,
                sigma(25.0),
                2,
            );
            let f = frames(&run(receiver().as_mut(), &s, 4096));
            assert!(f.len() >= 2, "PPM {f:?}");
            for (id, b) in &f {
                assert!(id.starts_with("PPM"), "{id}");
                assert_eq!(b, PPM);
            }

            let s = render(
                &repeat(&manchester(MAN, 250e-6, j, 5), 3, 0.015),
                RATE,
                0.7,
                0.2,
                lo,
                sigma(25.0),
                3,
            );
            let f = frames(&run(receiver().as_mut(), &s, 4096));
            assert!(f.len() >= 2, "Manchester {f:?}");
            for (id, b) in &f {
                assert!(id.starts_with("Manchester"), "{id}");
                assert!(b.starts_with(&MAN[..MAN.len() - 1]), "{b}");
            }
        }
    }
}

#[test]
fn noise_threshold_and_false_frames() {
    // 15 dB carrier to noise in 100 kHz still gives the PWM frames right
    let s = render(
        &repeat(&pwm(PWM, 350e-6, 0.0, 3), 4, 0.0),
        RATE,
        0.7,
        0.2,
        0.0,
        sigma(15.0),
        7,
    );
    let f = frames(&run(receiver().as_mut(), &s, 4096));
    assert!(
        f.iter().filter(|x| x.1 == PWM).count() >= 3 && f.iter().all(|x| x.1 == PWM),
        "{f:?}"
    );
    let mut z = vec![C32::default(); (RATE * 5.0) as usize];
    add_noise(&mut z, 0.7, 4);
    assert!(run(receiver().as_mut(), &z, 4096).decodes.is_empty());
    let c = render(&vec![(100.0, true)], RATE, 4.0, 0.0, 5000.0, sigma(30.0), 5);
    assert!(run(receiver().as_mut(), &c, 4096).decodes.is_empty());
}

#[test]
fn blocks_and_robust() {
    let mut g = generator();
    let x = gen_samples(g.as_mut(), (RATE * 0.9) as usize);
    let a = run(receiver().as_mut(), &x, 1);
    let b = run(receiver().as_mut(), &x, 37);
    let c = run(receiver().as_mut(), &x, 4096);
    assert!(a.decodes.len() >= 3);
    let s = |o: &rusty_air_sdr_core::RxOutput| {
        o.decodes
            .iter()
            .map(|d| d.summary.clone())
            .collect::<Vec<_>>()
    };
    assert_eq!(s(&a), s(&b));
    assert_eq!(s(&a), s(&c));
    robustness(receiver(), RATE);
}
