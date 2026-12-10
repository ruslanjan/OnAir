// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::testutil::*;

fn theory(dnu: f64, floor: f64, f: f64) -> f64 {
    10.0 * (dnu / (2.0 * PI * f * f) + 10f64.powf(floor / 10.0)).log10()
}
fn go(x: &[C32]) -> rusty_air_sdr_core::RxOutput {
    let mut rx = receiver();
    rx.set_tuning(10e6, 0.0);
    run(rx.as_mut(), x, 4096)
}

#[test]
fn lorentzian_and_floor() {
    let x = Osc::new(RATE, 20.0, -125.0, 12_345.6, 2.0, 1e-9, 9).take(10.0);
    let o = go(&x);
    for (k, f) in [
        ("100 Hz", 100.0),
        ("1 kHz", 1000.0),
        ("10 kHz", 1e4),
        ("100 kHz", 1e5),
    ] {
        let got = fact_num(&o, &format!("phase noise at {k}"));
        let want = theory(20.0, -125.0, f);
        assert!((got - want).abs() < 1.5, "{k}: {got} want {want}");
    }
    let curve = last_table(&o, "-plot0").unwrap();
    assert!(curve.rows.len() >= 20);
    // jitter against the integral of the theory
    let want = (2.0
        * (20.0 / (2.0 * PI) * (1.0 / 100.0 - 1.0 / 1e5) + 10f64.powf(-12.5) * (1e5 - 100.0)))
        .sqrt();
    let got = fact_num(&o, "integrated phase jitter, 100 Hz - 100 kHz") / 1000.0;
    assert!((got - want).abs() < 0.15 * want, "{got} want {want}");
}

#[test]
fn spur_and_additive_noise() {
    let mut osc = Osc::new(RATE, 0.2, -130.0, 500.0, 0.0, 1e-9, 9);
    osc.spur_hz = 1500.0;
    osc.spur_dbc = -62.0;
    let o = go(&osc.take(8.0));
    let found = (1..=4).any(|i| {
        let s = fact(&o, &format!("spur {i}"));
        let hz: f64 = s.split(' ').next().unwrap_or("0").parse().unwrap_or(0.0);
        let dbc = s
            .split(", ")
            .nth(1)
            .and_then(|v| v.split(' ').next())
            .and_then(|v| v.parse::<f64>().ok())
            .unwrap_or(0.0);
        (hz.abs() - 1500.0).abs() < 10.0 && (dbc + 62.0).abs() < 2.0
    });
    assert!(found, "{:?}", last_table(&o, "-facts"));
    // 50 dB carrier to noise in 200 kHz sets the far floor
    let noise = 10f64.powf(-5.0) * RATE / 200_000.0;
    let o = go(&Osc::new(RATE, 0.01, -150.0, 500.0, 0.0, noise, 3).take(8.0));
    let want = 10.0 * (1e-5 / 200_000.0 + 0.01 / (2.0 * PI * 1e10) + 1e-15f64).log10();
    assert!((fact_num(&o, "phase noise at 100 kHz") - want).abs() < 1.5);
}

#[test]
fn noise_only_blocks_robust() {
    let mut r = Rng::new(4);
    let z: Vec<C32> = (0..(RATE * 8.0) as usize).map(|_| r.cnoise(0.7)).collect();
    assert!(go(&z).text.is_empty());
    let mut g = generator();
    let x = gen_samples(g.as_mut(), (RATE * 7.0) as usize);
    let a = run(receiver().as_mut(), &x, 37);
    let b = run(receiver().as_mut(), &x, 4096);
    assert_eq!(events(&a), events(&b));
    assert_eq!(
        fact(&a, "phase noise at 1 kHz"),
        fact(&b, "phase noise at 1 kHz")
    );
    assert!((fact_num(&a, "phase noise at 1 kHz") - theory(20.0, -125.0, 1000.0)).abs() < 1.5);
    robustness(receiver(), RATE);
}
