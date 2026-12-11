// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::testutil::*;

fn go(x: &[C32], centre: f64) -> rusty_air_sdr_core::RxOutput {
    let mut rx = receiver();
    rx.set_tuning(centre, 0.0);
    run(rx.as_mut(), x, 4096)
}

#[test]
fn rates_and_carrier() {
    for rate in [50.0, 100.0, 200.0, 300.0] {
        for fc in [0.0, 140.0, -260.0] {
            let drift = if fc == 0.0 { 0.5 } else { 0.0 };
            let x = msk_signal(RATE, 40.0, fc, rate, drift, 12.0, 0.0, 1e9, 1);
            let o = go(&x, 0.0);
            let want = fc + drift * 34.0;
            assert!(
                fact(&o, "state").starts_with("MSK"),
                "{rate} {fc}: {}",
                fact(&o, "state")
            );
            assert!(
                (fact_num(&o, "bit rate") - rate).abs() < 2.5,
                "{}",
                fact(&o, "bit rate")
            );
            assert!(
                (fact_num(&o, "carrier") - want).abs() < 4.0,
                "{} want {want}",
                fact(&o, "carrier")
            );
        }
    }
}

#[test]
fn on_off_change_and_hint() {
    let x = msk_signal(RATE, 48.0, 0.0, 200.0, 0.0, 12.0, 8.0, 32.0, 1);
    let o = go(&x, 0.0);
    let ev = events(&o);
    assert_eq!(
        ev.iter().filter(|e| e.contains(" on:")).count(),
        1,
        "{ev:?}"
    );
    assert_eq!(
        ev.iter().filter(|e| e.contains(" off:")).count(),
        1,
        "{ev:?}"
    );
    let mut a = msk_signal(RATE, 24.0, 0.0, 50.0, 0.0, 12.0, 0.0, 24.0, 1);
    a.extend(msk_signal(RATE, 24.0, 0.0, 100.0, 0.0, 12.0, 0.0, 1e9, 2));
    let ev = events(&go(&a, 0.0));
    assert_eq!(
        ev.iter().filter(|e| e.contains(" changed:")).count(),
        1,
        "{ev:?}"
    );
    let x = msk_signal(RATE, 40.0, 30.0, 200.0, 0.0, 12.0, 0.0, 1e9, 1);
    assert!(fact(&go(&x, 24_000.0), "carrier near the listed").contains("NAA"));
    assert!(fact(&go(&x, 25_000.0), "carrier near the listed").is_empty());
}

#[test]
fn noise_threshold_and_false() {
    // 3 dB over the noise in 2 kHz still reads 200 bit/s
    let x = msk_signal(RATE, 40.0, 0.0, 200.0, 0.0, 3.0, 0.0, 1e9, 3);
    let o = go(&x, 0.0);
    assert_eq!(fact(&o, "state"), "MSK 200 bit/s");
    for seed in 0..8 {
        let z = msk_signal(RATE, 40.0, 0.0, 200.0, 0.0, 0.0, 0.0, 0.0, 50 + seed);
        let o = go(&z, 0.0);
        assert!(
            !events(&o).iter().any(|e| e.contains(" on:")),
            "{:?}",
            events(&o)
        );
    }
    let mut g = generator();
    let x = gen_samples(g.as_mut(), (RATE * 20.0) as usize);
    let a = run(receiver().as_mut(), &x, 1);
    let b = run(receiver().as_mut(), &x, 37);
    assert_eq!(fact(&a, "state"), "MSK 200 bit/s");
    assert_eq!(events(&a), events(&b));
    robustness(receiver(), RATE);
}
