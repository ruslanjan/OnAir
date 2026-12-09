// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::testutil::*;

#[test]
fn bandwidths_centre_snr() {
    // 25 kHz wide at +120 kHz, 25 dB over the noise in its band
    let mut rx = receiver();
    rx.set_tuning(145e6, 0.0);
    let mut g = occbw_gen(RATE, 25_000.0, 120_000.0, 25.0 - 16.0, None, 1);
    let o = run_gen(rx.as_mut(), g.as_mut(), (RATE * 2.2) as usize, 65536);
    let obw = fact_num(&o, "occupied bandwidth (99 %)");
    assert!(
        obw > 23.0 && obw < 26.5,
        "{}",
        fact(&o, "occupied bandwidth (99 %)")
    );
    let c = fact(&o, "centre of the signal");
    let off: f64 = c
        .split('(')
        .nth(1)
        .unwrap()
        .split(' ')
        .next()
        .unwrap()
        .parse()
        .unwrap();
    assert!((off - 120_000.0).abs() < 600.0, "{c}");
    assert!(c.starts_with("145.12"), "{c}");
    let b26 = fact(&o, "bandwidth at -20 / -26 dB");
    let w26: f64 = b26
        .split(" / ")
        .nth(1)
        .unwrap()
        .split(' ')
        .next()
        .unwrap()
        .parse()
        .unwrap();
    assert!(w26 > 24.0 && w26 < 30.0, "{b26}");
    let snr: f64 = fact(&o, "signal power")
        .split(", ")
        .nth(1)
        .unwrap()
        .split(' ')
        .next()
        .unwrap()
        .parse()
        .unwrap();
    assert!((snr - 25.0).abs() < 1.5, "{snr}");
    assert_eq!(o.text.len(), 1);
    assert!(o.images.iter().any(|i| i.key == "occ_bw-plot0"));
}

#[test]
fn neighbour_in_alternate_band() {
    // a neighbour as wide, 20 dB under, 2.5 bandwidths up (a neighbour closer than 1 % of the span is bridged into the signal)
    let mut g = occbw_gen(
        RATE,
        20_000.0,
        -50_000.0,
        30.0 - 17.0,
        Some((50_000.0, 20.0)),
        2,
    );
    let o = run_gen(
        receiver().as_mut(),
        g.as_mut(),
        (RATE * 2.2) as usize,
        65536,
    );
    let num2 = |a: &str| -> (f64, f64) {
        let lo: f64 = a.split(' ').next().unwrap().parse().unwrap();
        let hi: f64 = a
            .split(" / ")
            .nth(1)
            .unwrap()
            .split(' ')
            .next()
            .unwrap()
            .parse()
            .unwrap();
        (lo, hi)
    };
    let a = fact(&o, "alternate power, lower / upper");
    let (lo, hi) = num2(&a);
    assert!((hi - 20.0).abs() < 2.0, "{a}");
    assert!(lo > 27.0, "{a}");
    let a = fact(&o, "adjacent power, lower / upper");
    let (lo, hi) = num2(&a);
    assert!(lo > 27.0 && hi > 25.0, "{a}");
}

#[test]
fn noise_only_and_blocks() {
    let mut r = Rng::new(3);
    let mut g = FnGen {
        id: ID,
        f: move || r.cnoise(0.1),
    };
    let o = run_gen(receiver().as_mut(), &mut g, (RATE * 2.2) as usize, 65536);
    assert!(o.text.is_empty(), "{:?}", o.text);
    let fs = 250_000.0;
    let mut g = occbw_gen(fs, 12_500.0, 30_000.0, 15.0, None, 4);
    let x = gen_samples(g.as_mut(), (fs * 1.2) as usize);
    let a = run(receiver_at(fs).as_mut(), &x, 1);
    let b = run(receiver_at(fs).as_mut(), &x, 37);
    let c = run(receiver_at(fs).as_mut(), &x, 4096);
    assert_eq!(a.text.len(), 1);
    assert_eq!(events(&a), events(&b));
    assert_eq!(events(&a), events(&c));
    robustness(receiver(), RATE);
}
