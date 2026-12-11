// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::testutil::*;

fn modn(o: &rusty_air_sdr_core::RxOutput) -> String {
    fact(o, "modulation")
        .split(' ')
        .next()
        .unwrap_or("")
        .to_owned()
}

#[test]
fn orders_rates_offsets() {
    for (m, nm, rs, al, off, ppm) in [
        (2, "BPSK", 2400.0, 0.35, 0.0, 0.0),
        (4, "QPSK", 9600.0, 0.2, 7300.0, 150.0),
        (8, "8-PSK", 24_000.0, 0.35, -12_300.0, 0.0),
        (8, "8-PSK", 9600.0, 0.2, 3000.0, 0.0),
        (2, "BPSK", 24_000.0, 0.2, -4000.0, 0.0),
    ] {
        let mut x = mpsk(m, rs, al, RATE, 6.0, off, ppm, 3, m == 4);
        add_noise(&mut x, sigma_esn0(28.0, rs, RATE), 11);
        let o = run(receiver().as_mut(), &x, 4096);
        assert_eq!(modn(&o), nm, "{nm} {rs}: {}", status_text(&o));
        let want = rs * (1.0 + ppm * 1e-6);
        assert!(
            (fact_num(&o, "symbol rate") - want).abs() < 0.002 * rs + 1.0,
            "{}",
            fact(&o, "symbol rate")
        );
        assert!((fact_num(&o, "carrier offset") - off).abs() < 60.0);
        let mer = fact_num(&o, "MER");
        assert!(mer > 24.0 && mer < 31.5, "{nm} {rs}: MER {mer}");
        assert!(o.images.iter().any(|i| i.key == "mer-constellation"));
    }
}

#[test]
fn noise_sweep() {
    for (m, nm, en) in [
        (2, "BPSK", 10.0),
        (4, "QPSK", 12.0),
        (4, "QPSK", 18.0),
        (8, "8-PSK", 18.0),
    ] {
        let mut x = mpsk(m, 9600.0, 0.35, RATE, 6.0, 2100.0, 0.0, 20, false);
        add_noise(&mut x, sigma_esn0(en, 9600.0, RATE), 40);
        let o = run(receiver().as_mut(), &x, 4096);
        assert_eq!(modn(&o), nm, "{nm} {en}");
        assert!(
            (fact_num(&o, "MER") - en).abs() < 2.0,
            "{nm} {en}: {}",
            fact(&o, "MER")
        );
    }
}

#[test]
fn no_false_lock_blocks_robust() {
    let mut r = Rng::new(2);
    let z: Vec<C32> = (0..(RATE * 8.0) as usize).map(|_| r.cnoise(0.7)).collect();
    assert!(run(receiver().as_mut(), &z, 4096).text.is_empty());
    let c: Vec<C32> = (0..(RATE * 8.0) as usize)
        .map(|i| {
            let p = 2.0 * PI * 3000.0 * i as f64 / RATE;
            C32::new(p.cos() as f32, p.sin() as f32) + r.cnoise(0.07)
        })
        .collect();
    assert!(run(receiver().as_mut(), &c, 4096).text.is_empty());
    let mut fm = FmMod::default();
    let f: Vec<C32> = (0..(RATE * 8.0) as usize)
        .map(|i| {
            let t = i as f64 / RATE;
            fm.step(
                2000.0
                    + 3000.0 * (2.0 * PI * 440.0 * t).sin()
                    + 1500.0 * (2.0 * PI * 1100.0 * t).sin(),
                RATE,
            ) + r.cnoise(0.07)
        })
        .collect();
    assert!(run(receiver().as_mut(), &f, 4096).text.is_empty());
    let mut g = generator();
    let x = gen_samples(g.as_mut(), (RATE * 5.0) as usize);
    let a = run(receiver().as_mut(), &x, 37);
    let b = run(receiver().as_mut(), &x, 4096);
    assert_eq!(events(&a), events(&b));
    assert_eq!(modn(&a), "QPSK");
    robustness(receiver(), RATE);
}
