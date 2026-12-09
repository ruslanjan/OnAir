// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn rows_detected_and_noise_not() {
    // the C++ case 1: B0329+54 like, 120 s, S/N 0.4 per channel and row, 0.6 % duty
    let c = PulsarFolder::new(PulsarConfig {
        period_s: 0.714520,
        dm: 26.76,
        ..PulsarConfig::default()
    })
    .config()
    .clone();
    let rows = render_rows(&c, 120.0, 0.4, 5, 0.006, 26.76, 0.714520, 0.05);
    let r = search(&c, &rows);
    assert!(r.ok, "S/N {}", r.snr);
    assert!(
        (r.dm - 26.76).abs() <= 2.5 && (r.period_s / 0.714520 - 1.0).abs() < 4e-5,
        "{} {}",
        r.dm,
        r.period_s
    );
    assert_eq!(r.profile.len(), 64);
    // too weak, and noise alone
    let rows = render_rows(&c, 120.0, 0.02, 7, 0.006, 26.76, 0.714520, 0.05);
    assert!(!search(&c, &rows).ok);
    for seed in 0..2 {
        let rows = render_rows(&c, 60.0, 0.0, 100 + seed, 0.03, 26.76, 0.714520, 0.05);
        let r = search(&c, &rows);
        assert!(!r.ok, "noise: S/N {}", r.snr);
    }
    let a = required_area_m2(1.5, 2.4e6, 80.0, 3600.0, 0.03, 5.0);
    assert!(a > 0.5 && a < 2.0, "{a}");
}

#[test]
fn iq_front_end() {
    let c = PulsarConfig {
        period_s: 0.25,
        dm: 10.0,
        ..PulsarConfig::default()
    };
    let mut g = PulsarSignal::new(c.clone(), 0.2, 3);
    let mut f = PulsarFolder::new(c);
    let mut buf = vec![Complex32::default(); 65536];
    while f.observed_sec() < 4.0 {
        g.fill(&mut buf, 1.0);
        f.feed(&buf);
    }
    let r = search(f.config(), f.series());
    assert!(
        r.ok && (r.period_s / 0.25 - 1.0).abs() <= 2e-4,
        "S/N {} period {}",
        r.snr,
        r.period_s
    );
}
