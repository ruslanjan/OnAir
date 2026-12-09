// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::testutil::*;

#[test]
fn rayleigh_against_theory() {
    for fd in [5.0, 50.0] {
        let x = FadingChan::new(RATE, fd, 0.0, 800.0, 3.0, 1e-4).take(65.0);
        let o = run(receiver().as_mut(), &x, 4096);
        let lcr = fact_num(&o, "fade rate at -10 dB");
        assert!(
            (lcr - 0.717 * fd).abs() < 0.3 * 0.717 * fd,
            "fd {fd}: lcr {lcr}"
        );
        let afd = fact_num(&o, "average fade length at -10 dB") / 1000.0;
        assert!(
            (afd - 0.1328 / fd).abs() < 0.35 * 0.1328 / fd,
            "fd {fd}: afd {afd}"
        );
        let dopp = fact_num(&o, "Doppler spread");
        let want = fd / 2f64.sqrt();
        assert!((dopp - want).abs() < 0.3 * want, "fd {fd}: dopp {dopp}");
        let k = fact(&o, "Rician K-factor");
        assert!(k.starts_with("0 (Rayleigh") || k.starts_with('-'), "{k}");
        let s4 = fact_num(&o, "scintillation index S4");
        assert!((s4 - 1.0).abs() < 0.12, "S4 {s4}");
    }
}

#[test]
fn rician_k_and_clean() {
    for kdb in [10.0, 3.0] {
        let k = 10f64.powf(kdb / 10.0);
        // carrier to noise 40 dB in 1 kHz
        let x = FadingChan::new(RATE, 8.0, k, -1700.0, 2.0, 1e-4 * RATE / 1000.0).take(50.0);
        let o = run(receiver().as_mut(), &x, 4096);
        let rd = fact_num(&o, "Rician K-factor");
        assert!((rd - kdb).abs() < 2.0, "K {kdb}: {rd}");
    }
    let x = FadingChan::new(RATE, 5.0, 1e6, 400.0, 0.0, 1e-4).take(42.0);
    let o = run(receiver().as_mut(), &x, 4096);
    assert!(fact(&o, "Rician K-factor").starts_with("above 40 dB"));
}

#[test]
fn lost_found_noise_blocks() {
    let mut c = FadingChan::new(RATE, 5.0, 3.0, 0.0, 0.0, 1e-4);
    c.off = Some((20.0, 30.0));
    let x = c.take(45.0);
    let o = run(receiver().as_mut(), &x, 4096);
    let n = o.text.iter().filter(|t| t.text.contains("Carrier")).count();
    assert!(n >= 3, "{:?}", o.text);
    let b = run(receiver().as_mut(), &x, 37);
    assert_eq!(events(&o), events(&b));
    let mut z = vec![C32::default(); (RATE * 40.0) as usize];
    add_noise(&mut z, 0.7, 5);
    assert!(run(receiver().as_mut(), &z, 4096).text.is_empty());
    robustness(receiver(), RATE);
}
