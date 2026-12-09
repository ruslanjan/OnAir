// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::testutil::*;

/// "-31.0 dB" or "under -70 dB": the number and whether it is a floor.
fn lv(s: &str) -> (f64, bool) {
    if let Some(r) = s.strip_prefix("under -") {
        return (r.split(' ').next().unwrap().parse().unwrap(), true);
    }
    (
        s.trim_start_matches('-')
            .split(' ')
            .next()
            .unwrap()
            .parse()
            .unwrap_or(-1.0),
        false,
    )
}

#[test]
fn one_and_two_tones() {
    for usb in [true, false] {
        let sg = if usb { 1.0 } else { -1.0 };
        let d = if usb { 35.0 } else { -20.0 };
        let nz = noise_for(95.0, 3000.0, RATE);
        let x = scene(
            RATE,
            10.0,
            &[
                (d, -50.0),
                (d + sg * 1000.0, 0.0),
                (d - sg * 1000.0, -55.0),
                (d + sg * 2000.0, -60.0),
                (d + sg * 3000.0, -58.0),
            ],
            nz,
            4,
        );
        let o = run(receiver().as_mut(), &x, 4096);
        let (v, u) = lv(&fact(&o, "carrier leak"));
        assert!(!u && (v - 50.0).abs() < 1.5, "{}", fact(&o, "carrier leak"));
        assert!((lv(&fact(&o, "opposite sideband")).0 - 55.0).abs() < 1.5);
        assert!((lv(&fact(&o, "harmonic 2 of the audio tone")).0 - 60.0).abs() < 1.5);
        assert!((lv(&fact(&o, "harmonic 3 of the audio tone")).0 - 58.0).abs() < 1.5);
        assert!(fact(&o, "sideband").starts_with(if usb { "upper" } else { "lower" }));
        assert!(
            status_text(&o).starts_with("one tone 1000 Hz"),
            "{}",
            status_text(&o)
        );

        let x = scene(
            RATE,
            10.0,
            &[
                (d, -48.0),
                (d + sg * 1000.0, 0.0),
                (d + sg * 1700.0, 0.0),
                (d + sg * 300.0, -31.0),
                (d + sg * 2400.0, -34.0),
                (d + sg * 3100.0, -47.0),
                (d - sg * 1000.0, -52.0),
            ],
            nz,
            5,
        );
        let o = run(receiver().as_mut(), &x, 4096);
        let (v, u) = lv(&fact(&o, "IMD3"));
        assert!(!u && (v - 31.0).abs() < 1.5, "{}", fact(&o, "IMD3"));
        assert!(
            fact(&o, "IMD3").contains("-37.0 dB under PEP")
                || fact(&o, "IMD3").contains("-36.9")
                || fact(&o, "IMD3").contains("-37.1"),
            "{}",
            fact(&o, "IMD3")
        );
        let (v, u) = lv(&fact(&o, "IMD5"));
        assert!(!u && (v - 47.0).abs() < 1.5);
        assert!(lv(&fact(&o, "IMD7")).1);
        assert!((lv(&fact(&o, "carrier leak")).0 - 48.0).abs() < 1.5);
        assert!((lv(&fact(&o, "opposite sideband")).0 - 52.0).abs() < 1.5);
        assert!(status_text(&o).starts_with("two tones 1000 and 1700 Hz"));
    }
}

#[test]
fn noise_floor_and_no_tone() {
    // 70 dB tone to noise in 3 kHz still reads a -50 dB harmonic
    let x = scene(
        RATE,
        10.0,
        &[(1000.0, 0.0), (2000.0, -50.0)],
        noise_for(70.0, 3000.0, RATE),
        7,
    );
    let (v, u) = lv(&fact(
        &run(receiver().as_mut(), &x, 4096),
        "harmonic 2 of the audio tone",
    ));
    assert!(!u && (v - 50.0).abs() < 1.5);
    let x = scene(RATE, 10.0, &[], 1.0, 3);
    assert!(run(receiver().as_mut(), &x, 4096).text.is_empty());
    let x = scene(RATE, 10.0, &[(5.0, 0.0)], noise_for(60.0, 3000.0, RATE), 3);
    assert!(run(receiver().as_mut(), &x, 4096).text.is_empty());
}

#[test]
fn blocks_robust() {
    let mut g = generator();
    let x = gen_samples(g.as_mut(), (RATE * 7.0) as usize);
    let a = run(receiver().as_mut(), &x, 1);
    let b = run(receiver().as_mut(), &x, 37);
    assert_eq!(events(&a), events(&b));
    assert!(fact(&a, "IMD3").starts_with("-31"), "{}", fact(&a, "IMD3"));
    robustness(receiver(), RATE);
}
