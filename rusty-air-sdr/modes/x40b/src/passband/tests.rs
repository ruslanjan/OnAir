// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::testutil::*;

fn class_at(o: &rusty_air_sdr_core::RxOutput, khz: f64) -> String {
    let mut c = String::new();
    for e in events(o) {
        let Some(r) = e.strip_prefix("Signal ") else {
            continue;
        };
        let (id, text) = r.split_once(": ").unwrap();
        let f: f64 = id.trim_end_matches(" kHz").parse().unwrap();
        if (f - khz).abs() < 0.5 && c.is_empty() {
            c = text.split(':').next().unwrap().to_owned();
        }
    }
    c
}
fn go(s: &[PbSig], sec: f64, seed: u64) -> rusty_air_sdr_core::RxOutput {
    run(receiver().as_mut(), &scene(s, RATE, sec, seed), 4096)
}

#[test]
fn each_class() {
    let cases = [
        (
            PbSig::new(PbKind::Carrier, 10_000.0, 25.0),
            10.0,
            "unmodulated carrier",
        ),
        (PbSig::new(PbKind::Cw, -6000.0, 25.0), -6.0, "CW (keyed)"),
        (
            PbSig::new(PbKind::Rtty, 4000.0, 28.0),
            4.0,
            "narrow data (PSK / FSK)",
        ),
        (
            PbSig::new(PbKind::Ssb, -3000.0, 40.0),
            -1.5,
            "SSB / voice-like",
        ),
        (
            PbSig::new(PbKind::Wide, -14_000.0, 42.0),
            -14.0,
            "wideband steady signal (FM or high-rate data)",
        ),
    ];
    for (s, k, want) in cases {
        let o = go(&[s], 14.0, 1);
        assert_eq!(class_at(&o, k), want, "{:?}: {:?}", s.kind, events(&o));
    }
}

#[test]
fn mixed_and_two_appearances() {
    let all = [
        PbSig::new(PbKind::Carrier, 10_000.0, 25.0),
        PbSig::new(PbKind::Cw, -6000.0, 25.0),
        PbSig::new(PbKind::Rtty, 4000.0, 28.0),
        PbSig::new(PbKind::Ssb, -3000.0, 40.0),
        PbSig::new(PbKind::Wide, -16_000.0, 42.0),
        PbSig::new(PbKind::Cw, 17_000.0, 22.0),
    ];
    let o = go(&all, 22.0, 3);
    assert_eq!(class_at(&o, 10.0), "unmodulated carrier");
    assert_eq!(class_at(&o, -6.0), "CW (keyed)");
    assert_eq!(class_at(&o, 4.0), "narrow data (PSK / FSK)");
    assert_eq!(class_at(&o, -1.5), "SSB / voice-like");
    assert_eq!(
        class_at(&o, -16.0),
        "wideband steady signal (FM or high-rate data)"
    );
    assert_eq!(class_at(&o, 17.0), "CW (keyed)");
    assert_eq!(events(&o).len(), 6, "{:?}", events(&o));
    let mut a = PbSig::new(PbKind::Carrier, 6000.0, 25.0);
    a.to = 8.0;
    let mut b = a;
    b.from = 12.0;
    b.to = 1e9;
    assert_eq!(go(&[a, b], 22.0, 1).text.len(), 2);
}

#[test]
fn level_threshold_and_noise() {
    // 18 dB in one bin
    let o = go(&[PbSig::new(PbKind::Carrier, 10_000.0, 18.0)], 14.0, 1);
    assert_eq!(class_at(&o, 10.0), "unmodulated carrier");
    let o = go(&[PbSig::new(PbKind::Cw, -6000.0, 18.0)], 14.0, 1);
    assert_eq!(class_at(&o, -6.0), "CW (keyed)");
    for seed in 0..2 {
        assert!(go(&[], 30.0, 40 + seed).text.is_empty());
    }
}

#[test]
fn blocks_robust() {
    let mut g = generator();
    let x = gen_samples(g.as_mut(), (RATE * 10.0) as usize);
    let a = run(receiver().as_mut(), &x, 1);
    let b = run(receiver().as_mut(), &x, 37);
    assert_eq!(events(&a).len(), 3, "{:?}", events(&a));
    assert_eq!(events(&a), events(&b));
    robustness(receiver(), RATE);
}
