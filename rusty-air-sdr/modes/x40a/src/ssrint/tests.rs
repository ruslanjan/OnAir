// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::testutil::*;

#[test]
fn modes_counted() {
    let tr = [
        SsrTrain {
            kind: 2,
            prf: 200.0,
            amp: 1.0,
            p2: 0.0,
            p4: 0,
        },
        SsrTrain {
            kind: 4,
            prf: 150.0,
            amp: 0.8,
            p2: 0.0,
            p4: 1,
        },
        SsrTrain {
            kind: 7,
            prf: 40.0,
            amp: 0.9,
            p2: 0.0,
            p4: 0,
        },
        SsrTrain {
            kind: 1,
            prf: 90.0,
            amp: 0.6,
            p2: 0.6,
            p4: 0,
        },
    ];
    // pulses about 30 dB over the noise
    let x = ssr_scene(RATE, 4.3, &tr, 1e-3, 30e3, 3);
    let o = run(receiver().as_mut(), &x, 8192);
    let n = |k: &str| fact_num(&o, k);
    assert!(
        (n("Mode A") - 400.0).abs() < 25.0,
        "A {}",
        fact(&o, "Mode A")
    );
    assert!(
        (n("Mode C + P4 (A/C-only all-call)") - 300.0).abs() < 25.0,
        "{:?}",
        last_table(&o, "-facts")
    );
    assert!((n("Mode S (112 bit)") - 80.0).abs() < 8.0);
    assert!((n("Mode 2 (P2: side lobe, suppressed)") - 180.0).abs() < 15.0);
    assert!(last_table(&o, "-plot0").is_some());
}

#[test]
fn blocks_noise_robust() {
    let tr = [SsrTrain {
        kind: 2,
        prf: 300.0,
        amp: 1.0,
        p2: 0.0,
        p4: 0,
    }];
    let x = ssr_scene(RATE, 2.2, &tr, 1e-3, 0.0, 4);
    let a = run(receiver().as_mut(), &x, 37);
    let b = run(receiver().as_mut(), &x, 4096);
    assert_eq!(events(&a), events(&b));
    assert_eq!(a.text.len(), 1);
    let mut z = vec![C32::default(); (RATE * 4.2) as usize];
    add_noise(&mut z, 0.1, 5);
    let o = run(receiver().as_mut(), &z, 8192);
    assert!(o.text.is_empty(), "{:?}", o.text);
    robustness(receiver(), RATE);
}
