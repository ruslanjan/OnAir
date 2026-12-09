// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::testutil::*;

#[test]
fn warm_up_step_settle_drift() {
    let sig = TxSig {
        fs: RATE,
        first: 4.0,
        len: 5.0,
        period: 8.0,
        fin: -250.0,
        step: 400.0,
        tau: 0.4,
        drift: 3.0,
        cnr: 25.0,
    };
    let mut g = sig.make(1);
    let mut rx = receiver();
    rx.set_tuning(146.52e6, 0.0);
    let o = run_gen(rx.as_mut(), g.as_mut(), (RATE * 20.0) as usize, 4096);
    let ev = events(&o);
    assert_eq!(ev.len(), 2, "{ev:?}");
    let start = fact_num(&o, "frequency at the start");
    let fin = fact_num(&o, "frequency at the end");
    // at 0.125 s: -250 + 400 e^(-0.31) + 0.4 = +43; at 4.8 s: -250 + 14.4 = -236
    assert!((start - 43.0).abs() < 30.0, "{start}");
    assert!((fin + 236.0).abs() < 10.0, "{fin}");
    let st = fact_num(&o, "settling time");
    // within 10 % of a 280 Hz step of the drifting final value: about 1.6 s with the drift
    assert!(st > 0.6 && st < 3.0, "{st}");
    let dr = fact_num(&o, "drift (second half)");
    assert!((dr - 3.0).abs() < 1.0, "{dr}");
    assert!(fact(&o, "mean offset").contains("ppm of 146.5200 MHz"));
}

#[test]
fn short_and_none() {
    let mut g = TxSig {
        fs: RATE,
        first: 4.0,
        len: 0.6,
        period: 3.0,
        fin: 0.0,
        step: 0.0,
        tau: 1.0,
        drift: 0.0,
        cnr: 25.0,
    }
    .make(2);
    let o = run_gen(
        receiver().as_mut(),
        g.as_mut(),
        (RATE * 12.0) as usize,
        4096,
    );
    assert!(o.text.is_empty(), "{:?}", o.text);
    assert!(
        status_text(&o).contains("none of 1 s or more"),
        "{}",
        status_text(&o)
    );
    let mut r = Rng::new(3);
    let mut g = FnGen {
        id: ID,
        f: move || r.cnoise(0.1),
    };
    let o = run_gen(receiver().as_mut(), &mut g, (RATE * 10.0) as usize, 4096);
    assert!(o.text.is_empty());
}

#[test]
fn blocks_and_robust() {
    let mut g = TxSig {
        fs: RATE,
        first: 3.5,
        len: 2.0,
        period: 10.0,
        fin: 50.0,
        step: 100.0,
        tau: 0.2,
        drift: 0.0,
        cnr: 25.0,
    }
    .make(4);
    let x = gen_samples(g.as_mut(), (RATE * 6.5) as usize);
    let a = run(receiver().as_mut(), &x, 1);
    let b = run(receiver().as_mut(), &x, 37);
    let c = run(receiver().as_mut(), &x, 4096);
    assert_eq!(a.text.len(), 1);
    assert_eq!(events(&a), events(&b));
    assert_eq!(events(&a), events(&c));
    robustness(receiver(), RATE);
}
