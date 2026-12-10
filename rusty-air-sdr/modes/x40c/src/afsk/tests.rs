// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::testutil::*;

fn last_fields(o: &rusty_air_sdr_core::RxOutput) -> (f64, f64, f64, f64) {
    (
        fact_num(o, "mark tone"),
        fact_num(o, "space tone"),
        fact_num(o, "twist (space over mark)"),
        fact_num(o, "peak deviation of the burst"),
    )
}

#[test]
fn bursts_tones_twist_deviation() {
    for (mark, space, twist, dev) in [
        (1200.0, 2200.0, -3.0, 3000.0),
        (1180.0, 2230.0, 2.0, 2000.0),
    ] {
        let mut g = AfskSig {
            fs: RATE,
            mark,
            space,
            dev,
            twist,
            len: 0.8,
            period: 2.0,
            cnr: 30.0,
        }
        .make(3);
        let o = run_gen(receiver().as_mut(), g.as_mut(), (RATE * 9.0) as usize, 4096);
        let ev = events(&o);
        assert!(ev.len() >= 3 && ev.len() <= 5, "{ev:?}");
        let (m, s, tw, pk) = last_fields(&o);
        assert!((m - mark).abs() < 25.0, "mark {m}");
        assert!((s - space).abs() < 40.0, "space {s}");
        assert!((tw - twist).abs() < 1.5, "twist {tw}");
        // the peak of the louder tone, about dev * max(1, 10^(twist/20))
        let want = dev * 10f64.powf(twist.max(0.0) / 20.0) / 1000.0;
        assert!((pk - want).abs() < 0.2 * want, "peak {pk} want {want}");
        assert!(fact(&o, "last burst").contains("s after the one before"));
    }
}

#[test]
fn carrier_only_no_burst() {
    let mut g = AfskSig {
        fs: RATE,
        mark: 1200.0,
        space: 2200.0,
        dev: 3000.0,
        twist: 0.0,
        len: 0.0,
        period: 2.0,
        cnr: 25.0,
    }
    .make(4);
    let o = run_gen(receiver().as_mut(), g.as_mut(), (RATE * 8.0) as usize, 4096);
    assert!(o.text.is_empty(), "{:?}", o.text);
}

#[test]
fn blocks_and_robust() {
    let mut g = AfskSig {
        fs: RATE,
        mark: 1200.0,
        space: 2200.0,
        dev: 3000.0,
        twist: 0.0,
        len: 0.5,
        period: 1.5,
        cnr: 20.0,
    }
    .make(5);
    let x = gen_samples(g.as_mut(), (RATE * 5.0) as usize);
    let a = run(receiver().as_mut(), &x, 1);
    let b = run(receiver().as_mut(), &x, 37);
    let c = run(receiver().as_mut(), &x, 4096);
    assert!(!a.text.is_empty());
    assert_eq!(events(&a), events(&b));
    assert_eq!(events(&a), events(&c));
    robustness(receiver(), RATE);
}
