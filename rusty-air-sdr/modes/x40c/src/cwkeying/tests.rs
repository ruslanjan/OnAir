// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::testutil::*;

const TEXT: &str = "PARIS PARIS CQ TEST DE OA1X K ";

#[test]
fn keyer_speed_ratio_gaps_edges() {
    let sig = CwSig {
        fs: RATE,
        text: TEXT,
        wpm: 20.0,
        weight: 1.0,
        edge: 0.008,
        chirp: 0.0,
        offset: 700.0,
        cnr: 30.0,
    };
    let (_, period) = sig.schedule();
    let mut g = sig.make(1);
    let o = run_gen(
        receiver().as_mut(),
        g.as_mut(),
        (RATE * (period + 2.0)) as usize,
        4096,
    );
    let wpm = fact_num(&o, "speed");
    assert!((wpm - 20.0).abs() < 1.0, "{}", fact(&o, "speed"));
    let dd = fact(&o, "dit and dah");
    let ratio: f64 = dd
        .split("dah / dit ")
        .nth(1)
        .unwrap_or("0")
        .split(' ')
        .next()
        .unwrap()
        .parse()
        .unwrap();
    assert!((ratio - 3.0).abs() < 0.3, "{dd}");
    let gaps = fact(&o, "gaps (multiples of the dit)");
    let num = |key: &str| -> f64 {
        gaps.split(key)
            .nth(1)
            .unwrap_or("-")
            .trim()
            .split(' ')
            .next()
            .unwrap()
            .parse()
            .unwrap_or(-1.0)
    };
    assert!((num("element") - 1.0).abs() < 0.25, "{gaps}");
    assert!((num("character") - 3.0).abs() < 0.5, "{gaps}");
    assert!((num("word") - 7.0).abs() < 1.0, "{gaps}");
    assert!((fact_num(&o, "weight") - 1.0).abs() < 0.25);
    // raised-cosine edges of 8 ms: 10 - 90 % in 4.7 ms
    let rise = fact_num(&o, "rise time (10 - 90 %)");
    let fall = fact_num(&o, "fall time (90 - 10 %)");
    assert!(rise > 3.5 && rise < 7.0, "{rise}");
    assert!(fall > 3.5 && fall < 7.0, "{fall}");
    assert!(fact_num(&o, "dit scatter") < 5.0);
    assert!((fact_num(&o, "carrier") - 700.0).abs() < 5.0);
    assert!(!o.text.is_empty());
}

#[test]
fn heavy_weight_and_chirp() {
    let sig = CwSig {
        fs: RATE,
        text: TEXT,
        wpm: 15.0,
        weight: 1.3,
        edge: 0.005,
        chirp: 60.0,
        offset: -400.0,
        cnr: 30.0,
    };
    let (_, period) = sig.schedule();
    let mut g = sig.make(2);
    let o = run_gen(
        receiver().as_mut(),
        g.as_mut(),
        (RATE * (period + 2.0)) as usize,
        4096,
    );
    let wpm = fact_num(&o, "speed");
    assert!((wpm - 15.0).abs() < 1.0, "{}", fact(&o, "speed"));
    let w = fact_num(&o, "weight");
    // dit 1.3, element gap 0.7: weight 1.86
    assert!(w > 1.5 && w < 2.3, "{w}");
    let ch = fact_num(&o, "chirp");
    assert!(ch > 10.0, "{}", fact(&o, "chirp"));
}

#[test]
fn noise_only() {
    let mut r = Rng::new(5);
    let mut g = FnGen {
        id: ID,
        f: move || r.cnoise(0.3),
    };
    let o = run_gen(receiver().as_mut(), &mut g, (RATE * 10.0) as usize, 4096);
    assert!(o.text.is_empty(), "{:?}", o.text);
}

#[test]
fn blocks_and_robust() {
    let sig = CwSig {
        fs: RATE,
        text: "PARIS PARIS ",
        wpm: 25.0,
        weight: 1.0,
        edge: 0.005,
        chirp: 0.0,
        offset: 300.0,
        cnr: 25.0,
    };
    let (_, period) = sig.schedule();
    let mut g = sig.make(3);
    let x = gen_samples(g.as_mut(), (RATE * (period + 1.0)) as usize);
    let a = run(receiver().as_mut(), &x, 1);
    let b = run(receiver().as_mut(), &x, 37);
    let c = run(receiver().as_mut(), &x, 4096);
    assert!(
        !a.text.is_empty(),
        "{} {}",
        status_text(&c),
        fact(&c, "elements")
    );
    assert_eq!(events(&a), events(&b));
    assert_eq!(events(&a), events(&c));
    robustness(receiver(), RATE);
}
