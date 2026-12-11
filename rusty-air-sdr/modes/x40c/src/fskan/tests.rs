// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::testutil::*;

fn analyse(sig: FskSig, secs: f64) -> rusty_air_sdr_core::RxOutput {
    let fs = sig.fs;
    let mut g = sig.make(7);
    run_gen(
        receiver_at(fs).as_mut(),
        g.as_mut(),
        (fs * secs) as usize,
        8192,
    )
}

#[test]
fn two_level_msk_and_gfsk() {
    // 9600 Bd, 4.8 kHz shift (h 0.5) with a 3 kHz centre offset, CNR 25 dB in 250 kHz
    let o = analyse(
        FskSig {
            fs: RATE,
            baud: 9600.0,
            levels: 2,
            shift: 4800.0,
            centre: 3000.0,
            smooth: 0.0,
            cnr: 25.0,
        },
        4.5,
    );
    assert!(
        fact(&o, "modulation").starts_with("2-level"),
        "{}",
        fact(&o, "modulation")
    );
    assert!(fact(&o, "modulation").contains("MSK-like"));
    assert!(
        (fact_num(&o, "symbol rate") - 9600.0).abs() < 20.0,
        "{}",
        fact(&o, "symbol rate")
    );
    assert!(
        (fact_num(&o, "shift") - 4800.0).abs() < 300.0,
        "{}",
        fact(&o, "shift")
    );
    assert!((fact_num(&o, "centre frequency") - 3000.0).abs() < 150.0);
    assert_eq!(o.text.len(), 1, "{:?}", o.text);
    // 1200 Bd GFSK-like, 2 kHz shift
    let o = analyse(
        FskSig {
            fs: RATE,
            baud: 1200.0,
            levels: 2,
            shift: 2000.0,
            centre: -1000.0,
            smooth: 0.5,
            cnr: 30.0,
        },
        4.5,
    );
    assert!(
        (fact_num(&o, "symbol rate") - 1200.0).abs() < 5.0,
        "{}",
        fact(&o, "symbol rate")
    );
    let sh = fact_num(&o, "shift");
    assert!(sh > 1600.0 && sh < 2100.0, "{sh}");
}

#[test]
fn four_level() {
    let o = analyse(
        FskSig {
            fs: RATE,
            baud: 4800.0,
            levels: 4,
            shift: 2400.0,
            centre: 0.0,
            smooth: 0.0,
            cnr: 35.0,
        },
        4.5,
    );
    assert!(
        fact(&o, "modulation").starts_with("4-level"),
        "{} / {}",
        fact(&o, "modulation"),
        fact(&o, "levels")
    );
    assert!((fact_num(&o, "symbol rate") - 4800.0).abs() < 10.0);
    assert!(
        (fact_num(&o, "shift") - 2400.0).abs() < 200.0,
        "{}",
        fact(&o, "shift")
    );
    assert!(
        fact(&o, "level spacing").starts_with("equal"),
        "{}",
        fact(&o, "level spacing")
    );
}

#[test]
fn noise_and_carrier_find_nothing() {
    let mut r = Rng::new(3);
    let mut g = FnGen {
        id: ID,
        f: move || r.cnoise(0.5),
    };
    let o = run_gen(receiver().as_mut(), &mut g, (RATE * 4.5) as usize, 8192);
    assert!(o.text.is_empty(), "{:?}", o.text);
    let mut r = Rng::new(4);
    let mut g = FnGen {
        id: ID,
        f: move || C32::new(0.5, 0.0) + r.cnoise(0.01),
    };
    let o = run_gen(receiver().as_mut(), &mut g, (RATE * 4.5) as usize, 8192);
    assert!(o.text.is_empty(), "{:?}", o.text);
}

#[test]
fn blocks_and_robust() {
    let mut g = FskSig {
        fs: RATE,
        baud: 2400.0,
        levels: 2,
        shift: 3000.0,
        centre: 500.0,
        smooth: 0.0,
        cnr: 30.0,
    }
    .make(4);
    let x = gen_samples(g.as_mut(), (RATE * 2.2) as usize);
    let a = run(receiver().as_mut(), &x, 1);
    let b = run(receiver().as_mut(), &x, 37);
    let c = run(receiver().as_mut(), &x, 4096);
    assert_eq!(a.text.len(), 1);
    assert_eq!(events(&a), events(&b));
    assert_eq!(events(&a), events(&c));
    robustness(receiver(), RATE);
}
