// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::testutil::*;

fn go(mut g: JamGen, sec: f64) -> rusty_air_sdr_core::RxOutput {
    let x: Vec<C32> = (0..(RATE * sec) as usize).map(|_| g.sample()).collect();
    run(receiver().as_mut(), &x, 16384)
}

#[test]
fn classes() {
    assert_eq!(
        fact(&go(JamGen::new(JamKind::None, 0.0, RATE, 1), 3.5), "state"),
        "clean"
    );
    for db in [30.0, 8.0] {
        let mut g = JamGen::new(JamKind::Cw, db - 8.0, RATE, 2);
        g.center = -0.9e6;
        let o = go(g, 3.5);
        assert_eq!(fact(&o, "state"), "continuous tone", "cw {db}");
        assert!((fact_num(&o, "strongest line") + 0.9).abs() < 0.01);
        let mut g = JamGen::new(JamKind::Narrow, db, RATE, 3);
        g.center = 0.5e6;
        assert_eq!(
            fact(&go(g, 3.5), "state"),
            "narrowband interference",
            "narrow {db}"
        );
        let mut g = JamGen::new(JamKind::Chirp, db, RATE, 4);
        g.center = 0.3e6;
        g.span = 0.7 * 2.8e6;
        let o = go(g, 3.5);
        assert!(
            fact(&o, "state").starts_with("swept"),
            "chirp {db}: {}",
            fact(&o, "state")
        );
        let sr = fact_num(&o, "sweep range");
        assert!((sr - 1.96).abs() < 0.2 * 1.96, "{sr}");
        let sp = fact_num(&o, "sweep period");
        assert!((sp - 12.0).abs() < 1.0, "{sp}");
        let mut g = JamGen::new(JamKind::Wide, db, RATE, 5);
        g.from = 2.0;
        assert_eq!(
            fact(&go(g, 5.5), "state"),
            "wideband noise-like interference",
            "wide {db}"
        );
    }
}

#[test]
fn start_stop_blocks_noise() {
    let mut g = JamGen::new(JamKind::Chirp, 20.0, RATE, 6);
    g.from = 3.0;
    g.to = 7.0;
    let x: Vec<C32> = (0..(RATE * 11.0) as usize).map(|_| g.sample()).collect();
    let a = run(receiver().as_mut(), &x, 16384);
    let ev = events(&a);
    assert_eq!(ev.len(), 2, "{ev:?}");
    assert!(ev[0].starts_with("Interference") && ev[1].starts_with("State"));
    let b = run(receiver().as_mut(), &x, 37);
    assert_eq!(events(&b), ev);
    let o = go(JamGen::new(JamKind::None, 0.0, RATE, 100), 12.0);
    assert!(o.text.is_empty());
    robustness(receiver(), RATE);
}
