// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::testutil::*;

const FS: f64 = 250_000.0;

fn evs() -> Vec<(u64, Glitch)> {
    vec![
        (50_000, Glitch::Drop(3)),
        (100_000, Glitch::Repeat(2)),
        (150_000, Glitch::Zeros(40)),
        (200_000, Glitch::Block),
        (250_000, Glitch::Gain(3.0)),
        (300_000, Glitch::Drop(1)),
    ]
}

#[test]
fn every_kind_of_glitch() {
    let mut g = glitch_gen(FS, 7_000.0, 30.0, evs(), 1);
    let o = run_gen(receiver_at(FS).as_mut(), g.as_mut(), 375_000, 4096);
    let ev = events(&o);
    let has = |k: &str, txt: &str| ev.iter().any(|e| e.starts_with(k) && e.contains(txt));
    assert!(
        has("Dropped samples 0.20", "about 3 sample(s) missing"),
        "{ev:?}"
    );
    assert!(
        has("Repeated samples 0.40", "about 2 sample(s) repeated"),
        "{ev:?}"
    );
    assert!(has("Zero run 0.6", ""), "{ev:?}");
    assert!(has("Repeated block 0.8", ""), "{ev:?}");
    assert!(has("Level step +3.0 dB", ""), "{ev:?}");
    assert!(
        has("Dropped samples 1.20", "about 1 sample(s) missing"),
        "{ev:?}"
    );
    // the zero run also breaks the tone: a step of -40 samples (or what it wraps to) is allowed; nothing else
    assert!(ev.len() <= 8, "{ev:?}");
    assert!((fact_num(&o, "watched tone") - 7000.0).abs() < 2.0);
}

#[test]
fn clean_stream_and_noise() {
    let mut g = glitch_gen(FS, -12_000.0, 30.0, vec![], 2);
    let o = run_gen(
        receiver_at(FS).as_mut(),
        g.as_mut(),
        (FS * 4.0) as usize,
        4096,
    );
    assert!(o.text.is_empty(), "{:?}", o.text);
    let mut r = Rng::new(3);
    let mut g = FnGen {
        id: ID,
        f: move || r.cnoise(0.3),
    };
    let o = run_gen(receiver_at(FS).as_mut(), &mut g, (FS * 4.0) as usize, 4096);
    assert!(o.text.is_empty(), "{:?}", o.text);
    assert!(fact(&o, "watched tone").starts_with("none"));
}

#[test]
fn blocks_and_robust() {
    let mut g = glitch_gen(FS, 5_000.0, 30.0, evs(), 4);
    let x = gen_samples(g.as_mut(), 350_000);
    let a = run(receiver_at(FS).as_mut(), &x, 1);
    let b = run(receiver_at(FS).as_mut(), &x, 37);
    let c = run(receiver_at(FS).as_mut(), &x, 4096);
    assert!(a.text.len() >= 5);
    assert_eq!(events(&a), events(&b));
    assert_eq!(events(&a), events(&c));
    robustness(receiver(), RATE);
}
