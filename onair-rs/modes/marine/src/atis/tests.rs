// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ATIS tests: the test identities after voice, through noise, off frequency, with a clock error, flat FM without
//! voice; block sizes; noise and bad input.

use super::*;
use crate::util::{Collected, abuse, feed_blocks, generate};

fn run(x: &[Complex32], block: usize) -> Collected {
    let mut rx = AtisReceiver::new();
    let mut c = Collected::default();
    feed_blocks(&mut rx, x, block, &mut c);
    c
}

fn ids(c: &Collected) -> Vec<String> {
    c.decodes
        .iter()
        .map(|d| {
            d.fields
                .iter()
                .find(|(k, _)| k == "identity")
                .unwrap()
                .1
                .clone()
        })
        .collect()
}

fn signal(cfg: GenCfg, cycles: f64) -> Vec<Complex32> {
    let mut g = AtisGen::with(cfg);
    let n = (g.cycle_sec() * cycles * RATE) as usize;
    generate(&mut g, n)
}

#[test]
fn identities_after_voice() {
    // phase modulation as on the air, 12 dB carrier to noise in 12.5 kHz, 700 Hz off, 200 ppm clock error
    let x = signal(
        GenCfg {
            cfo_hz: 700.0,
            snr_db: 12.0,
            clock_ppm: 200.0,
            ..GenCfg::default()
        },
        5.0,
    );
    let c = run(&x, 4096);
    assert_eq!(ids(&c), proto::test_ids(), "{:?}", c.decodes);
    let d = &c.decodes[0];
    let f = |k: &str| {
        d.fields
            .iter()
            .find(|(n, _)| n == k)
            .map(|x| x.1.clone())
            .unwrap_or_default()
    };
    assert_eq!(f("callsign"), "PC8075");
    assert_eq!(f("country"), "Netherlands");
    let v: f64 = f("voice_sec").parse().unwrap();
    assert!(v > 0.5 && v < 1.8, "voice {v}");
    let t = c.tables.last().unwrap();
    assert_eq!(t.rows.len(), 5);
}

#[test]
fn flat_fm_without_voice_far_off() {
    let x = signal(
        GenCfg {
            phase_mod: false,
            voice_sec: 0.0,
            cfo_hz: -1600.0,
            snr_db: 15.0,
            seed: 3,
            ..GenCfg::default()
        },
        5.0,
    );
    let c = run(&x, 4096);
    assert_eq!(ids(&c), proto::test_ids(), "{:?}", c.decodes);
}

#[test]
fn block_sizes_agree() {
    let x = signal(
        GenCfg {
            snr_db: 20.0,
            ..GenCfg::default()
        },
        1.0,
    );
    let want = ids(&run(&x, 4096));
    assert_eq!(want.len(), 1);
    for b in [1, 37] {
        assert_eq!(ids(&run(&x, b)), want, "block {b}");
    }
}

#[test]
fn generator_decodes() {
    let mut g = AtisGen::new();
    let n = (g.cycle_sec() * 5.0 * RATE) as usize;
    let c = run(&generate(&mut g, n), 4096);
    assert_eq!(ids(&c), proto::test_ids());
}

#[test]
fn noise_and_bad_input() {
    let mut rx = AtisReceiver::new();
    abuse(&mut rx, RATE);
    assert!(rx.set_param("squelch", "101").is_err());
    let mut rng = Rng::new(9);
    let x: Vec<Complex32> = (0..RATE as usize * 6)
        .map(|_| Complex32::new(rng.gauss() as f32, rng.gauss() as f32))
        .collect();
    let c = run(&x, 4096);
    assert!(c.decodes.is_empty());
}
