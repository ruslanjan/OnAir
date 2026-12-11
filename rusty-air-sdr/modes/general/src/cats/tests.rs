// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::rx::{CatsGen, CatsRx, FS};
use crate::common::test_util::{Stretch, run};
use crate::common::{Rng, noise_var};
use rusty_air_sdr_core::{Complex32, Decode, Receiver, RxOutput};

const SECS: f64 = 6.3;

fn decode(snr: f32, cfo: f64, ratio: f64, block: usize, seed: u64) -> Vec<Decode> {
    let mut g = CatsGen::new(None, 1);
    let mut rx = CatsRx::new();
    let var = noise_var(0.25, snr, 9_600.0, FS);
    if ratio != 1.0 {
        let mut s = Stretch::new(&mut g, ratio);
        run(&mut s, &mut rx, FS, SECS, cfo, var, block, seed).0
    } else {
        run(&mut g, &mut rx, FS, SECS, cfo, var, block, seed).0
    }
}

fn check(d: &[Decode]) {
    let s: Vec<&str> = d.iter().map(|x| x.summary.as_str()).collect();
    // packets start at 0, 1, 2, ... s: the windows end at 1.5, 2.0 ... 6.0 s, so those of 0 .. 5 s are found, each once
    assert_eq!(d.len(), 6, "{s:#?}");
    for (i, x) in d.iter().enumerate() {
        if i % 2 == 0 {
            assert_eq!(
                x.summary,
                "TEST-1: 52.25000, -1.50000, 30128 m \"RustyAirSDR test balloon\""
            );
            let (lat, lon) = x.position.unwrap();
            assert!((lat - 52.25).abs() < 1e-6 && (lon + 1.5).abs() < 1e-6);
        } else {
            assert!(
                x.summary.starts_with("N0CALL-0 \"CATS ground station"),
                "{}",
                x.summary
            );
            assert!(x.position.is_none());
        }
    }
}

#[test]
fn clean_and_noisy() {
    check(&decode(30.0, 0.0, 1.0, 4096, 1));
    check(&decode(11.0, 0.0, 1.0, 4096, 2));
}

#[test]
fn offsets() {
    check(&decode(15.0, 1500.0, 1.0, 4096, 3));
    check(&decode(15.0, -1000.0, 1.0001, 4096, 4));
}

#[test]
fn block_sizes_agree() {
    let a: Vec<String> = decode(14.0, 300.0, 1.0, 4096, 7)
        .into_iter()
        .map(|d| d.summary)
        .collect();
    assert_eq!(a.len(), 6);
    for b in [1, 37] {
        let x: Vec<String> = decode(14.0, 300.0, 1.0, b, 7)
            .into_iter()
            .map(|d| d.summary)
            .collect();
        assert_eq!(a, x, "block {b}");
    }
}

#[test]
fn bad_input() {
    let mut rx = CatsRx::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    rx.process(
        &vec![Complex32::new(f32::NAN, f32::INFINITY); 5000],
        &mut out,
    );
    let mut r = Rng::new(9);
    let junk: Vec<Complex32> = (0..300_000)
        .map(|_| Complex32::new(r.gauss(), r.gauss()))
        .collect();
    rx.process(&junk, &mut out);
    assert!(out.decodes.is_empty());
    let _ = rx.status();
}
