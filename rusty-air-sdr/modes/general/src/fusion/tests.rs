// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::rx::{FS, FusionRx};
use super::signal::{FusionGen, test_schedule};
use crate::common::test_util::{Stretch, run};
use crate::common::{Rng, noise_var};
use rusty_air_sdr_core::{Complex32, Decode, Receiver, RxOutput};

const SECS: f64 = 7.2;

fn decode(snr: f32, cfo: f64, ratio: f64, block: usize, seed: u64) -> Vec<Decode> {
    let mut g = FusionGen::new(test_schedule(), None, 1);
    let mut rx = FusionRx::new();
    let var = noise_var(0.5, snr, 12_500.0, FS);
    if ratio != 1.0 {
        let mut s = Stretch::new(&mut g, ratio);
        run(&mut s, &mut rx, FS, SECS, cfo, var, block, seed).0
    } else {
        run(&mut g, &mut rx, FS, SECS, cfo, var, block, seed).0
    }
}

fn field<'a>(d: &'a Decode, k: &str) -> Option<&'a str> {
    d.fields.iter().find(|f| f.0 == k).map(|f| f.1.as_str())
}

fn check(d: &[Decode]) {
    let s: Vec<&str> = d.iter().map(|x| x.summary.as_str()).collect();
    assert_eq!(d.len(), 3, "{s:#?}");
    assert!(
        s[0].starts_with("LY1TST -> CQCQCQ via LY0VNO, V/D mode 1: "),
        "{}",
        s[0]
    );
    assert!(s[0].ends_with("RustyAirSDR Fusion test 73"), "{}", s[0]);
    assert_eq!(field(&d[0], "voice_subframes"), Some("120"));
    assert_eq!(field(&d[0], "rem1"), Some("G0abc"));
    assert_eq!(field(&d[0], "radio"), Some("FT-3D"));
    let (lat, lon) = d[0].position.expect("position");
    assert!(
        (lat - 54.6872).abs() < 2e-4 && (lon - 25.2797).abs() < 2e-4,
        "{lat} {lon}"
    );
    assert_eq!(s[1], "N0CALL -> ALL, V/D mode 2: Hello V/D mode 2");
    assert_eq!(field(&d[1], "squelch_code"), Some("42"));
    assert_eq!(field(&d[1], "voice_subframes"), Some("80"));
    assert_eq!(s[2], "N0CALL -> CQCQCQ, voice FR");
    assert_eq!(field(&d[2], "voice_subframes"), Some("27"));
    assert!(d.iter().all(|x| field(x, "end") == Some("terminator")));
}

#[test]
fn clean_and_noisy() {
    check(&decode(30.0, 0.0, 1.0, 4096, 1));
    check(&decode(10.0, 0.0, 1.0, 4096, 2));
}

#[test]
fn offsets() {
    check(&decode(15.0, 800.0, 1.0, 4096, 3));
    check(&decode(15.0, -500.0, 1.0001, 4096, 4));
    check(&decode(15.0, 0.0, 0.9999, 4096, 5));
}

#[test]
fn inverted_spectrum() {
    struct Conj(FusionGen);
    impl rusty_air_sdr_core::Generator for Conj {
        fn mode(&self) -> rusty_air_sdr_core::ModeId {
            self.0.mode()
        }
        fn generate(&mut self, out: &mut [Complex32]) {
            self.0.generate(out);
            out.iter_mut().for_each(|v| *v = v.conj());
        }
    }
    let mut g = Conj(FusionGen::new(test_schedule(), None, 1));
    let mut rx = FusionRx::new();
    let (d, _) = run(
        &mut g,
        &mut rx,
        FS,
        SECS,
        0.0,
        noise_var(0.5, 20.0, 12_500.0, FS),
        4096,
        6,
    );
    check(&d);
}

#[test]
fn block_sizes_agree() {
    let a: Vec<String> = decode(18.0, 200.0, 1.0, 4096, 7)
        .into_iter()
        .map(|d| d.summary)
        .collect();
    assert_eq!(a.len(), 3);
    for b in [1, 37] {
        let x: Vec<String> = decode(18.0, 200.0, 1.0, b, 7)
            .into_iter()
            .map(|d| d.summary)
            .collect();
        assert_eq!(a, x, "block {b}");
    }
}

#[test]
fn bad_input() {
    let mut rx = FusionRx::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    rx.process(
        &vec![Complex32::new(f32::NAN, f32::INFINITY); 5000],
        &mut out,
    );
    let mut r = Rng::new(9);
    let junk: Vec<Complex32> = (0..200_000)
        .map(|_| Complex32::new(r.gauss(), r.gauss()))
        .collect();
    rx.process(&junk, &mut out);
    assert!(out.decodes.is_empty());
    let _ = rx.status();
}
