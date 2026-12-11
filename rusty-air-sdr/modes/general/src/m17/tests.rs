// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::rx::{FS, M17Rx};
use super::signal::{M17Gen, test_schedule};
use crate::common::test_util::{Stretch, run};
use crate::common::{Rng, noise_var};
use rusty_air_sdr_core::{Complex32, Decode, Receiver, RxOutput};

const SECS: f64 = 11.5;

fn decode(snr: f32, cfo: f64, ratio: f64, block: usize, seed: u64) -> (Vec<Decode>, usize) {
    let mut g = M17Gen::new(test_schedule(), None, 1);
    let mut rx = M17Rx::new();
    let var = noise_var(0.5, snr, 9_000.0, FS);
    if ratio != 1.0 {
        let mut s = Stretch::new(&mut g, ratio);
        run(&mut s, &mut rx, FS, SECS, cfo, var, block, seed)
    } else {
        run(&mut g, &mut rx, FS, SECS, cfo, var, block, seed)
    }
}

fn check(d: &[Decode]) {
    let s: Vec<&str> = d.iter().map(|x| x.summary.as_str()).collect();
    assert_eq!(d.len(), 4, "{s:#?}");
    assert!(
        s[0].starts_with("N0CALL -> @ALL, voice 3200, CAN 0: RustyAirSDR M17 test signal, 73"),
        "{}",
        s[0]
    );
    assert_eq!(
        s[1],
        "N0CALL -> TEST1, SMS: Hello from the RustyAirSDR M17 test signal"
    );
    assert!(
        s[2].starts_with("N0CALL/P -> ECHO, voice + data 1600, CAN 3"),
        "{}",
        s[2]
    );
    let (lat, lon) = d[2].position.expect("position");
    assert!(
        (lat - 48.2085).abs() < 1e-3 && (lon - 16.3725).abs() < 1e-2,
        "{lat} {lon}"
    );
    assert!(s[3].contains("CAN 5, encrypted (AES-256)"), "{}", s[3]);
}

#[test]
fn clean_and_noisy() {
    let (d, audio) = decode(30.0, 0.0, 1.0, 4096, 1);
    check(&d);
    // 3.0 s + 2.4 s of speech at 48 kHz
    assert!(audio > 48_000 * 5, "{audio}");
    let (d, _) = decode(8.0, 0.0, 1.0, 4096, 2);
    check(&d);
}

#[test]
fn offsets() {
    let (d, _) = decode(15.0, 600.0, 1.0, 4096, 3);
    check(&d);
    let (d, _) = decode(15.0, -300.0, 1.0001, 4096, 4);
    check(&d);
    let (d, _) = decode(15.0, 0.0, 0.9999, 4096, 5);
    check(&d);
}

#[test]
fn inverted_spectrum() {
    struct Conj(M17Gen);
    impl rusty_air_sdr_core::Generator for Conj {
        fn mode(&self) -> rusty_air_sdr_core::ModeId {
            self.0.mode()
        }
        fn generate(&mut self, out: &mut [Complex32]) {
            self.0.generate(out);
            out.iter_mut().for_each(|v| *v = v.conj());
        }
    }
    let mut g = Conj(M17Gen::new(test_schedule(), None, 1));
    let mut rx = M17Rx::new();
    let (d, _) = run(
        &mut g,
        &mut rx,
        FS,
        SECS,
        0.0,
        noise_var(0.5, 20.0, 9_000.0, FS),
        4096,
        6,
    );
    check(&d);
}

#[test]
fn block_sizes_agree() {
    let a: Vec<String> = decode(18.0, 200.0, 1.0, 4096, 7)
        .0
        .into_iter()
        .map(|d| d.summary)
        .collect();
    for b in [1, 37] {
        let x: Vec<String> = decode(18.0, 200.0, 1.0, b, 7)
            .0
            .into_iter()
            .map(|d| d.summary)
            .collect();
        assert_eq!(a, x, "block {b}");
    }
}

#[test]
fn bad_input() {
    let mut rx = M17Rx::new();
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
    assert!(rx.set_param("can", "3").is_ok() && rx.set_param("can", "16").is_err());
    // Codec 2 on random frames does not panic
    let mut c = codec2::Codec2::new(codec2::Codec2Mode::MODE_3200);
    let mut pcm = vec![0i16; c.samples_per_frame()];
    for _ in 0..500 {
        let b: Vec<u8> = (0..8).map(|_| r.byte()).collect();
        c.decode(&mut pcm, &b);
    }
}
