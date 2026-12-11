// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::signal::{DpmrGen, schedule};
use super::*;
use crate::nxdn::tests::run;
use rusty_air_sdr_core::{Complex32, Decode, RxOutput};

fn f<'a>(d: &'a Decode, k: &str) -> &'a str {
    d.fields
        .iter()
        .find(|x| x.0 == k)
        .map(|x| x.1.as_str())
        .unwrap_or("")
}

fn check(d: &[Decode]) {
    let s: Vec<&str> = d.iter().map(|d| d.summary.as_str()).collect();
    let has = |p: &dyn Fn(&Decode) -> bool| d.iter().any(p);
    assert!(
        has(&|d| f(d, "type") == "call"
            && f(d, "src") == "1001"
            && f(d, "dst") == "200"
            && f(d, "cc") == "7"
            && f(d, "end_seen") == "true"
            && f(d, "voice_frames").parse::<u32>().unwrap_or(0) >= 80),
        "{s:#?}"
    );
    assert!(
        has(&|d| f(d, "type") == "status" && f(d, "status") == "17"),
        "{s:#?}"
    );
    assert!(
        has(&|d| f(d, "type") == "message" && f(d, "text") == "HELLO FROM DPMR PMR446 CHANNEL"),
        "{s:#?}"
    );
    assert!(
        has(&|d| f(d, "type") == "packet"
            && f(d, "text") == "PACKET DATA"
            && f(d, "dst") == "16777215"),
        "{s:#?}"
    );
    assert!(
        has(&|d| f(d, "type") == "call"
            && f(d, "src") == "2001"
            && f(d, "emergency") == "true"
            && f(d, "cc") == "12"),
        "{s:#?}"
    );
}

#[test]
fn clean_and_noisy() {
    for (snr, cfo, ppm) in [(30.0, 0.0, 0.0), (14.0, 500.0, 0.0), (16.0, -300.0, 80.0)] {
        let mut g = DpmrGen::new(ID, schedule(), snr, cfo, ppm);
        let mut r = rx::DpmrRx::new();
        let d = run(&mut g, &mut r, 15.0, 4096);
        check(&d);
        if snr > 20.0 {
            // the repeated header frame of a voice call does not end the call
            let s: Vec<&str> = d.iter().map(|d| d.summary.as_str()).collect();
            assert!(s.iter().all(|s| !s.contains("signal lost")), "{s:#?}");
        }
    }
}

#[test]
fn block_sizes() {
    let s = |b: usize| {
        let mut g = DpmrGen::new(ID, schedule(), 20.0, 0.0, 0.0);
        let mut r = rx::DpmrRx::new();
        run(&mut g, &mut r, 15.0, b)
            .into_iter()
            .map(|d| d.summary)
            .collect::<Vec<_>>()
    };
    let a = s(4096);
    assert!(a.len() >= 5);
    assert_eq!(a, s(1));
    assert_eq!(a, s(37));
}

#[test]
fn junk() {
    let mut r = receiver();
    let mut out = RxOutput::default();
    r.process(&[], &mut out);
    let mut rng = crate::common::Rng::new(3);
    let x: Vec<Complex32> = (0..200_000)
        .map(|i| {
            if i % 1000 == 0 {
                Complex32::new(f32::NAN, 1.0)
            } else {
                Complex32::new(rng.gauss(), rng.gauss())
            }
        })
        .collect();
    r.process(&x, &mut out);
    assert!(out.decodes.is_empty(), "{:?}", out.decodes);
}
