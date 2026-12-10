// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::signal::{NxdnGen, schedule};
use super::*;
use rusty_air_sdr_core::{Complex32, Decode, RxOutput};

pub fn run(g: &mut dyn Generator, r: &mut dyn Receiver, secs: f64, block: usize) -> Vec<Decode> {
    let total = (secs * 48_000.0) as usize;
    let mut buf = vec![Complex32::new(0.0, 0.0); block];
    let mut out = RxOutput::default();
    let mut v = Vec::new();
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        out.clear();
        r.process(&buf[..n], &mut out);
        v.append(&mut out.decodes);
        done += n;
    }
    v
}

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
        has(&|d| f(d, "type") == "site" && f(d, "location") == "0A4C2B" && f(d, "ran") == "5"),
        "{s:#?}"
    );
    assert!(
        has(&|d| f(d, "type") == "call"
            && f(d, "src") == "1001"
            && f(d, "dst") == "200"
            && f(d, "released") == "true"
            && f(d, "voice_frames").parse::<u32>().unwrap_or(0) >= 90),
        "{s:#?}"
    );
    assert!(
        has(&|d| f(d, "type") == "status" && f(d, "status") == "17" && f(d, "src") == "1002"),
        "{s:#?}"
    );
    assert!(
        has(&|d| f(d, "type") == "short_data" && f(d, "text") == "HELLO FROM NXDN96"),
        "{s:#?}"
    );
    assert!(
        has(&|d| f(d, "type") == "call" && f(d, "src") == "2001" && f(d, "baud") == "4800"),
        "{s:#?}"
    );
}

#[test]
fn clean_and_noisy() {
    for (snr, cfo, ppm) in [(30.0, 0.0, 0.0), (14.0, 600.0, 0.0), (16.0, -400.0, 80.0)] {
        let mut g = NxdnGen::new(ID, schedule(), snr, cfo, ppm);
        let mut r = rx::NxdnRx::new();
        let d = run(&mut g, &mut r, 12.0, 4096);
        check(&d);
    }
}

#[test]
fn block_sizes() {
    let s = |b: usize| {
        let mut g = NxdnGen::new(ID, schedule(), 20.0, 0.0, 0.0);
        let mut r = rx::NxdnRx::new();
        run(&mut g, &mut r, 12.0, b)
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
                Complex32::new(f32::NAN, f32::INFINITY)
            } else {
                Complex32::new(rng.gauss(), rng.gauss())
            }
        })
        .collect();
    r.process(&x, &mut out);
    assert!(out.decodes.is_empty());
    let _ = r.status();
}

#[test]
fn voice_to_codec() {
    let n = std::sync::Arc::new(std::sync::atomic::AtomicU64::new(0));
    let _g = crate::common::test_codec::install("ambe2", 12, n.clone());
    let mut g = super::generator();
    let mut r = super::rx::NxdnRx::new();
    let d = run(g.as_mut(), &mut r, 10.0, 4096);
    let counted: u64 = d
        .iter()
        .filter_map(|x| {
            x.fields
                .iter()
                .find(|f| f.0 == "voice_frames")
                .and_then(|f| f.1.parse::<u64>().ok())
        })
        .sum();
    let got = n.load(std::sync::atomic::Ordering::Relaxed);
    assert!(counted > 0 && got > 0, "counted {counted}, decoded {got}");
    assert_eq!(r.voice_frames_decoded(), got);
}
