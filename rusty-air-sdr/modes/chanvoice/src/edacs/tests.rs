// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::signal::{EdacsGen, demo_scene};
use super::*;
use rusty_air_sdr_core::{Complex32, Decode, RxOutput};

fn run(g: &mut dyn Generator, r: &mut dyn Receiver, secs: f64, block: usize) -> Vec<Decode> {
    let total = (secs * signal::RATE) as usize;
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
        has(&|d| f(d, "type") == "site" && f(d, "site") == "5"),
        "{s:#?}"
    );
    assert!(
        has(&|d| f(d, "type") == "call"
            && f(d, "gid") == "777"
            && f(d, "lid") == "4321"
            && f(d, "lcn") == "3"
            && f(d, "ended_by") == "call end message"),
        "{s:#?}"
    );
    assert!(
        has(&|d| f(d, "type") == "call"
            && f(d, "group") == "false"
            && f(d, "gid") == "1234"
            && f(d, "lcn") == "4"),
        "{s:#?}"
    );
    assert!(
        has(&|d| f(d, "type") == "call" && f(d, "gid") == "100" && f(d, "emergency") == "true"),
        "{s:#?}"
    );
}

#[test]
fn control_channel() {
    for (snr, cfo, ppm) in [(30.0, 0.0, 0.0), (14.0, 1200.0, 0.0), (16.0, -800.0, 100.0)] {
        let mut g = EdacsGen::new(ID, &demo_scene(), snr, cfo, ppm);
        let mut r = rx::EdacsRx::new();
        check(&run(&mut g, &mut r, 7.0, 4096));
    }
}

#[test]
fn extended_layout() {
    let mut sc = demo_scene();
    sc.layout.extended = true;
    let mut g = EdacsGen::new(ID, &sc, 25.0, 0.0, 0.0);
    let mut r = rx::EdacsRx::new();
    r.set_param("layout", "extended").unwrap();
    let d = run(&mut g, &mut r, 7.0, 4096);
    assert!(
        d.iter()
            .any(|d| f(d, "type") == "site" && f(d, "area") == "82"),
        "{d:#?}"
    );
    assert!(
        d.iter()
            .any(|d| f(d, "type") == "call" && f(d, "gid") == "777")
    );
}

#[test]
fn block_sizes() {
    let s = |b: usize| {
        let mut g = EdacsGen::new(ID, &demo_scene(), 20.0, 0.0, 0.0);
        let mut r = rx::EdacsRx::new();
        run(&mut g, &mut r, 7.0, b)
            .into_iter()
            .map(|d| d.summary)
            .collect::<Vec<_>>()
    };
    let a = s(4096);
    assert!(a.len() >= 4);
    assert_eq!(a, s(1));
    assert_eq!(a, s(37));
}

#[test]
fn junk() {
    let mut r = receiver();
    let mut out = RxOutput::default();
    r.process(&[], &mut out);
    let mut rng = crate::common::Rng::new(3);
    let x: Vec<Complex32> = (0..300_000)
        .map(|i| {
            if i % 999 == 0 {
                Complex32::new(f32::NAN, 1.0)
            } else {
                Complex32::new(rng.gauss(), rng.gauss())
            }
        })
        .collect();
    r.process(&x, &mut out);
    assert!(out.decodes.is_empty(), "{:?}", out.decodes);
}
