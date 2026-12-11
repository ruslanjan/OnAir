// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::signal::{SmartnetGen, demo_scene};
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
        has(&|d| f(d, "type") == "system"
            && f(d, "system") == "4A2C"
            && f(d, "control_chan") == "0x014"),
        "{s:#?}"
    );
    assert!(
        has(&|d| f(d, "type") == "site" && f(d, "site") == "3"),
        "{s:#?}"
    );
    assert!(
        has(&|d| f(d, "type") == "system_status" && f(d, "type_ii") == "true"),
        "{s:#?}"
    );
    assert!(
        has(&|d| f(d, "type") == "call"
            && f(d, "tg") == "4656"
            && f(d, "src") == "12345"
            && f(d, "chan") == "0x010"
            && f(d, "freq_hz") == "851412500"
            && f(d, "digital") == "false"),
        "{s:#?}"
    );
    assert!(
        has(&|d| f(d, "type") == "call"
            && f(d, "tg") == "9024"
            && f(d, "digital") == "true"
            && f(d, "encrypted") == "true"),
        "{s:#?}"
    );
    assert!(
        has(&|d| f(d, "type") == "call" && f(d, "tg") == "1104" && f(d, "emergency") == "true"),
        "{s:#?}"
    );
    // one decode per call
    assert_eq!(
        d.iter().filter(|d| f(d, "type") == "call").count(),
        3,
        "{s:#?}"
    );
}

#[test]
fn control_channel() {
    for (snr, cfo, ppm) in [(30.0, 0.0, 0.0), (12.0, 1000.0, 0.0), (14.0, -700.0, 100.0)] {
        let mut g = SmartnetGen::new(ID, &demo_scene(), snr, cfo, ppm);
        let mut r = rx::SmartnetRx::new();
        check(&run(&mut g, &mut r, 8.5, 4096));
    }
}

#[test]
fn block_sizes_agree() {
    let mut res = Vec::new();
    for b in [1, 37, 4096] {
        let mut g = SmartnetGen::new(ID, &demo_scene(), 16.0, 300.0, 0.0);
        let mut r = rx::SmartnetRx::new();
        let d: Vec<String> = run(&mut g, &mut r, 8.5, b)
            .into_iter()
            .map(|d| d.summary)
            .collect();
        res.push(d);
    }
    assert!(!res[0].is_empty());
    assert_eq!(res[0], res[1]);
    assert_eq!(res[0], res[2]);
}

#[test]
fn junk_does_not_panic() {
    let mut r = rx::SmartnetRx::new();
    let mut out = RxOutput::default();
    r.process(&[], &mut out);
    let mut rng = crate::common::Rng::new(3);
    let v: Vec<Complex32> = (0..100_000)
        .map(|_| Complex32::new(rng.gauss(), rng.gauss()))
        .collect();
    r.process(&v, &mut out);
    r.process(&[Complex32::new(f32::NAN, f32::INFINITY); 500], &mut out);
    r.process(&[Complex32::new(0.0, 0.0); 5000], &mut out);
    assert!(r.set_param("band", "900").is_ok());
    assert!(r.set_param("band", "x").is_err());
    let _ = r.status();
}
