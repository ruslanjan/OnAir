// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::{Collected, abuse, feed_blocks, generate};

fn run(g: &mut ArdopGen, sec: f64, block: usize) -> Collected {
    let x = generate(g, (sec * RATE) as usize);
    let mut rx = ArdopReceiver::new();
    let mut c = Collected::default();
    feed_blocks(&mut rx, &x, block, &mut c);
    c
}

fn summaries(c: &Collected) -> Vec<String> {
    c.decodes.iter().map(|d| d.summary.clone()).collect()
}

fn check_all(c: &Collected) {
    let s = summaries(c);
    let has = |p: &str| s.iter().any(|x| x.contains(p));
    for p in [
        "IDFrame (ID) LY2ABC KO24HL",
        "ConReq500M (connect request) LY2ABC -> LY1XYZ",
        "ConAck500",
        "Ping (ping) LY1XYZ -> LY2ABC",
        "PingAck",
        "CQ CQ DE LY2ABC",
        "HELLO FROM LY2ABC",
        "ARDOP 4FSK 500 Hz monitor test, 100 baud, odd frame.",
        "quality 70",
        "DataNAK (NAK), quality 48",
        "DISC",
        "END",
        "8PSK.200.100.E",
    ] {
        assert!(has(p), "{p} missing: {s:#?}");
    }
    let id = c
        .decodes
        .iter()
        .find(|d| d.summary.starts_with("IDFrame"))
        .unwrap();
    assert!(
        id.fields
            .iter()
            .any(|(k, v)| k == "locator" && v == "KO24HL")
    );
}

#[test]
fn test_frames_decode() {
    // a tone 6 dB over the noise in 2.5 kHz
    let mut g = ArdopGen::new(&test_frames(), 6.0, 0.0, 0.0, 3);
    let sec = g.seconds();
    let c = run(&mut g, sec, 4096);
    check_all(&c);
    assert!(c.all_text().contains("HELLO FROM LY2ABC"));
}

#[test]
fn offset_and_clock() {
    // 31 Hz tuning error and a 150 ppm clock error, 10 dB
    let mut g = ArdopGen::new(&test_frames(), 10.0, 31.0, 150.0, 5);
    let sec = g.seconds();
    let c = run(&mut g, sec, 4096);
    check_all(&c);
    let off: f64 = c.decodes[0]
        .fields
        .iter()
        .find(|(k, _)| k == "offset_hz")
        .unwrap()
        .1
        .parse()
        .unwrap();
    assert!((off - 31.0).abs() < 3.0, "{off}");
}

#[test]
fn block_sizes() {
    let frames = &test_frames()[..6];
    let mut g = ArdopGen::new(frames, 12.0, 0.0, 0.0, 9);
    let sec = g.seconds();
    let x = generate(&mut g, (sec * RATE) as usize);
    let mut r = Vec::new();
    for b in [1usize, 37, 4096] {
        let mut rx = ArdopReceiver::new();
        let mut c = Collected::default();
        feed_blocks(&mut rx, &x, b, &mut c);
        r.push(summaries(&c));
    }
    assert_eq!(r[0].len(), 6, "{:#?}", r[0]);
    assert_eq!(r[0], r[1]);
    assert_eq!(r[0], r[2]);
}

#[test]
fn noise_and_bad_input() {
    let mut rx = ArdopReceiver::new();
    abuse(&mut rx, RATE);
    let mut g = ArdopGen::new(&[], -100.0, 0.0, 0.0, 4);
    let c = run(&mut g, 30.0, 4096);
    assert!(c.decodes.is_empty(), "{:?}", summaries(&c));
}
