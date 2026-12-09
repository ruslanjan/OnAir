// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::proto::{Protocol, air_bits, demo_frame, parse_frame, syndrome};
use super::rx::RailwayReceiver;
use super::testsig::RailwayGen;
use crate::util::testing::{Run, feed, field, garbage, generate};

fn run(
    p: Protocol,
    snr: f64,
    cfo: f64,
    ppm: f64,
    inverted: bool,
    secs: f64,
    blocks: &[usize],
) -> Run {
    let mut g = RailwayGen::new(p, snr, cfo, ppm, inverted, 7);
    let x = generate(&mut g, (48_000.0 * secs) as usize);
    let mut rx = RailwayReceiver::new(p);
    feed(&mut rx, &x, blocks)
}

#[test]
fn demo_frames_parse() {
    let k = parse_frame(&demo_frame(Protocol::Klw)).unwrap();
    assert!(!k.tdcs);
    assert_eq!(k.action, "Pressure response");
    assert_eq!(k.locomotive, "HXD3C-0375");
    assert_eq!(k.tail_id, "123456");
    assert_eq!(k.pressure_kpa, Some(486));
    let t = parse_frame(&demo_frame(Protocol::Tdcs)).unwrap();
    assert!(t.tdcs);
    assert_eq!(t.train, "T112");
    assert_eq!(t.speed_kmh, 124);
    assert_eq!(t.car_count, 18);
    assert_eq!(t.kilometer, Some(1161.011));
    let mut bad = demo_frame(Protocol::Tdcs);
    bad[20] ^= 1;
    assert!(parse_frame(&bad).is_none());
    // every word of the air bits is a BCH code word
    let bits = air_bits(&demo_frame(Protocol::Klw), false);
    for w in bits[192..].chunks(26) {
        let v = w.iter().fold(0u32, |a, &b| a << 1 | u32::from(b));
        assert_eq!(syndrome(v), 0);
    }
}

#[test]
fn klw_decodes() {
    let r = run(Protocol::Klw, 15.0, 0.0, 0.0, false, 3.0, &[4096]);
    assert!(r.decodes.len() >= 3, "{:?}", r.summaries());
    let d = &r.decodes[0];
    assert_eq!(field(d, "locomotive"), Some("HXD3C-0375"));
    assert_eq!(field(d, "pressure_kpa"), Some("486"));
    assert!(r.table("klw_messages").is_some());
}

#[test]
fn tdcs_decodes_with_offsets() {
    for (cfo, ppm, inv) in [
        (0.0, 0.0, false),
        (3000.0, 0.0, false),
        (-6000.0, 300.0, true),
        (1500.0, -300.0, false),
    ] {
        let r = run(Protocol::Tdcs, 15.0, cfo, ppm, inv, 3.5, &[4096]);
        assert!(
            r.decodes.len() >= 3,
            "cfo {cfo} ppm {ppm}: {:?}",
            r.summaries()
        );
        assert_eq!(field(&r.decodes[0], "train"), Some("T112"));
        assert_eq!(field(&r.decodes[0], "station"), Some("130"));
    }
}

#[test]
fn low_snr() {
    // 5 dB in 25 kHz: every burst (one every 0.72 s for KLW, 0.96 s for TDCS)
    let r = run(Protocol::Klw, 5.0, 1000.0, 0.0, false, 7.3, &[4096]);
    assert!(r.decodes.len() >= 9, "{}", r.decodes.len());
    let r = run(Protocol::Tdcs, 5.0, 1000.0, 0.0, false, 9.0, &[4096]);
    assert!(r.decodes.len() >= 8, "{}", r.decodes.len());
}

#[test]
fn other_protocol_is_not_shown() {
    let mut g = RailwayGen::new(Protocol::Tdcs, 30.0, 0.0, 0.0, false, 1);
    let x = generate(&mut g, 96_000);
    let mut rx = RailwayReceiver::new(Protocol::Klw);
    assert!(feed(&mut rx, &x, &[4096]).decodes.is_empty());
}

#[test]
fn block_sizes_agree() {
    let a = run(Protocol::Klw, 15.0, 500.0, 0.0, false, 2.0, &[1]).summaries();
    let b = run(Protocol::Klw, 15.0, 500.0, 0.0, false, 2.0, &[37]).summaries();
    let c = run(Protocol::Klw, 15.0, 500.0, 0.0, false, 2.0, &[4096]).summaries();
    assert!(!a.is_empty());
    assert_eq!(a, b);
    assert_eq!(a, c);
}

#[test]
fn garbage_does_not_panic() {
    garbage(&mut RailwayReceiver::new(Protocol::Klw), 20_000);
    garbage(&mut RailwayReceiver::new(Protocol::Tdcs), 20_000);
}

/// Decodes per SNR (cargo test --release -- --ignored --nocapture snr_sweep).
#[test]
#[ignore]
fn snr_sweep() {
    for p in [Protocol::Klw, Protocol::Tdcs] {
        for snr in [2.0, 4.0, 5.0, 6.0, 7.0, 8.0, 10.0] {
            let r = run(p, snr, 1000.0, 0.0, false, 10.0, &[4096]);
            println!("{p:?} {snr} dB: {} decodes", r.decodes.len());
        }
    }
}
