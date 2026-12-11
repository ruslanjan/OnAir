// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! JS8 tests: the test stations through the receiver, weak signals, offsets, block sizes, bad input.

use super::Js8Receiver;
use super::signal::{Js8Gen, Kind, Station, test_stations};
use crate::common::{Collected, RATE, abuse, feed_blocks, generate};
use rusty_air_sdr_core::RxOutput;

fn run(st: Vec<Station>, sec: f64, block: usize, seed: u64) -> (Collected, Js8Receiver) {
    let mut g = Js8Gen::new(RATE, st, 0.02, seed);
    let x = generate(&mut g, (sec * RATE) as usize);
    let mut rx = Js8Receiver::new();
    let mut c = Collected::default();
    feed_blocks(&mut rx, &x, block, &mut c);
    let mut out = RxOutput::default();
    rx.flush(&mut out);
    c.decodes.append(&mut out.decodes);
    (c, rx)
}

fn summaries(c: &Collected) -> Vec<String> {
    c.decodes.iter().map(|d| d.summary.clone()).collect()
}

#[test]
fn test_stations_decode() {
    let (c, _) = run(test_stations(), 62.0, 4096, 1);
    let s = summaries(&c);
    let want = [
        "LY2ABC: @HB HEARTBEAT KO24",
        "DL1XYZ: @ALLCALL CQ CQ CQ JO62",
        "OK1XX: LY2ABC SNR -12",
        "G4ABC: DL1XYZ HELLO FROM LONDON. HOW COPY?",
        "EA3XYZ: OK1XX>SP5AB PLEASE RELAY. TNX",
        "YL2XYZ: @HB HEARTBEAT KO26",
        "ES1ABC: @ALLCALL CQ KO29",
    ];
    for w in want {
        assert!(s.iter().any(|x| x == w), "{w} missing: {s:#?}");
    }
    let hb = c
        .decodes
        .iter()
        .find(|d| d.summary.starts_with("LY2ABC"))
        .unwrap();
    let (la, lo) = hb.position.unwrap();
    assert!(
        (la - 54.5).abs() < 1.0 && (lo - 25.0).abs() < 1.5,
        "{la} {lo}"
    );
    let relay = c
        .decodes
        .iter()
        .find(|d| d.summary.starts_with("EA3XYZ"))
        .unwrap();
    assert!(
        relay
            .fields
            .iter()
            .any(|(k, v)| k == "relay_to" && v == "SP5AB")
    );
}

#[test]
fn weak_and_offset() {
    // -18 dB in 2500 Hz (normal), a tone-0 frequency between bins, 1.3 s late and drifting
    let st = vec![Station {
        kind: Kind::Directed(25, 5),
        call: "K1ABC".into(),
        to: "LY2ABC".into(),
        hz: 1234.4,
        snr_db: -18.0,
        dt: 1.3,
        drift_hz_per_min: 0.5,
        every_slots: 0,
        ..Station::default()
    }];
    let (c, _) = run(st, 20.0, 4096, 2);
    assert!(
        summaries(&c).iter().any(|s| s == "K1ABC: LY2ABC SNR +05"),
        "{:?}",
        summaries(&c)
    );
}

#[test]
fn block_sizes() {
    let st = vec![Station {
        kind: Kind::Heartbeat,
        submode: 2,
        snr_db: -5.0,
        every_slots: 0,
        ..Station::default()
    }];
    for b in [1usize, 37, 4096] {
        let (c, _) = run(st.clone(), 8.0, b, 3);
        assert_eq!(
            summaries(&c),
            vec!["LY2ABC: @HB HEARTBEAT KO24".to_string()],
            "block {b}"
        );
    }
}

#[test]
fn noise_and_bad_input() {
    let (c, mut rx) = run(Vec::new(), 30.0, 4096, 4);
    assert!(c.decodes.is_empty());
    abuse(&mut rx, RATE);
}
