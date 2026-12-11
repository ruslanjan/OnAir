// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::testutil::{abuse, run};

#[test]
fn golay_corrects_three() {
    for d in [0u32, 1, 0x5A5, 0xFFF, 0x123] {
        let c = golay_encode(d);
        assert_eq!(golay_decode(c), (d, Some(0)));
        assert_eq!(golay_decode(c ^ 0x800001 ^ 0x40), (d, Some(3)));
    }
}

#[test]
fn word_round_trip() {
    let w = make_word(TO, b'L', b'Y', b'2');
    let mut b = word_bits(w);
    b[5] ^= 1;
    b[60] ^= 1;
    let d = decode_bits(&b);
    assert!(d.ok);
    assert_eq!((d.typ, d.text().as_str(), d.vote_errs), (TO, "LY2", 2));
}

fn calls(snr: f64, cfo: f64, ppm: f64, block: usize) -> Vec<String> {
    let opt = LoopOpt {
        rate: RATE,
        snr_db: Some(snr),
        cfo_hz: cfo,
        ppm,
        amp: 0.3,
        gap_sec: 3.0,
        seed: 11,
    };
    let mut g = AleGen::new(&opt);
    let mut rx = AleReceiver::new();
    let r = run(&mut g, &mut rx, (60.0 * RATE) as usize, block);
    r.decodes.iter().map(|d| d.summary.clone()).collect()
}

const WANT: [&str; 11] = [
    "Sounding LY2ABC",
    "Individual LY2ABC -> OH2XYZ",
    "Response OH2XYZ -> LY2ABC",
    "Ack LY2ABC -> OH2XYZ",
    "Individual K1ABC -> HFN",
    "Net response W2XYZ -> K1ABC",
    "Net response VE3ABC -> K1ABC",
    "Net K1ABC -> HFN",
    "Individual G4XYZ -> LY2ABC  AMD: QSY 14109 USB PSE",
    "Group EA1ABC -> F5XYZ, I2ABC",
    "Sounding DL5ABCDEF",
];

fn check(got: &[String]) {
    for w in WANT {
        assert!(got.iter().any(|g| g == w), "missing {w:?} in {got:#?}");
    }
}

#[test]
fn decodes_test_calls() {
    let got = calls(10.0, 0.0, 0.0, 4096);
    check(&got);
}

#[test]
fn low_snr_and_offsets() {
    for (snr, cfo, ppm) in [(0.0, 0.0, 0.0), (6.0, 150.0, 80.0), (6.0, -250.0, -80.0)] {
        check(&calls(snr, cfo, ppm, 4096));
    }
}

#[test]
fn block_sizes() {
    let a = calls(8.0, 30.0, 0.0, 4096);
    assert!(a.len() >= 10);
    assert_eq!(a, calls(8.0, 30.0, 0.0, 37));
    assert_eq!(a, calls(8.0, 30.0, 0.0, 1));
}

#[test]
fn bad_input() {
    abuse(&mut AleReceiver::new(), RATE);
}
