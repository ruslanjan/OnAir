// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::proto::*;
use super::signal::{LtrGen, RATE, sent_words};
use super::*;
use crate::testutil::{field_of, run};
use rusty_air_sdr_core::{Complex32, Decode, RxOutput};
use std::collections::BTreeSet;

#[test]
fn word_round_trip_and_check() {
    for w in sent_words() {
        let r = Word::parse(w.encode()).unwrap();
        assert_eq!(r, w);
        assert!(r.plausible() && r.check_ok(false));
        for bit in 0..7 {
            let mut x = w;
            x.chk ^= 1 << bit;
            assert!(!x.check_ok(false));
        }
        let mut x = w;
        x.id ^= 0x10;
        assert!(!x.check_ok(false));
        let mut x = w;
        x.chk ^= 127;
        assert!(!x.check_ok(false) && x.check_ok(true));
    }
    assert!(Word::parse(sent_words()[0].encode() ^ (1 << 35)).is_none());
    assert_eq!(kind_of(255), "idle");
    assert_eq!(kind_of(254), "callsign ID");
    assert_eq!(kind_of(17), "");
    assert_eq!(sent_words()[0].talkgroup(), "0-03-017");
}

fn check(d: &[Decode]) {
    let want: BTreeSet<String> = sent_words().iter().map(|w| w.talkgroup()).collect();
    let got: BTreeSet<String> = d
        .iter()
        .map(|d| field_of(d, "talkgroup").to_string())
        .collect();
    let s: Vec<&str> = d.iter().map(|d| d.summary.as_str()).collect();
    assert_eq!(got, want, "{s:#?}");
}

#[test]
fn generator_through_receiver() {
    // one pass of the stream is 6 x 52 bits + 40 = 1.17 s; 2 passes loop
    for (snr, cfo, ppm, inv) in [
        (30.0, 0.0, 0.0, false),
        (6.0, 700.0, 0.0, true),
        (10.0, -900.0, 200.0, false),
        (12.0, 400.0, -200.0, true),
    ] {
        let mut g = LtrGen::new(ID, snr, cfo, ppm, inv);
        let mut r = rx::LtrRx::new();
        let d = run(&mut g, &mut r, RATE, 6.0, 4096);
        check(&d);
        assert!(r.status().locked);
    }
}

#[test]
fn block_sizes_agree() {
    let mut res = Vec::new();
    for b in [1, 37, 4096] {
        let mut g = LtrGen::new(ID, 14.0, 300.0, 0.0, false);
        let mut r = rx::LtrRx::new();
        res.push(
            run(&mut g, &mut r, RATE, 4.0, b)
                .into_iter()
                .map(|d| d.summary)
                .collect::<Vec<_>>(),
        );
    }
    assert!(!res[0].is_empty());
    assert_eq!(res[0], res[1]);
    assert_eq!(res[0], res[2]);
}

#[test]
fn junk_does_not_panic() {
    let mut r = rx::LtrRx::new();
    let mut out = RxOutput::default();
    r.process(&[], &mut out);
    let mut rng = crate::common::Rng::new(5);
    let v: Vec<Complex32> = (0..24_000 * 20)
        .map(|_| Complex32::new(rng.gauss(), rng.gauss()))
        .collect();
    r.process(&v, &mut out);
    assert!(out.decodes.is_empty(), "{:?}", out.decodes);
    r.process(&[Complex32::new(f32::NAN, f32::INFINITY); 500], &mut out);
    r.process(&[Complex32::new(1e30, -1e30); 500], &mut out);
    r.process(&[Complex32::new(0.0, 0.0); 5000], &mut out);
    let _ = r.status();
}
