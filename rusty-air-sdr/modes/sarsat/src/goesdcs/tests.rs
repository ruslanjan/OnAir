// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Generator -> noise -> receiver tests of the GOES DCS mode.

use super::rx::DcsReceiver;
use super::tx::{DcsGen, GenOptions, test_platforms};
use super::{DEFAULT_HZ, RATE};
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Decode, Generator, ModeId, Receiver, RxOutput};

const ID: ModeId = ModeId("goes_dcs");

pub(super) fn signal(o: &GenOptions, sec: f64) -> Vec<Complex32> {
    let mut g = DcsGen::new(ID, RATE, o);
    let mut x = vec![Complex32::default(); (sec * RATE) as usize];
    for c in x.chunks_mut(8192) {
        g.generate(c);
    }
    x
}

fn run(x: &[Complex32], block: usize) -> Vec<Decode> {
    let mut rx = DcsReceiver::new(ID, RATE, "GOES DCS");
    rx.set_tuning(DEFAULT_HZ, 0.0);
    let mut out = RxOutput::default();
    let mut all = Vec::new();
    for c in x.chunks(block.max(1)) {
        out.clear();
        rx.process(c, &mut out);
        all.append(&mut out.decodes);
    }
    all
}

fn field<'a>(d: &'a Decode, k: &str) -> &'a str {
    d.fields
        .iter()
        .find(|f| f.0 == k)
        .map_or("", |f| f.1.as_str())
}

fn check_all(d: &[Decode], what: &str) {
    let mut a: Vec<&str> = d.iter().map(|d| field(d, "address")).collect();
    a.sort();
    let mut w: Vec<String> = test_platforms(false)
        .iter()
        .map(|t| super::proto::address_hex(super::proto::address_word(t.address21)))
        .collect();
    w.sort();
    assert_eq!(
        a,
        w,
        "{what}: {:#?}",
        d.iter().map(|d| &d.summary).collect::<Vec<_>>()
    );
    let ascii = d.iter().find(|d| field(d, "bps") == "300").unwrap();
    assert_eq!(
        field(ascii, "text"),
        "RAIN 0.4 TEMP 21.7 WIND 3.2 BATT 13.1"
    );
    assert_eq!(field(ascii, "flags"), "21");
    assert_eq!(field(ascii, "channel"), "100");
    let pb = d.iter().find(|d| field(d, "bps") == "1200").unwrap();
    assert_eq!(field(pb, "format"), "pseudo-binary", "{:?}", pb);
    assert!(
        field(pb, "fields").starts_with("1: 337"),
        "{}",
        field(pb, "fields")
    );
    let w = d.iter().find(|d| field(d, "bps") == "100").unwrap();
    assert_eq!(field(w, "fields"), "WL 12.34; TW 18.5; BV 12.6");
    assert_eq!(field(w, "channel"), "60");
}

#[test]
fn three_platforms_blocks() {
    let o = GenOptions {
        snr_db: 25.0,
        ..GenOptions::default()
    };
    let x = signal(&o, 8.5);
    for block in [4096, 37, 1] {
        let d = run(&x, block);
        check_all(&d, &format!("block {block}"));
    }
}

#[test]
fn noise_offset_and_clock_error() {
    // 23 dB carrier over the noise in 100 Hz, 150 Hz transmitter offset, 200 ppm bit clock error, NRZ at 300 and 1200 bit/s.
    let mut tx = test_platforms(true);
    for t in &mut tx {
        t.extra_hz = 150.0;
        t.ppm = 200.0;
    }
    let o = GenOptions {
        snr_db: 23.0,
        tx,
        seed: 3,
        ..GenOptions::default()
    };
    let d = run(&signal(&o, 8.5), 4096);
    check_all(&d, "noisy");
    assert!(d.iter().any(|d| field(d, "coding") == "NRZ"));
}

#[test]
fn junk_does_not_decode_or_panic() {
    let mut r = Rng::new(5);
    let mut x: Vec<Complex32> = (0..(3.0 * RATE) as usize)
        .map(|_| Complex32::new(r.gauss() as f32 * 0.1, r.gauss() as f32 * 0.1))
        .collect();
    for i in (0..x.len()).step_by(7919) {
        x[i] = Complex32::new(f32::NAN, f32::NEG_INFINITY);
    }
    for v in &mut x[600_000..700_000] {
        *v = Complex32::new(1e30, 1e30);
    }
    assert!(run(&x, 4096).is_empty());
    assert!(run(&[], 1).is_empty());
    // carriers without data
    let o = GenOptions {
        tx: Vec::new(),
        carrier_channels: vec![20, 21, 180],
        ..GenOptions::default()
    };
    assert!(run(&signal(&o, 4.0), 4096).is_empty());
}

#[test]
#[ignore]
fn dcs_sweep() {
    for snr in [14.0, 17.0, 20.0, 23.0, 26.0, 29.0, 32.0] {
        let mut n = [0; 3];
        for seed in 1..=3 {
            let o = GenOptions {
                snr_db: snr,
                seed,
                ..GenOptions::default()
            };
            for d in run(&signal(&o, 8.5), 4096) {
                if field(&d, "parity_errors") == "0" {
                    n[match field(&d, "bps") {
                        "100" => 0,
                        "300" => 1,
                        _ => 2,
                    }] += 1;
                }
            }
        }
        println!("snr {snr}: 100/300/1200 bit/s clean reports of 3: {n:?}");
    }
}
