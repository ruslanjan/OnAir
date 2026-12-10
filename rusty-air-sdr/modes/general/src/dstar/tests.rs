// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::rx::{DstarRx, FS};
use super::signal::{DstarGen, GenTx, test_schedule};
use super::*;
use crate::common::test_util::{Stretch, run};
use crate::common::{Rng, noise_var};
use rusty_air_sdr_core::{Complex32, Decode, Receiver, RxOutput};

const SECS: f64 = 9.6;

fn decode_with(
    txs: Vec<GenTx>,
    snr: f32,
    cfo: f64,
    ratio: f64,
    block: usize,
    seed: u64,
    secs: f64,
) -> Vec<Decode> {
    let mut g = DstarGen::new(txs, None, 1);
    let mut rx = DstarRx::new();
    let var = noise_var(0.5, snr, 6_250.0, FS);
    if ratio != 1.0 {
        let mut s = Stretch::new(&mut g, ratio);
        run(&mut s, &mut rx, FS, secs, cfo, var, block, seed).0
    } else {
        run(&mut g, &mut rx, FS, secs, cfo, var, block, seed).0
    }
}

fn decode(snr: f32, cfo: f64, ratio: f64, block: usize, seed: u64) -> Vec<Decode> {
    decode_with(test_schedule(), snr, cfo, ratio, block, seed, SECS)
}

fn field<'a>(d: &'a Decode, k: &str) -> Option<&'a str> {
    d.fields.iter().find(|f| f.0 == k).map(|f| f.1.as_str())
}

fn check(d: &[Decode]) {
    let s: Vec<&str> = d.iter().map(|x| x.summary.as_str()).collect();
    assert_eq!(d.len(), 2, "{s:#?}");
    assert_eq!(
        s[0],
        "N0CALL/ID51 -> CQCQCQ via LY0VNO B / LY0VNO G: RustyAirSDR D-STAR test 73"
    );
    assert_eq!(field(&d[0], "voice_frames"), Some("200"));
    assert_eq!(field(&d[0], "end"), Some("end pattern"));
    assert_eq!(field(&d[0], "altitude_m"), Some("112.0"));
    let (lat, lon) = d[0].position.expect("position");
    assert!(
        (lat - 54.6872).abs() < 1e-4 && (lon - 25.2797).abs() < 1e-4,
        "{lat} {lon}"
    );
    assert_eq!(s[1], "LY1TST -> CQCQCQ: Hello via simplex");
    assert_eq!(field(&d[1], "dprs_call"), Some("LY1TST-7"));
    assert_eq!(field(&d[1], "dprs_comment"), Some("RustyAirSDR D-PRS test"));
    assert_eq!(field(&d[1], "squelch_code"), Some("12"));
    let (lat, lon) = d[1].position.expect("position");
    assert!(
        (lat - 54.8985).abs() < 1e-3 && (lon - 23.9036).abs() < 1e-3,
        "{lat} {lon}"
    );
}

#[test]
fn clean_and_noisy() {
    check(&decode(30.0, 0.0, 1.0, 4096, 1));
    check(&decode(12.0, 0.0, 1.0, 4096, 2));
    // the header (with its FEC) and the voice frames hold further down; the uncoded slow data (text, GPS) needs about 11 dB
    let d = decode(9.0, 0.0, 1.0, 4096, 3);
    assert_eq!(d.len(), 2);
    assert!(
        d[0].summary
            .starts_with("N0CALL/ID51 -> CQCQCQ via LY0VNO B / LY0VNO G"),
        "{}",
        d[0].summary
    );
    assert!(
        d[1].summary.starts_with("LY1TST -> CQCQCQ"),
        "{}",
        d[1].summary
    );
}

#[test]
fn offsets() {
    check(&decode(15.0, 500.0, 1.0, 4096, 3));
    check(&decode(15.0, -400.0, 1.0001, 4096, 4));
    check(&decode(15.0, 0.0, 0.9999, 4096, 5));
}

#[test]
fn inverted_spectrum() {
    struct Conj(DstarGen);
    impl rusty_air_sdr_core::Generator for Conj {
        fn mode(&self) -> rusty_air_sdr_core::ModeId {
            self.0.mode()
        }
        fn generate(&mut self, out: &mut [Complex32]) {
            self.0.generate(out);
            out.iter_mut().for_each(|v| *v = v.conj());
        }
    }
    let mut g = Conj(DstarGen::new(test_schedule(), None, 1));
    let mut rx = DstarRx::new();
    let (d, _) = run(
        &mut g,
        &mut rx,
        FS,
        SECS,
        0.0,
        noise_var(0.5, 20.0, 6_250.0, FS),
        4096,
        6,
    );
    check(&d);
}

#[test]
fn header_repair_and_late_entry() {
    // a header with a damaged callsign: repaired from the callsigns heard before, and only from them
    let h = test_schedule()[0].hdr.clone();
    let mut raw = header_pack(&h);
    raw[28] ^= 0x04;
    let mut rx = DstarRx::new();
    assert!(rx.repair(&raw).is_none());
    rx.heard = vec!["N0CALL  ".into(), "LY0VNO B".into()];
    assert_eq!(rx.repair(&raw), Some(h));
    raw[29] ^= 0x10;
    raw[30] ^= 0x01;
    assert!(rx.repair(&raw).is_none(), "three characters away");
    // a call joined late: no header, the data syncs
    struct Late(DstarGen, usize);
    impl rusty_air_sdr_core::Generator for Late {
        fn mode(&self) -> rusty_air_sdr_core::ModeId {
            self.0.mode()
        }
        fn generate(&mut self, out: &mut [Complex32]) {
            self.0.generate(out);
            for v in out.iter_mut() {
                if self.1 < 48_000 / 2 {
                    *v = Complex32::default();
                }
                self.1 += 1;
            }
        }
    }
    let mut c = test_schedule()[1].clone();
    c.header_resend = false;
    let mut g = Late(DstarGen::new(vec![c], None, 1), 0);
    let mut rx = DstarRx::new();
    let (d, _) = run(
        &mut g,
        &mut rx,
        FS,
        3.5,
        0.0,
        noise_var(0.5, 30.0, 6_250.0, FS),
        4096,
        9,
    );
    assert_eq!(d.len(), 1, "{d:#?}");
    assert!(
        d[0].summary.starts_with("? (late entry"),
        "{}",
        d[0].summary
    );
    assert_eq!(field(&d[0], "text"), Some("Hello via simplex"));
}

#[test]
fn block_sizes_agree() {
    let a: Vec<String> = decode(18.0, 200.0, 1.0, 4096, 7)
        .into_iter()
        .map(|d| d.summary)
        .collect();
    assert_eq!(a.len(), 2);
    for b in [1, 37] {
        let x: Vec<String> = decode(18.0, 200.0, 1.0, b, 7)
            .into_iter()
            .map(|d| d.summary)
            .collect();
        assert_eq!(a, x, "block {b}");
    }
}

#[test]
fn bad_input() {
    let mut rx = DstarRx::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    rx.process(
        &vec![Complex32::new(f32::NAN, f32::INFINITY); 5000],
        &mut out,
    );
    let mut r = Rng::new(9);
    let junk: Vec<Complex32> = (0..200_000)
        .map(|_| Complex32::new(r.gauss(), r.gauss()))
        .collect();
    rx.process(&junk, &mut out);
    assert!(out.decodes.is_empty());
    let _ = rx.status();
    let h = Header {
        my: "N0CALL".into(),
        ..Header::default()
    };
    assert_eq!(
        header_unpack(&header_pack(&h)).map(|x| x.my),
        Some("N0CALL".into())
    );
}
