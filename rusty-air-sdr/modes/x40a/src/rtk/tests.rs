// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::testutil::*;

#[test]
fn crc_check_value() {
    assert_eq!(crc24q(b"123456789"), 0xCDE703);
    let f = msg1005(1);
    assert_eq!(crc24q(&f), 0);
    assert_eq!(f.len(), 25);
}

fn check(what: &str, o: &rusty_air_sdr_core::RxOutput) {
    assert_eq!(fact_num(o, "frames"), 12.0, "{what}: {}", status_text(o));
    assert_eq!(o.decodes.len(), 12, "{what}");
    for ty in ["1005", "1074", "1008", "1124"] {
        assert_eq!(fact_num(o, &format!("type {ty}")), 3.0, "{what} {ty}");
    }
    assert_eq!(fact_num(o, "reference station ID"), 1234.0, "{what}");
    let e = ecef(BASE.0, BASE.1, BASE.2);
    let v: Vec<f64> = fact(o, "ECEF")
        .split_whitespace()
        .filter_map(|s| s.parse().ok())
        .collect();
    assert_eq!(v.len(), 3, "{what}");
    let dist = ((v[0] - e[0]).powi(2) + (v[1] - e[1]).powi(2) + (v[2] - e[2]).powi(2)).sqrt();
    assert!(dist < 1.0, "{what}: {dist}");
    let p: Vec<f64> = fact(o, "position")
        .split_whitespace()
        .filter_map(|s| s.parse().ok())
        .collect();
    assert!(
        (p[0] - BASE.0).abs() < 2e-5 && (p[1] - BASE.1).abs() < 2e-5 && (p[2] - BASE.2).abs() < 1.0,
        "{what}: {p:?}"
    );
    assert!(
        fact(o, "satellites GPS").starts_with("5 satellites, 2 signals"),
        "{what}"
    );
    assert!(
        fact(o, "satellites BeiDou").starts_with("3 satellites, 2 signals"),
        "{what}"
    );
    assert!(fact(o, "antenna").contains("TRM57971.00"), "{what}");
}

#[test]
fn links() {
    let cases = [
        (
            "GMSK 9600 NRZ",
            9600.0,
            2400.0,
            0.5,
            0.0,
            Coding::Nrz,
            false,
            "9600 bit/s, NRZ",
        ),
        (
            "GMSK 9600 G3RUH",
            9600.0,
            2400.0,
            0.5,
            0.0,
            Coding::G3ruh,
            false,
            "G3RUH",
        ),
        (
            "GMSK 9600 NRZI +1.5 kHz",
            9600.0,
            2400.0,
            0.5,
            1500.0,
            Coding::Nrzi,
            false,
            "NRZI",
        ),
        (
            "2-FSK 19200 NRZ",
            19200.0,
            4800.0,
            0.5,
            0.0,
            Coding::Nrz,
            false,
            "19200",
        ),
        (
            "4-FSK 19200 NRZ",
            9600.0,
            1200.0,
            1.0,
            0.0,
            Coding::Nrz,
            true,
            "4-FSK",
        ),
        (
            "4-FSK 19200 G3RUH -1 kHz",
            9600.0,
            1200.0,
            1.0,
            -1000.0,
            Coding::G3ruh,
            true,
            "4-FSK",
        ),
    ];
    for (what, baud, dev, bt, off, c, four, link) in cases {
        let idle = (baud * if four { 2.0 } else { 1.0 } * 0.35) as usize;
        let mut x = rtk_signal(&stream(3, idle, 12345), c, four, baud, dev, bt, off, RATE);
        // 0.002 per part at unit amplitude: SNR about 51 dB in the 100 kHz working band
        add_noise(&mut x, 0.002, 7);
        let o = run(receiver().as_mut(), &x, 4096);
        check(what, &o);
        assert!(
            fact(&o, "link").contains(link),
            "{what}: {}",
            fact(&o, "link")
        );
        if off != 0.0 {
            assert!(
                (fact_num(&o, "carrier offset") - off).abs() < 300.0,
                "{what}"
            );
        }
    }
}

#[test]
fn noise_threshold_blocks_robust() {
    // SNR 15 dB in the 13 kHz channel (sigma per part for unit power over the 100 kHz working rate)
    let sigma = (10f64.powf(-1.5) * RATE / 26e3 / 2.0).sqrt();
    let x0 = rtk_signal(
        &stream(3, 3360, 12345),
        Coding::G3ruh,
        false,
        9600.0,
        2400.0,
        0.5,
        700.0,
        RATE,
    );
    let mut x = x0.clone();
    add_noise(&mut x, sigma, 3);
    let o = run(receiver().as_mut(), &x, 4096);
    assert_eq!(o.decodes.len(), 12, "15 dB: {}", status_text(&o));
    let want: Vec<String> = run(receiver().as_mut(), &x0, 4096)
        .decodes
        .iter()
        .map(|d| d.summary.clone())
        .collect();
    for b in [1, 37] {
        let got: Vec<String> = run(receiver().as_mut(), &x0, b)
            .decodes
            .iter()
            .map(|d| d.summary.clone())
            .collect();
        assert_eq!(got, want, "block {b}");
    }
    let mut n = vec![C32::new(0.0, 0.0); (RATE * 4.0) as usize];
    add_noise(&mut n, 1.0, 11);
    let o = run(receiver().as_mut(), &n, 4096);
    assert!(o.decodes.is_empty());
    assert!(fact(&o, "frames").is_empty());
    robustness(receiver(), RATE);
}
