// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// 2026-11-12 12:05 UTC.
const T: f64 = 1_794_485_100.0;

fn q(call: &str, band: &str, mode: &str, t: f64, a: &Activation) -> LogQso {
    let mut q = LogQso {
        call: call.into(),
        band: band.into(),
        mode: mode.into(),
        start_utc: t,
        freq_hz: 14.074e6,
        ..Default::default()
    };
    apply_activation(&mut q, a);
    q
}

#[test]
fn references() {
    assert!(ref_valid(Program::Pota, "us-0001"));
    assert!(ref_valid(Program::Pota, "K-12345"));
    assert!(!ref_valid(Program::Pota, "US-01"));
    assert!(ref_valid(Program::Sota, "W7W/LC-001"));
    assert!(!ref_valid(Program::Sota, "W7W-001"));
    assert!(ref_valid(Program::Wwff, "ONFF-0001"));
    assert!(!ref_valid(Program::Wwff, "ON-0001"));
    assert!(ref_valid(Program::Iota, "EU-005"));
    assert!(!ref_valid(Program::Iota, "XX-005"));
    assert_eq!(parse_refs(" us-0001 ,, K-0002"), vec!["US-0001", "K-0002"]);
    assert_eq!(Program::from_name("sota"), Program::Sota);
}

#[test]
fn fields_and_progress() {
    let a = Activation {
        prog: Program::Pota,
        refs: vec!["US-0001".into(), "US-0002".into()],
        start_utc: T - 60.0,
    };
    let x = q("W9XYZ", "20m", "FT8", T, &a);
    assert_eq!(x.extra["MY_POTA_REF"], "US-0001,US-0002");
    assert_eq!(x.extra["MY_SIG"], "POTA");
    assert_eq!(x.extra["MY_SIG_INFO"], "US-0001,US-0002");
    let mut log = vec![x];
    log.push(q("W9XYZ", "20m", "FT8", T + 60.0, &a)); // a dupe
    log.push(q("W9XYZ", "40m", "FT8", T + 120.0, &a)); // another band counts
    log.push(q("G4ABC", "20m", "FT8", T + 86_400.0, &a)); // another day
    log.push(q("DL1XYZ", "20m", "FT8", T, &Activation::default())); // no reference
    let p = progress(&log, &a, T);
    assert_eq!((p.qsos, p.needed, p.done), (2, 10, false));
    assert_eq!(p.per_band["40m"], 1);
    assert_eq!(
        activation_qsos(&log, Program::Pota, "US-0002", T),
        vec![0, 1, 2]
    );
    assert_eq!(
        pota_file_name("k1abc/p", "us-0001", T),
        "K1ABC_P@US-0001-20261112.adi"
    );
    // IOTA: no MY_SIG
    let mut y = LogQso::default();
    apply_activation(
        &mut y,
        &Activation {
            prog: Program::Iota,
            refs: vec!["EU-005".into()],
            start_utc: 0.0,
        },
    );
    assert_eq!(y.extra.get("MY_IOTA").map(String::as_str), Some("EU-005"));
    assert!(!y.extra.contains_key("MY_SIG"));
    apply_hunted(&mut y, Program::Pota, "k-0001");
    assert_eq!(y.extra["SIG_INFO"], "K-0001");
}

#[test]
fn sota() {
    let a = Activation {
        prog: Program::Sota,
        refs: vec!["W7W/LC-001".into()],
        start_utc: T - 60.0,
    };
    let mut x = q("W9XYZ", "20m", "FT8", T, &a);
    x.extra.insert("SOTA_REF".into(), "G/LD-001".into());
    let log = vec![
        x,
        q("W9XYZ", "40m", "SSB", T + 60.0, &a),
        q("G4ABC", "40m", "CW", T - 3600.0, &a),
    ];
    let p = progress(&log, &a, T);
    assert_eq!(
        (p.qsos, p.needed),
        (1, 4),
        "SOTA counts calls since the start"
    );
    let csv = sota_csv(&log, "W7W/LC-001", "K1ABC/P", T - 60.0);
    assert_eq!(
        csv.lines().next().unwrap(),
        "V2,K1ABC/P,W7W/LC-001,12/11/26,1205,14.074MHz,FT8,W9XYZ,G/LD-001,"
    );
    assert!(csv.lines().nth(1).unwrap().contains(",SSB,"));
    assert_eq!(csv.lines().count(), 2);
}
