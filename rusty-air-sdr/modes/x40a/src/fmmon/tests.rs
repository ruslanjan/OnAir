// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::testutil::*;

fn rows(o: &rusty_air_sdr_core::RxOutput, k: &str) -> usize {
    o.text
        .iter()
        .filter(|t| t.text.contains(&format!(" {k} ")))
        .count()
}

#[test]
fn stereo_station_readings() {
    let st = FmStation {
        sca67: 4000.0,
        sca92: 3000.0,
        offset_hz: 2500.0,
        ..FmStation::default()
    };
    let mut g = FmStationGen::new(st, RATE, 1);
    let mut x = g.take(4.0);
    // 40 dB CNR in 200 kHz
    add_noise(&mut x, (1e-4f64 * RATE / 200e3 / 2.0).sqrt(), 5);
    let o = run(receiver().as_mut(), &x, 4096);
    let pil = fact_num(&o, "pilot 19 kHz");
    assert!((pil - 7.5).abs() < 0.4, "pilot {pil}");
    let rds = fact_num(&o, "RDS 57 kHz");
    assert!((rds - 2.0).abs() < 0.35, "rds {rds}");
    let lmr = fact_num(&o, "stereo (L-R) band");
    assert!((lmr - 15.0 / 2f64.sqrt()).abs() < 0.9, "lmr {lmr}");
    let off = fact_num(&o, "carrier offset");
    assert!((off - 2.5).abs() < 0.5, "offset {off}");
    assert!(fact(&o, "RDS 57 kHz").contains("present"));
    assert!(
        !fact(&o, "SCA 67 / 92 kHz").contains("absent"),
        "{}",
        fact(&o, "SCA 67 / 92 kHz")
    );
    assert!(status_text(&o).starts_with("stereo"), "{}", status_text(&o));
    let pk = fact_num(&o, "peak deviation");
    assert!(pk > 50.0 && pk < 75.0, "peak {pk}");
    assert_eq!(rows(&o, "Over-deviation"), 0);
}

#[test]
fn mono_and_overdeviation_and_changes() {
    let st = FmStation {
        pilot_to: 0.0,
        rds_to: 0.0,
        ..FmStation::default()
    };
    let o = run(
        receiver().as_mut(),
        &FmStationGen::new(st, RATE, 2).take(3.5),
        4096,
    );
    assert!(status_text(&o).starts_with("mono"), "{}", status_text(&o));
    assert_eq!(fact(&o, "SCA 67 / 92 kHz"), "absent / absent");
    let st = FmStation {
        scale: 1.6,
        ..FmStation::default()
    };
    let o = run(
        receiver().as_mut(),
        &FmStationGen::new(st, RATE, 3).take(4.0),
        4096,
    );
    assert!(rows(&o, "Over-deviation") >= 3);
    let st = FmStation {
        pilot_to: 4.0,
        rds_to: 4.0,
        sca67: 4000.0,
        sca_from: 2.0,
        ..FmStation::default()
    };
    let o = run(
        receiver().as_mut(),
        &FmStationGen::new(st, RATE, 4).take(7.5),
        4096,
    );
    assert_eq!(rows(&o, "Pilot"), 2, "{:?}", o.text);
    assert_eq!(rows(&o, "RDS"), 1);
    assert_eq!(rows(&o, "SCA"), 1);
}

#[test]
fn block_sizes_agree_and_robust() {
    let st = FmStation::default();
    let x = FmStationGen::new(st, RATE, 1).take(1.5);
    let a = run(receiver().as_mut(), &x, 4096);
    let b = run(receiver().as_mut(), &x, 37);
    assert_eq!(fact(&a, "pilot 19 kHz"), fact(&b, "pilot 19 kHz"));
    robustness(receiver(), RATE);
    // noise alone: no good reading
    let mut n = vec![C32::default(); (RATE * 3.0) as usize];
    add_noise(&mut n, 0.5, 3);
    let mut rx = receiver();
    run(rx.as_mut(), &n, 4096);
    assert!(!rx.status().locked);
}
