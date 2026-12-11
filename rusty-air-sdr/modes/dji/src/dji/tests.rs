// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The test signal through the receiver (after tests/dji/test_dji_rx.cpp). SNR: a signal's power while on over the noise
//! of the whole 20 MHz capture.

use super::rx::{Class, DjiReceiver};
use super::testsig::{DjiGen, GenCfg, SERIAL};
use crate::util::Rng;
use crate::util::testing::{abuse, field, run, summaries};
use rusty_air_sdr_core::{Complex32, Decode, Generator, Receiver, TableOut};

fn go(cfg: GenCfg, secs: f64, block: usize) -> (Vec<Decode>, Vec<TableOut>, DjiReceiver) {
    let rate = cfg.rate;
    let mut g = DjiGen::new(cfg);
    let mut rx = DjiReceiver::with_rate(rate);
    rx.set_tuning(2440e6, 0.0);
    let mut x = vec![Complex32::default(); (secs * rate) as usize];
    g.generate(&mut x);
    let (d, t) = run(&mut rx, &x, block);
    (d, t, rx)
}

fn check_ids(d: &[Decode], min: usize, what: &str) {
    assert!(d.len() >= min, "{what}: {} {:#?}", d.len(), summaries(d));
    for x in d {
        assert_eq!(field(x, "serial"), SERIAL, "{what}");
        let p = x.position.unwrap();
        assert!(
            (p.0 - 51.4468).abs() < 0.001 && (p.1 - 7.2679).abs() < 0.001,
            "{what}: {p:?}"
        );
        assert!((field(x, "home_lat").parse::<f64>().unwrap() - 51.4468438).abs() < 1e-4);
        assert!((field(x, "pilot_lat").parse::<f64>().unwrap() - 43.2682071).abs() < 1e-4);
        assert_eq!(field(x, "duml_crc_ok"), "true");
    }
}

#[test]
fn droneid_clean() {
    let (d, t, rx) = go(
        GenCfg {
            scenario: 1,
            period: 0.2,
            ..GenCfg::default()
        },
        1.0,
        65536,
    );
    check_ids(&d, 5, "clean");
    assert_eq!(field(&d[0], "freq_mhz"), "2435.00");
    let k = rx
        .tracks()
        .iter()
        .find(|k| k.cls == Class::DroneId)
        .unwrap();
    assert!(
        k.decoded >= 5 && k.conf > 0.9 && k.bw_mhz > 7.5 && k.bw_mhz < 11.0,
        "{k:?}"
    );
    assert!(t.iter().any(|t| t.key == "dji_drones" && t.rows.len() == 1));
    assert!(rx.status().locked);
}

#[test]
fn droneid_12_db_with_offset() {
    let cfg = GenCfg {
        scenario: 1,
        period: 0.2,
        snr_db: 12.0,
        cfo_hz: -52e3,
        seed: 3,
        ..GenCfg::default()
    };
    let (d, _, _) = go(cfg, 1.0, 65536);
    check_ids(&d, 4, "12 dB");
}

#[test]
fn droneid_eight_symbols_and_other_rate() {
    let cfg = GenCfg {
        scenario: 1,
        period: 0.2,
        eight: true,
        snr_db: 18.0,
        cfo_hz: 31e3,
        ..GenCfg::default()
    };
    check_ids(&go(cfg, 0.85, 65536).0, 4, "eight symbols");
    let cfg = GenCfg {
        scenario: 1,
        period: 0.2,
        rate: 25e6,
        cfo_hz: 9e3,
        ..GenCfg::default()
    };
    check_ids(&go(cfg, 0.85, 65536).0, 4, "25 Msps");
}

#[test]
fn droneid_with_colliding_bursts() {
    let cfg = GenCfg {
        scenario: 5,
        period: 0.2,
        snr_db: 20.0,
        ..GenCfg::default()
    };
    let (d, _, _) = go(cfg, 1.5, 65536);
    // collided bursts may be lost, never invented
    assert!(d.iter().all(|x| field(x, "serial") == SERIAL));
}

#[test]
fn shape_classes() {
    let (_, _, rx) = go(
        GenCfg {
            scenario: 2,
            ..GenCfg::default()
        },
        0.6,
        65536,
    );
    let k = rx
        .tracks()
        .iter()
        .find(|k| k.cls == Class::Ocusync)
        .expect("OcuSync-like");
    assert!(
        k.conf > 0.6
            && (k.bw_mhz - 9.0).abs() < 1.5
            && (k.period_ms - 2.0).abs() < 0.1
            && (k.dur_us - 1000.0).abs() < 60.0,
        "{k:?}"
    );
    assert!(
        rx.tracks()
            .iter()
            .all(|k| k.cls != Class::DroneId && k.cls != Class::Lightbridge)
    );
    let (_, _, rx) = go(
        GenCfg {
            scenario: 2,
            wide: true,
            ..GenCfg::default()
        },
        0.6,
        65536,
    );
    let k = rx
        .tracks()
        .iter()
        .find(|k| k.cls == Class::Ocusync)
        .expect("OcuSync-like 20 MHz");
    assert!(k.conf > 0.5 && k.bw_mhz > 15.5, "{k:?}");
    let (_, _, rx) = go(
        GenCfg {
            scenario: 3,
            ..GenCfg::default()
        },
        0.6,
        65536,
    );
    let k = rx
        .tracks()
        .iter()
        .find(|k| k.cls == Class::Lightbridge)
        .expect("Lightbridge-like");
    assert!(k.conf > 0.6 && (k.period_ms - 1.0).abs() < 0.05, "{k:?}");
    assert!(rx.tracks().iter().all(|k| k.cls != Class::Ocusync));
}

#[test]
fn all_together_and_not_dji() {
    let (d, _, rx) = go(
        GenCfg {
            scenario: 0,
            period: 0.3,
            snr_db: 22.0,
            ..GenCfg::default()
        },
        1.0,
        65536,
    );
    assert!(d.len() >= 2 && d.iter().all(|x| field(x, "serial") == SERIAL));
    assert!(rx.tracks().iter().any(|k| k.cls == Class::Ocusync));
    let (d, _, rx) = go(
        GenCfg {
            scenario: 4,
            ..GenCfg::default()
        },
        0.6,
        65536,
    );
    assert!(d.is_empty());
    assert!(
        rx.tracks().iter().all(|k| k.cls < Class::UnknownOfdm),
        "{:?}",
        rx.tracks()
    );
    let mut n = vec![Complex32::default(); 8_000_000];
    Rng::new(3).add_noise(&mut n, 0.0025);
    let mut rx = DjiReceiver::new();
    let (d, _) = run(&mut rx, &n, 65536);
    assert!(d.is_empty() && rx.tracks().is_empty());
}

#[test]
fn block_sizes_agree() {
    let cfg = GenCfg {
        scenario: 1,
        period: 0.1,
        ..GenCfg::default()
    };
    let a = summaries(&go(cfg.clone(), 0.32, 4096).0);
    assert!(a.len() >= 3);
    for b in [1, 37] {
        assert_eq!(summaries(&go(cfg.clone(), 0.32, b).0), a);
    }
    abuse(&mut DjiReceiver::new(), 2_000_000);
}
