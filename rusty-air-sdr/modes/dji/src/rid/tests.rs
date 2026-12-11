// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The test signal through the receiver (after tests/rid/test_rid_rx.cpp). SNR: each carrier in its own bandwidth (1 MHz
//! BLE, 20 MHz Wi-Fi).

use super::RATE;
use super::rx::{RidReceiver, plan};
use super::testsig::{GenCfg, RidGen};
use crate::util::Rng;
use crate::util::testing::{abuse, field, run, summaries};
use rusty_air_sdr_core::{Complex32, Decode, Generator, Receiver};

fn signal(cfg: GenCfg, secs: f64) -> Vec<Complex32> {
    let mut g = RidGen::new(cfg);
    let mut x = vec![Complex32::default(); (secs * RATE) as usize];
    g.generate(&mut x);
    x
}

fn by<'a>(d: &'a [Decode], mac: &str) -> Vec<&'a Decode> {
    d.iter().filter(|x| field(x, "mac") == mac).collect()
}

fn near(d: &Decode, lat: f64, lon: f64) {
    let p = d.position.unwrap();
    assert!(
        (p.0 - lat).abs() < 1e-6 && (p.1 - lon).abs() < 1e-6,
        "{p:?}"
    );
}

const BLE_MAC: &str = "C6:12:34:56:78:9A";
const WIFI_MAC: &str = "60:60:1F:AA:BB:CC";

#[test]
fn plan_matches_the_cpp() {
    let (b, bo, w, wo) = plan(2432e6);
    assert!(b == 38 && (bo + 6e6).abs() < 1.0 && w == 6 && (wo - 5e6).abs() < 1.0);
    let (b, _, w, wo) = plan(2437e6);
    assert!(b == 0 && w == 6 && wo.abs() < 1.0);
    let (b, _, w, wo) = plan(2402e6);
    assert!(b == 37 && w == 1 && (wo - 10e6).abs() < 1.0);
}

#[test]
fn both_carriers_full_content() {
    let x = signal(GenCfg::default(), 0.05);
    let mut rx = RidReceiver::new();
    let (d, t) = run(&mut rx, &x, 65536);
    let b = by(&d, BLE_MAC);
    let w = by(&d, WIFI_MAC);
    assert!(b.len() >= 14 && w.len() >= 8, "{:#?}", summaries(&d));
    assert_eq!(b.len() + w.len(), d.len());
    let loc = b
        .iter()
        .find(|x| field(x, "message") == "Location")
        .unwrap();
    near(loc, 54.6872, 25.2797);
    assert_eq!(field(loc, "height_takeoff_m"), "120.0");
    assert_eq!(field(loc, "id"), "1581F5FKD229400B");
    let op = b.iter().find(|x| field(x, "message") == "System").unwrap();
    near(op, 54.6860, 25.2770);
    assert!(
        b.iter()
            .any(|x| field(x, "operator_id") == "LTUabcd1234efgh")
    );
    assert!(b.iter().any(|x| field(x, "description") == "Survey flight"));
    assert!(b.iter().any(|x| field(x, "uas_id") == "SESSION-7F3A"));
    let wl = w
        .iter()
        .find(|x| field(x, "message") == "Location")
        .unwrap();
    near(wl, 54.7001, 25.3002);
    assert_eq!(field(wl, "track_deg"), "275");
    assert_eq!(field(wl, "height_agl_m"), "300.0");
    assert!(w.iter().any(|x| field(x, "uas_id") == "FIN87astrdge12k8"));
    assert!(w.iter().any(|x| field(x, "operator_id") == "FINop-998877"));
    let tab = t.last().unwrap();
    assert_eq!(tab.rows.len(), 2);
    assert!(rx.status().locked);
}

#[test]
fn ble_only_at_12_db_with_offsets() {
    for (cfo, ppm) in [(20e3, 20.0), (-40e3, -20.0)] {
        let cfg = GenCfg {
            snr_db: 12.0,
            cfo_hz: cfo,
            clock_ppm: ppm,
            wifi: false,
            seed: 3,
            ..GenCfg::default()
        };
        let x = signal(cfg, 0.09);
        let (d, _) = run(&mut RidReceiver::new(), &x, 65536);
        // four loops of seven messages: at least 90 %
        assert!(d.len() >= 25, "{cfo}: {} {:#?}", d.len(), summaries(&d));
        assert!(d.iter().all(|x| field(x, "mac") == BLE_MAC));
    }
}

#[test]
fn wifi_only_at_0_db_with_offsets() {
    for (cfo, ppm) in [(-30e3, 25.0), (50e3, -25.0)] {
        let cfg = GenCfg {
            snr_db: 0.0,
            cfo_hz: cfo,
            clock_ppm: ppm,
            ble: false,
            seed: 4,
            ..GenCfg::default()
        };
        let x = signal(cfg, 0.08);
        let (d, _) = run(&mut RidReceiver::new(), &x, 65536);
        // four loops of three beacons of four messages
        assert!(d.len() >= 44, "{cfo}: {} {:#?}", d.len(), summaries(&d));
        assert!(d.iter().all(|x| field(x, "mac") == WIFI_MAC));
    }
}

#[test]
fn block_sizes_agree() {
    let x = signal(
        GenCfg {
            snr_db: 20.0,
            ..GenCfg::default()
        },
        0.025,
    );
    let a = summaries(&run(&mut RidReceiver::new(), &x, 4096).0);
    assert!(a.len() >= 10);
    for b in [1, 37] {
        assert_eq!(summaries(&run(&mut RidReceiver::new(), &x, b).0), a);
    }
}

#[test]
fn noise_gives_nothing() {
    let mut n = vec![Complex32::default(); (0.2 * RATE) as usize];
    Rng::new(5).add_noise(&mut n, 1.0);
    let (d, _) = run(&mut RidReceiver::new(), &n, 65536);
    assert!(d.is_empty());
    abuse(&mut RidReceiver::new(), 500_000);
}
