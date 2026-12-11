// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The tracker test signal through the detector: every tracker found once (not the phone), an alert for the one that stays, block
//! sizes, bad input.

use super::rx::TrackerReceiver;
use crate::ble::signal::{GenConfig, GfskGen};
use rusty_air_sdr_core::{Complex32, Decode, Receiver, RxOutput};

fn run(rx: &mut TrackerReceiver, c: GenConfig, secs: f64, block: usize) -> Vec<Decode> {
    let mut g = GfskGen::new(c);
    let total = (secs * crate::ble::RATE) as usize;
    let mut buf = vec![Complex32::default(); 8192];
    let mut out = RxOutput::default();
    let mut d = Vec::new();
    let mut done = 0;
    while done < total {
        let n = buf.len().min(total - done);
        g.generate(&mut buf[..n]);
        for c in buf[..n].chunks(block) {
            out.clear();
            rx.process(c, &mut out);
            d.append(&mut out.decodes);
        }
        done += n;
    }
    d
}

fn cfg(only1: bool, snr: f64, cfo: f64) -> GenConfig {
    GenConfig {
        rate: crate::ble::RATE,
        snr_db: snr,
        cfo_hz: cfo,
        pkts: super::test_schedule(only1, 0),
        ..GenConfig::default()
    }
}

#[test]
fn trackers_found_once() {
    for (snr, cfo) in [(24.0, 0.0), (23.0, 40e3)] {
        let mut rx = TrackerReceiver::new();
        let d = run(&mut rx, cfg(false, snr, cfo), 0.3, 4096);
        let s: Vec<&str> = d.iter().map(|x| x.summary.as_str()).collect();
        for w in [
            "Apple Find My (AirTag or compatible) tracker ..31:5A",
            "Tile tracker ..43:21",
            "Chipolo tracker ..22:11",
            "Samsung SmartTag tracker ..55:66",
            "Google Find My Device tag tracker ..0B:0A",
        ] {
            assert_eq!(s.iter().filter(|x| **x == w).count(), 1, "{w}: {s:?}");
        }
        assert_eq!(s.len(), 5, "{s:?}");
    }
}

#[test]
fn alert_for_one_that_stays() {
    let mut rx = TrackerReceiver::new();
    rx.set_param("alert_minutes", "0.05").unwrap();
    assert!(rx.set_param("alert_minutes", "-1").is_err());
    let d = run(&mut rx, cfg(true, 20.0, 0.0), 3.6, 65536);
    let alerts: Vec<&Decode> = d
        .iter()
        .filter(|x| x.summary.starts_with("Unwanted tracking"))
        .collect();
    assert_eq!(alerts.len(), 1, "{d:?}");
    assert!(alerts[0].summary.contains("Apple Find My"));
    assert!(rx.status().text.contains("following you"));
}

#[test]
fn block_sizes_and_bad_input() {
    let s = |d: Vec<Decode>| d.into_iter().map(|x| x.summary).collect::<Vec<_>>();
    let a = s(run(
        &mut TrackerReceiver::new(),
        cfg(false, 20.0, 0.0),
        0.06,
        4096,
    ));
    assert!(a.len() >= 3);
    assert_eq!(
        a,
        s(run(
            &mut TrackerReceiver::new(),
            cfg(false, 20.0, 0.0),
            0.06,
            37
        ))
    );
    assert_eq!(
        a,
        s(run(
            &mut TrackerReceiver::new(),
            cfg(false, 20.0, 0.0),
            0.06,
            1
        ))
    );
    let mut rx = TrackerReceiver::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    rx.process(&vec![Complex32::new(f32::NAN, 1.0); 5000], &mut out);
    rx.process(&vec![Complex32::new(1e38, -1e38); 5000], &mut out);
    assert!(out.decodes.is_empty());
}
