// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Z-Wave tests.

use super::rx::ZwaveReceiver;
use super::*;
use rusty_air_sdr_core::{Decode, RxOutput};

fn run(cfg: GenConfig, secs: f64, block: usize) -> Vec<Decode> {
    let rate = cfg.rate;
    let mut g = ZwaveGen::new(cfg);
    let mut rx = ZwaveReceiver::new(ID, rate);
    rx.set_tuning(DEFAULT_HZ, 0.0);
    let mut buf = vec![Complex32::default(); block];
    let mut out = RxOutput::default();
    let mut all = Vec::new();
    let total = (secs * rate) as usize;
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        out.clear();
        rx.process(&buf[..n], &mut out);
        all.append(&mut out.decodes);
        done += n;
    }
    all
}

fn once(snr: f64, cfo: f64, ppm: f64) -> GenConfig {
    GenConfig {
        snr_db: snr,
        cfo_hz: cfo,
        clock_ppm: ppm,
        looped: false,
        seed: 7,
        ..GenConfig::default()
    }
}

/// Every frame of the schedule, in order, with its hex MPDU.
fn check_all(ds: &[Decode]) {
    let want: Vec<String> = test_schedule("EU")
        .iter()
        .map(|f| proto::hex(&f.mpdu))
        .collect();
    let got: Vec<String> = ds
        .iter()
        .filter_map(|d| d.fields.iter().find(|f| f.0 == "hex").map(|f| f.1.clone()))
        .collect();
    assert_eq!(
        got,
        want,
        "{:#?}",
        ds.iter().map(|d| &d.summary).collect::<Vec<_>>()
    );
}

#[test]
fn schedule_snr15() {
    let ds = run(once(15.0, 0.0, 0.0), 1.3, 4096);
    check_all(&ds);
    assert!(
        ds[0].summary.contains("SWITCH_BINARY Set on"),
        "{}",
        ds[0].summary
    );
    assert!(
        ds.iter()
            .any(|d| d.summary.contains("Security S0 encrypted"))
    );
    assert!(ds.iter().any(|d| {
        d.summary
            .contains("SENSOR_MULTILEVEL Report temperature 22.0 C")
    }));
}

#[test]
fn frequency_and_clock_offset() {
    check_all(&run(once(20.0, 15e3, 0.0), 1.3, 4096));
    check_all(&run(once(20.0, -15e3, 0.0), 1.3, 4096));
    check_all(&run(once(20.0, 0.0, 300.0), 1.3, 4096));
    check_all(&run(once(20.0, 0.0, -300.0), 1.3, 4096));
}

#[test]
fn block_sizes_agree() {
    let s = |v: Vec<Decode>| v.into_iter().map(|d| d.summary).collect::<Vec<_>>();
    let a = s(run(once(20.0, 0.0, 0.0), 0.35, 4096));
    assert!(a.len() >= 4, "{a:?}");
    assert_eq!(a, s(run(once(20.0, 0.0, 0.0), 0.35, 37)));
    assert_eq!(a, s(run(once(20.0, 0.0, 0.0), 0.35, 1)));
}

#[test]
#[ignore]
fn snr_sweep() {
    for snr in [6.0, 8.0, 10.0, 12.0, 14.0] {
        let ds = run(once(snr, 0.0, 0.0), 1.3, 4096);
        println!("snr {snr}: {} of {}", ds.len(), test_schedule("EU").len());
    }
}

#[test]
fn bad_input_and_params() {
    let mut rx = ZwaveReceiver::new(ID, RATE);
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut r = Rng::new(3);
    let junk: Vec<Complex32> = (0..200_000)
        .map(|i| match i % 5 {
            0 => Complex32::new(f32::NAN, 0.0),
            1 => Complex32::new(f32::INFINITY, 1e30),
            _ => r.noise(1.0),
        })
        .collect();
    for c in junk.chunks(999) {
        rx.process(c, &mut out);
    }
    assert!(rx.set_param("region", "US").is_ok());
    assert!(rx.set_param("region", "XX").is_err());
    rx.set_tuning(f64::NAN, 0.0);
    rx.process(&junk[..5000], &mut out);
    let _ = rx.status();
}
