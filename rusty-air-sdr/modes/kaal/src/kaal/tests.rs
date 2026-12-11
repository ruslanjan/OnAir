// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::beacon::{self, BeaconFields};
use super::live::KaalRx;
use super::signal::{KaalGen, TEXT, fields};
use super::{ID, RATE};
use crate::testutil::{add_noise, burst_power, clock, garbage, run, shift, summaries};
use rusty_air_sdr_core::{Complex32, Generator};

/// Signal bandwidth used for the SNR: 1000 sym/s with roll-off 0.35.
const BW: f64 = 1350.0;

/// 0.3 s silence, a full frame, 0.5 s, a header-only frame, 0.5 s; SNR in 1350 Hz.
fn signal(f: &BeaconFields, text: &str, snr: f64, hz: f64, ppm: f64, seed: u64) -> Vec<Complex32> {
    let z = |s: f64| vec![Complex32::new(0.0, 0.0); (s * RATE) as usize];
    let full = beacon::modulate(f, text, RATE);
    let hdr = beacon::modulate(f, "", RATE);
    assert!(!full.is_empty() && !hdr.is_empty());
    let mut x = z(0.3);
    x.extend_from_slice(&full);
    x.extend(z(0.5));
    x.extend_from_slice(&hdr);
    x.extend(z(0.5));
    let ps = burst_power(&full);
    if ppm != 0.0 {
        x = clock(&x, ppm);
    }
    shift(&mut x, hz, RATE);
    add_noise(&mut x, ps, snr, BW, RATE, seed);
    x
}

fn count(x: &[Complex32]) -> (usize, usize) {
    let d = run(&mut KaalRx::new(), x, 4096);
    (
        d.iter()
            .filter(|d| d.fields.iter().any(|(k, _)| k == "text"))
            .count(),
        d.iter()
            .filter(|d| !d.fields.iter().any(|(k, _)| k == "text"))
            .count(),
    )
}

#[test]
fn decodes_with_offsets_and_position() {
    let f = BeaconFields {
        callsign: "LY2KA/P".into(),
        grid: "KO24pq".into(),
        lat: 54.687,
        lon: -25.279,
        power_dbm: 27.5,
        ..BeaconFields::default()
    };
    let x = signal(&f, "hello from KAAL", 4.0, 60.0, 30.0, 1);
    let d = run(&mut KaalRx::new(), &x, 4096);
    let s = summaries(&d);
    assert_eq!(
        s,
        vec![
            "KAAL de LY2KA/P KO24pq 28 dBm: hello from KAAL".to_string(),
            "KAAL de LY2KA/P KO24pq 28 dBm".to_string()
        ]
    );
    let (lat, lon) = d[0].position.expect("position");
    assert!(
        (lat - 54.687).abs() < 1e-4 && (lon + 25.279).abs() < 1e-4,
        "{lat} {lon}"
    );
    assert_eq!(d[0].mode, ID);
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let x = signal(&fields(), TEXT, 6.0, -40.0, -20.0, 2);
    let want = summaries(&run(&mut KaalRx::new(), &x, 4096));
    assert_eq!(want.len(), 2, "{want:?}");
    for b in [1, 37] {
        assert_eq!(
            summaries(&run(&mut KaalRx::new(), &x, b)),
            want,
            "block {b}"
        );
    }
}

#[test]
fn generator_cycle_decodes() {
    let mut g = KaalGen::new();
    let mut x = vec![Complex32::new(0.0, 0.0); (10.5 * RATE) as usize];
    g.generate(&mut x);
    let s = summaries(&run(&mut KaalRx::new(), &x, 4800));
    assert_eq!(s.len(), 4, "{s:?}");
    assert!(s[0].ends_with(TEXT), "{s:?}");
}

#[test]
fn threshold() {
    // a stated working point: both frames at 1 dB (Es/N0 about 1.3 dB), none in pure noise
    for seed in 0..3 {
        assert_eq!(
            count(&signal(&fields(), TEXT, 1.0, 25.0, 0.0, 10 + seed)),
            (1, 1),
            "seed {seed}"
        );
    }
    let mut n = vec![Complex32::new(0.0, 0.0); (6.0 * RATE) as usize];
    add_noise(&mut n, 1.0, 0.0, BW, RATE, 7);
    assert_eq!(count(&n), (0, 0));
}

#[test]
#[ignore]
fn thresholds_table() {
    for snr in [-3.0, -2.0, -1.0, 0.0, 1.0, 2.0] {
        let (mut a, mut b) = (0, 0);
        for seed in 0..10 {
            let (x, y) = count(&signal(&fields(), TEXT, snr, 30.0, 10.0, 100 + seed));
            a += x;
            b += y;
        }
        println!("{snr} dB: full {a}/10, header {b}/10");
    }
}

#[test]
fn garbage_input() {
    garbage(&mut KaalRx::new(), RATE);
}
