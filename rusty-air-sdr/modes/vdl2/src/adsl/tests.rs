// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::proto::{Band, TYPE_STATUS, TYPE_TRAFFIC, TYPE_UPLINK};
use super::rx::{AdslRx, RATE};
use super::tx::{AdslGen, Options};
use crate::common::testutil::{bad_input, feed, run, samples};
use rusty_air_sdr_core::{Decode, Receiver};

/// (traffic sent per band M0 M1 LDR, traffic heard per band, status sent / heard, uplinks sent / heard, decodes)
struct Score {
    sent: [usize; 3],
    heard: [usize; 3],
    status: (usize, usize),
    uplink: (usize, usize),
    dec: Vec<Decode>,
}

fn field<'a>(d: &'a Decode, k: &str) -> Option<&'a str> {
    d.fields.iter().find(|f| f.0 == k).map(|f| f.1.as_str())
}

fn trial(o: Options, secs: f64) -> Score {
    let mut g = AdslGen::new(o);
    let mut rx = AdslRx::new();
    let (dec, _) = run(&mut g, &mut rx, RATE, secs, 50_000);
    let sent: Vec<_> = g.sent.iter().filter(|s| s.0 < secs - 0.05).collect();
    let bands = [Band::M0, Band::M1, Band::Ldr];
    let mut sc = Score {
        sent: [0; 3],
        heard: [0; 3],
        status: (0, 0),
        uplink: (0, 0),
        dec: Vec::new(),
    };
    for (i, b) in bands.iter().enumerate() {
        sc.sent[i] = sent
            .iter()
            .filter(|s| s.1 == *b && s.2 == TYPE_TRAFFIC)
            .count();
        sc.heard[i] = dec
            .iter()
            .filter(|d| {
                field(d, "band") == Some(b.name())
                    && d.summary.starts_with("ADS-L ")
                    && !d.summary.contains("uplink")
                    && !d.summary.contains("status")
            })
            .count();
    }
    sc.status = (
        sent.iter().filter(|s| s.2 == TYPE_STATUS).count(),
        dec.iter().filter(|d| d.summary.contains("status")).count(),
    );
    sc.uplink = (
        sent.iter().filter(|s| s.2 == TYPE_UPLINK).count(),
        // two targets per uplink
        dec.iter().filter(|d| d.summary.contains("uplink")).count() / 2,
    );
    sc.dec = dec;
    sc
}

#[test]
fn clean_signal_every_band() {
    let s = trial(Options::default(), 4.0);
    eprintln!(
        "clean: traffic {:?}/{:?}, status {:?}, uplink {:?}",
        s.heard, s.sent, s.status, s.uplink
    );
    assert_eq!(s.heard, s.sent);
    assert_eq!(s.status.0, s.status.1);
    assert_eq!(s.uplink.0, s.uplink.1);
    assert!(s.uplink.0 >= 2);
    let d = s
        .dec
        .iter()
        .find(|d| field(d, "address") == Some("DD4711") && d.position.is_some())
        .expect("FLARM glider");
    let (la, lo) = d.position.unwrap();
    assert!((la - 54.70).abs() < 0.1 && (lo - 25.30).abs() < 0.2);
    assert!(
        d.summary.contains("glider") && d.summary.contains("950 m"),
        "{}",
        d.summary
    );
    assert!(s.dec.iter().all(|d| {
        d.position
            .is_none_or(|(a, b)| (a - 54.7).abs() < 0.2 && (b - 25.3).abs() < 0.3)
    }));
}

fn rate(s: &Score) -> f64 {
    let sent: usize = s.sent.iter().sum();
    let heard: usize = s.heard.iter().sum();
    heard as f64 / sent.max(1) as f64
}

#[test]
fn noise_threshold() {
    for (snr, need) in [(9.0, 0.0), (7.0, 0.0), (5.0, 0.0)] {
        let s = trial(
            Options {
                snr_db: snr,
                ..Options::default()
            },
            4.0,
        );
        eprintln!(
            "{snr} dB: traffic {:?}/{:?}, status {:?}, uplink {:?}",
            s.heard, s.sent, s.status, s.uplink
        );
        assert!(rate(&s) >= need, "{snr} dB: {}", rate(&s));
        if snr >= 8.0 {
            assert_eq!(s.uplink.0, s.uplink.1, "Reed-Solomon uplink at {snr} dB");
        }
    }
}

#[test]
fn frequency_and_clock_offset() {
    let s = trial(
        Options {
            snr_db: 20.0,
            cfo_hz: 3000.0,
            clock_ppm: 40.0,
            ..Options::default()
        },
        4.0,
    );
    eprintln!(
        "offsets: traffic {:?}/{:?}, status {:?}, uplink {:?}",
        s.heard, s.sent, s.status, s.uplink
    );
    assert!(rate(&s) >= 0.95, "{}", rate(&s));
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let x = samples(
        &mut AdslGen::new(Options {
            snr_db: 15.0,
            ..Options::default()
        }),
        RATE,
        1.2,
    );
    let a = feed(&mut AdslRx::new(), &x, 4096);
    assert!(a.len() >= 4, "{a:?}");
    assert_eq!(a, feed(&mut AdslRx::new(), &x, 37));
    assert_eq!(a, feed(&mut AdslRx::new(), &x, 1));
}

#[test]
fn off_centre_capture_hears_the_m_band_only() {
    let o = Options {
        center: 868.3e6,
        ..Options::default()
    };
    let mut g = AdslGen::new(o);
    let mut rx = AdslRx::new();
    rx.set_tuning(868.3e6, 0.0);
    let (dec, _) = run(&mut g, &mut rx, RATE, 3.0, 50_000);
    assert!(dec.iter().any(|d| field(d, "band") == Some("M0 868.2")));
    assert!(
        dec.iter()
            .all(|d| field(d, "band").is_some_and(|b| b.starts_with('M')))
    );
}

#[test]
fn bad_input_does_not_panic() {
    let mut rx = AdslRx::new();
    bad_input(&mut rx);
    assert!(rx.set_param("expiry", "nan").is_err());
}
