// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::rx::{RATE, Vdl4Rx};
use super::tx::{Options, Vdl4Gen};
use crate::common::testutil::{bad_input, feed, run, samples};
use rusty_air_sdr_core::{Decode, Receiver};

fn field<'a>(d: &'a Decode, k: &str) -> Option<&'a str> {
    d.fields.iter().find(|f| f.0 == k).map(|f| f.1.as_str())
}

/// (bursts sent before the end, decodes, the decodes that match a sent burst)
fn trial(o: Options, secs: f64) -> (usize, Vec<Decode>, usize) {
    let (n, d, ok, _) = trial_pos(o, secs);
    (n, d, ok)
}

/// And the largest error of a decoded position against the truth, degrees.
fn trial_pos(o: Options, secs: f64) -> (usize, Vec<Decode>, usize, f64) {
    let mut g = Vdl4Gen::new(o);
    let mut rx = Vdl4Rx::new();
    let (dec, _) = run(&mut g, &mut rx, RATE, secs, 30_000);
    let sent: Vec<_> = g.sent.iter().filter(|s| s.0 < secs - 0.2).collect();
    let mut ok = 0;
    let mut worst = 0.0f64;
    for s in &sent {
        if let Some(d) = dec.iter().find(|d| {
            field(d, "src") == Some(&format!("{:06X}", s.3)[..])
                && field(d, "freq_mhz") == Some(&format!("{:.3}", s.1 / 1e6)[..])
                && field(d, "time_s")
                    .and_then(|t| t.parse::<f64>().ok())
                    .is_some_and(|t| (t - s.0).abs() < 0.01)
        }) {
            ok += 1;
            if let (Some((la, lo)), Some((tl, tn, _))) = (d.position, s.4) {
                worst = worst.max((la - tl).abs()).max((lo - tn).abs());
            }
        }
    }
    (sent.len(), dec, ok, worst)
}

#[test]
fn clean_signal_every_channel() {
    let (n, dec, ok, worst) = trial_pos(Options::default(), 3.0);
    eprintln!(
        "clean: {ok}/{n}, {} decodes, position error up to {worst:.4} deg",
        dec.len()
    );
    assert!(worst < 0.02, "{worst}");
    assert_eq!(ok, n);
    assert!(
        dec.len() <= n + 6,
        "one decode per burst (copies on neighbours dropped): {}",
        dec.len()
    );
    // global CPR from an even and an odd report, then positions near the truth, altitudes kept
    let p: Vec<&Decode> = dec.iter().filter(|d| d.position.is_some()).collect();
    assert!(p.len() >= n / 2, "{} positions", p.len());
    for d in &p {
        let (la, lo) = d.position.unwrap();
        assert!(
            (la - 51.4).abs() < 1.5 && (lo + 0.5).abs() < 2.5,
            "{la} {lo}"
        );
    }
    assert!(
        dec.iter()
            .any(|d| field(d, "alt_ft").is_some_and(|a| a.parse::<i32>().unwrap() > 8000))
    );
    assert!(dec.iter().any(|d| d.summary.contains("\"VDL4 TEST\"")));
    let chans: std::collections::HashSet<&str> =
        dec.iter().filter_map(|d| field(d, "freq_mhz")).collect();
    assert_eq!(chans.len(), 6);
}

#[test]
fn noise_threshold() {
    for (snr, need) in [(22.0, 0.95), (20.0, 0.9), (18.0, 0.4)] {
        let (n, _, ok) = trial(
            Options {
                snr_db: snr,
                ..Options::default()
            },
            2.0,
        );
        eprintln!("{snr} dB: {ok}/{n}");
        assert!(ok as f64 >= need * n as f64, "{snr} dB: {ok}/{n}");
    }
}

#[test]
fn frequency_and_clock_offset() {
    let (n, _, ok) = trial(
        Options {
            snr_db: 20.0,
            cfo_hz: 1500.0,
            clock_ppm: 50.0,
            ..Options::default()
        },
        2.0,
    );
    eprintln!("offsets: {ok}/{n}");
    assert!(ok as f64 >= 0.9 * n as f64, "{ok}/{n}");
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let x = samples(
        &mut Vdl4Gen::new(Options {
            snr_db: 18.0,
            ..Options::default()
        }),
        RATE,
        1.2,
    );
    let a = feed(&mut Vdl4Rx::new(), &x, 4096);
    assert!(a.len() >= 10, "{a:?}");
    assert_eq!(a, feed(&mut Vdl4Rx::new(), &x, 37));
    assert_eq!(a, feed(&mut Vdl4Rx::new(), &x, 1));
}

#[test]
fn bad_input_does_not_panic() {
    let mut rx = Vdl4Rx::new();
    bad_input(&mut rx);
    assert!(rx.set_param("channels", "150").is_err());
    assert!(rx.set_param("reference", "51.5, -0.1").is_ok());
}
