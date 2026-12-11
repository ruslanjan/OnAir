// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::rx::{ModeAcRx, RATE};
use super::tx::{ModeAcGen, Options};
use crate::common::testutil::{bad_input, feed, run, samples};
use rusty_air_sdr_core::{Decode, Receiver};

/// Runs a generator through a receiver; returns (replies sent, found right, found but not sent, decodes, Mode S aircraft rows).
fn trial(o: Options, secs: f64) -> (usize, usize, usize, Vec<Decode>, usize) {
    let ppm = o.clock_ppm;
    let mut g = ModeAcGen::new(o);
    g.keep_log = true;
    let mut rx = ModeAcRx::new();
    rx.log = Some(Vec::new());
    let (dec, last) = run(&mut g, &mut rx, RATE, secs, 65536);
    let got = rx.log.take().unwrap_or_default();
    // replies that ended before the receiver's search did
    let sent: Vec<_> = g
        .sent
        .iter()
        .filter(|s| s.0 / (1.0 + ppm * 1e-6) < secs - 0.01)
        .collect();
    let mut used = vec![false; got.len()];
    let mut ok = 0;
    for s in &sent {
        let t = s.0 / (1.0 + ppm * 1e-6);
        if let Some(i) = got.iter().position(|g| (g.0 - t).abs() < 1.5e-6) {
            used[i] = true;
            if got[i].1 == s.1 && got[i].2 == s.3 {
                ok += 1;
            }
        }
    }
    let wrong = used.iter().filter(|u| !**u).count();
    let planes = last
        .tables
        .iter()
        .find(|t| t.key == "modeac_modes")
        .map(|t| t.rows.len())
        .unwrap_or(0);
    (sent.len(), ok, wrong, dec, planes)
}

#[test]
fn clean_signal() {
    let (n, ok, wrong, dec, planes) = trial(Options::default(), 6.0);
    eprintln!(
        "clean: {ok}/{n} replies, {wrong} extra, {} decodes, {planes} Mode S aircraft",
        dec.len()
    );
    assert!(n > 100);
    assert!(ok as f64 >= 0.95 * n as f64, "{ok}/{n}");
    assert!(wrong as f64 <= 0.01 * n as f64, "{wrong} extra");
    assert_eq!(planes, 12);
    let s: Vec<&str> = dec.iter().map(|d| d.summary.as_str()).collect();
    assert!(
        s.iter().any(|x| x.contains("7700 (general emergency)")),
        "{s:?}"
    );
    assert!(
        s.iter()
            .any(|x| x.starts_with("Mode A squawk") && x.contains(" from ")),
        "{s:?}"
    );
    assert!(
        s.iter()
            .any(|x| x.starts_with("Mode C") && x.contains(" from ")),
        "{s:?}"
    );
    assert!(
        dec.iter()
            .any(|d| d.fields.iter().any(|(k, v)| k == "spi" && v == "yes"))
    );
    assert!(dec.iter().all(|d| d.position.is_none()));
}

#[test]
fn noise_threshold() {
    for (snr, need) in [(20.0, 0.97), (15.0, 0.95), (13.0, 0.7)] {
        let o = Options {
            snr_db: snr,
            level_spread_db: 0.0,
            ..Options::default()
        };
        let (n, ok, wrong, _, _) = trial(o, 3.0);
        eprintln!("{snr} dB: {ok}/{n} replies, {wrong} extra");
        assert!(ok as f64 >= need * n as f64, "{snr} dB: {ok}/{n}");
        assert!(
            wrong as f64 <= 0.02 * n as f64 + 1.0,
            "{snr} dB: {wrong} extra"
        );
    }
}

#[test]
fn frequency_and_clock_offset() {
    let o = Options {
        snr_db: 22.0,
        cfo_hz: 150e3,
        clock_ppm: 200.0,
        level_spread_db: 0.0,
        ..Options::default()
    };
    let (n, ok, wrong, _, _) = trial(o, 3.0);
    eprintln!("offsets: {ok}/{n}, {wrong} extra");
    assert!(ok as f64 >= 0.95 * n as f64, "{ok}/{n}");
}

#[test]
fn noise_alone_gives_nothing() {
    let o = Options {
        aircraft: 0,
        ..Options::default()
    };
    let (_, _, wrong, dec, _) = trial(o, 3.0);
    assert_eq!(wrong, 0);
    assert!(dec.is_empty());
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let o = Options {
        snr_db: 16.0,
        ..Options::default()
    };
    let x = samples(&mut ModeAcGen::new(o), RATE, 1.5);
    let a = feed(&mut ModeAcRx::new(), &x, 4096);
    assert!(a.len() >= 5, "{a:?}");
    assert_eq!(a, feed(&mut ModeAcRx::new(), &x, 37));
    assert_eq!(a, feed(&mut ModeAcRx::new(), &x, 1));
}

#[test]
fn bad_input_does_not_panic() {
    let mut rx = ModeAcRx::new();
    bad_input(&mut rx);
    assert!(rx.set_param("confirm", "x").is_err());
    assert!(rx.set_param("confirm", "3").is_ok());
}
