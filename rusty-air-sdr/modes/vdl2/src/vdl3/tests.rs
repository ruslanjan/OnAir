// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::proto::Kind;
use super::rx::{RATE, Vdl3Rx};
use super::tx::{Options, Vdl3Gen};
use crate::common::testutil::{bad_input, feed, run, samples};
use rusty_air_sdr_core::{Decode, Receiver, RxOutput};

fn field<'a>(d: &'a Decode, k: &str) -> &'a str {
    d.fields
        .iter()
        .find(|(a, _)| a == k)
        .map(|(_, v)| v.as_str())
        .unwrap_or("")
}

struct Res {
    expect: usize,
    got: usize,
    other: usize,
}

/// Runs the generator through the receiver; bursts of our station with Es/N0 at least `min_esn0` must decode (kind, info and the
/// data text); a decode that matches nothing sent counts as "other" unless it measured weak.
fn trial(o: Options, secs: f64, min_esn0: f64, block: usize) -> Res {
    let snr = o.snr_db;
    let mut g = Vdl3Gen::new(o);
    let mut rx = Vdl3Rx::new();
    let (dec, _) = run(&mut g, &mut rx, RATE, secs, block);
    eprintln!("  {}", rx.status().text);
    let mut sent: Vec<(String, f64, bool, Option<String>)> = Vec::new(); // key, t, wanted, text
    let mut res = Res {
        expect: 0,
        got: 0,
        other: 0,
    };
    for b in g.sent.iter().filter(|b| b.chan_hz == 0.0 && b.t < secs) {
        let key = format!("{}|{}", b.kind.name(), super::proto::info_hex(&b.info));
        let want = snr + b.level_db >= min_esn0 && b.t <= secs - 0.04;
        res.expect += want as usize;
        let text = (b.kind == Kind::VdData).then(|| String::from_utf8_lossy(&b.data).into_owned());
        sent.push((key, b.t, want, text));
    }
    let mut used = vec![false; sent.len()];
    for d in &dec {
        let key = format!("{}|{}", field(d, "kind"), field(d, "info"));
        let t: f64 = field(d, "time_s").parse().unwrap_or(-1.0);
        let hit = sent.iter().enumerate().position(|(i, s)| {
            !used[i]
                && s.0 == key
                && (t - s.1).abs() < 0.004
                && s.3.as_deref().is_none_or(|x| field(d, "data_text") == x)
        });
        match hit {
            Some(i) => {
                used[i] = true;
                res.got += sent[i].2 as usize;
            }
            None => {
                let s: f64 = field(d, "snr_db").parse().unwrap_or(0.0);
                if s >= min_esn0 + 2.0 {
                    res.other += 1;
                    eprintln!("  other: {} at {t:.4} SNR {s:.1}", d.summary);
                }
            }
        }
    }
    res
}

fn check(name: &str, r: &Res, frac: f64, max_other: usize) {
    eprintln!(
        "{name}: {} of {} bursts, {} other",
        r.got, r.expect, r.other
    );
    assert!(r.expect >= 20, "{name}: only {} bursts sent", r.expect);
    assert!(
        r.got as f64 >= frac * r.expect as f64,
        "{name}: {} of {} decoded",
        r.got,
        r.expect
    );
    assert!(r.other <= max_other, "{name}: {} other", r.other);
}

#[test]
fn clean() {
    let r = trial(
        Options {
            snr_db: 60.0,
            ..Default::default()
        },
        1.0,
        20.0,
        4096,
    );
    check("clean", &r, 1.0, 0);
}

#[test]
fn noise_21db() {
    let o = Options {
        snr_db: 21.0,
        seed: 7,
        ..Default::default()
    };
    check("Es/N0 21 dB", &trial(o, 1.5, 20.0, 4096), 0.95, 1);
}

#[test]
fn noise_floor_of_decoding() {
    // bursts at or above the Es/N0 given (the ground station): the C++ only printed these; measured 43/44 and 24/44
    for (snr, frac) in [(18.0, 0.9), (15.0, 0.4)] {
        let o = Options {
            snr_db: snr,
            seed: 11,
            cfo_hz: 300.0,
            ..Default::default()
        };
        check(
            &format!("Es/N0 {snr} dB"),
            &trial(o, 1.2, snr, 4096),
            frac,
            2,
        );
    }
}

#[test]
fn frequency_offset() {
    for cfo in [-1500.0, 1500.0] {
        let o = Options {
            snr_db: 25.0,
            cfo_hz: cfo,
            seed: 3,
            ..Default::default()
        };
        check(
            &format!("CFO {cfo} Hz"),
            &trial(o, 1.2, 20.0, 4096),
            0.95,
            0,
        );
    }
}

#[test]
fn clock_offset_and_drift() {
    let o = Options {
        snr_db: 25.0,
        cfo_hz: 800.0,
        drift_hz_s: 150.0,
        clock_ppm: 60.0,
        seed: 5,
        ..Default::default()
    };
    check(
        "drift 150 Hz/s, 60 ppm",
        &trial(o, 1.5, 20.0, 4096),
        0.97,
        0,
    );
}

#[test]
fn adjacent_channel() {
    let o = Options {
        snr_db: 28.0,
        adjacent: true,
        seed: 9,
        ..Default::default()
    };
    check("adjacent station", &trial(o, 1.2, 20.0, 4096), 0.95, 0);
}

#[test]
fn noise_alone_decodes_nothing() {
    let mut rx = Vdl3Rx::new();
    let mut r = crate::common::Rng::new(3);
    let mut out = RxOutput::default();
    for _ in 0..10 {
        let x: Vec<_> = (0..65536)
            .map(|_| rusty_air_sdr_core::Complex32::new(r.gauss() as f32 * 0.05, r.gauss() as f32 * 0.05))
            .collect();
        rx.process(&x, &mut out);
    }
    assert!(out.decodes.is_empty());
    assert!(!rx.status().locked);
    assert!(rx.status().text.starts_with("listening"));
}

#[test]
fn block_sizes_agree() {
    let mut g = Vdl3Gen::new(Options {
        snr_db: 22.0,
        seed: 13,
        ..Default::default()
    });
    let x = samples(&mut g, RATE, 0.5);
    let a = feed(&mut Vdl3Rx::new(), &x, 4096);
    assert!(a.len() >= 20, "{} decodes", a.len());
    assert_eq!(feed(&mut Vdl3Rx::new(), &x, 37), a);
    assert_eq!(feed(&mut Vdl3Rx::new(), &x, 1), a);
}

#[test]
fn bad_input_is_harmless() {
    bad_input(&mut Vdl3Rx::new());
}
