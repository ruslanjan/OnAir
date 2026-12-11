// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::util::Rng;

struct Tx {
    cfo: f64,
    rise_s: f64,
    chirp: f64,
    hum: f64,
    dev: f64,
}

/// An NFM transmitter keyed up after 100 ms of noise (more than 10 % of
/// the capture: the key-up finder compares percentiles), at rate fs.
fn nfm(tx: &Tx, fs: f64, seed: u64) -> Vec<Cf> {
    let mut rng = Rng::new(seed);
    let n = (fs * 0.6) as usize;
    let on = (fs * 0.1) as usize;
    let mut ph = 0.0f64;
    (0..n)
        .map(|i| {
            let t = (i as f64 - on as f64) / fs;
            let amp = if i < on {
                0.0
            } else {
                (t / tx.rise_s).min(1.0)
            };
            let f = tx.cfo
                + tx.chirp * (-t.max(0.0) / 0.003).exp()
                + tx.dev * (2.0 * PI * 1000.0 * t).sin()
                + tx.hum * (2.0 * PI * 50.0 * t).sin();
            ph += 2.0 * PI * f / fs;
            Cf::new((amp * ph.cos()) as f32, (amp * ph.sin()) as f32) + rng.noise(1e-4)
        })
        .collect()
}

#[test]
fn analyse_measures_a_keyed_nfm_carrier() {
    let fs = 48_000.0;
    let tx = Tx {
        cfo: 230.0,
        rise_s: 0.002,
        chirp: 400.0,
        hum: 30.0,
        dev: 1500.0,
    };
    let z = nfm(&tx, fs, 1);
    let f = analyse(&z, fs, &Options::default());
    assert!(f.valid);
    assert!((f.cfo_hz - 230.0).abs() < 2.0, "{}", f.cfo_hz);
    assert!(f.snr_db > 30.0);
    assert!(!f.carrier_only);
    assert!(
        (f.dev_rms_hz - 1500.0 / 2f64.sqrt()).abs() < 150.0,
        "{}",
        f.dev_rms_hz
    );
    assert!(f.transient);
    assert!(f.rise_us > 1000.0 && f.rise_us < 2500.0, "{}", f.rise_us);
    assert!(f.chirp_hz > 50.0, "{}", f.chirp_hz);
    assert!(f.hum[0] > 10.0, "{:?}", f.hum);
}

#[test]
fn same_transmitter_matches_better() {
    let fs = 48_000.0;
    let a = Tx {
        cfo: 230.0,
        rise_s: 0.002,
        chirp: 400.0,
        hum: 0.0,
        dev: 1500.0,
    };
    let b = Tx {
        cfo: -410.0,
        rise_s: 0.0004,
        chirp: -100.0,
        hum: 0.0,
        dev: 2500.0,
    };
    let fa1 = analyse(&nfm(&a, fs, 1), fs, &Options::default());
    let fa2 = analyse(&nfm(&a, fs, 2), fs, &Options::default());
    let fb = analyse(&nfm(&b, fs, 3), fs, &Options::default());
    let mo = MatchOptions::default();
    let same = compare(&fa1, &fa2, &mo).score;
    let other = compare(&fa1, &fb, &mo).score;
    assert!(same > 60.0 && other < 10.0, "{same} {other}");
    let mut lib = Library::default();
    lib.add("A", &fa1, "");
    lib.add("B", &fb, "");
    let r = lib.rank(&fa2, &mo);
    assert_eq!(lib.items[r[0].0].name, "A");
    let back = Library::from_json(&lib.to_json()).unwrap();
    assert_eq!(back.items.len(), 2);
    assert!(lib.remove(0) && !lib.remove(5));
}

#[test]
fn channel_and_clip_path() {
    // The carrier 100 kHz from the centre of a 1 Msps clip.
    let fs = 1e6;
    let tx = Tx {
        cfo: 0.0,
        rise_s: 0.002,
        chirp: 0.0,
        hum: 0.0,
        dev: 0.0,
    };
    let base = nfm(&tx, fs, 5);
    let x = crate::util::mix(&base, fs, 100_000.0 + 57.0);
    let f = fingerprint_clip(&x, fs, 100_000.0, &Options::default());
    assert!(f.valid && f.carrier_only, "{f:?}");
    assert!((f.cfo_hz - 57.0).abs() < 2.0, "{}", f.cfo_hz);
    assert!(f.spur_valid);
    let ch = Channel::new(fs, 0.0, Kind::Nfm, 0.0);
    assert_eq!(ch.decimation(), 20);
    assert!(ch.noise_lag1() > 0.0 && ch.noise_lag1() < 1.0);
}

#[test]
fn wfm_pilot() {
    let fs = 240_000.0;
    let mut ph = 0.0f64;
    let mut rng = Rng::new(9);
    let x: Vec<Cf> = (0..(fs * 0.5) as usize)
        .map(|i| {
            let t = i as f64 / fs;
            let f =
                7_000.0 * (2.0 * PI * 19_000.3 * t).sin() + 20_000.0 * (2.0 * PI * 700.0 * t).sin();
            ph += 2.0 * PI * f / fs;
            Cf::new(ph.cos() as f32, ph.sin() as f32) + rng.noise(1e-4)
        })
        .collect();
    let f = analyse(
        &x,
        fs,
        &Options {
            kind: Kind::Wfm,
            ..Default::default()
        },
    );
    assert!(f.pilot, "{f:?}");
    assert!(
        (f.pilot_dev_hz - 7000.0).abs() < 300.0,
        "{}",
        f.pilot_dev_hz
    );
    assert!((f.pilot_err_hz - 0.3).abs() < 0.1, "{}", f.pilot_err_hz);
}

#[test]
fn bad_input() {
    assert!(!analyse(&[], 48_000.0, &Options::default()).valid);
    let nan = vec![Cf::new(f32::NAN, 0.0); 10_000];
    assert!(!analyse(&nan, 48_000.0, &Options::default()).valid);
    let mut ch = Channel::new(f64::NAN, 0.0, Kind::Am, 0.0);
    let mut out = Vec::new();
    ch.push(&nan, &mut out);
    assert!(out.iter().all(|v| v.re.is_finite()));
    let mut w = WidePsd::new(1e6, 0.5);
    w.add(&nan);
    let mut f = Features::default();
    w.spurs(0.0, 1e3, &mut f);
    assert!(compare(&f, &f, &MatchOptions::default()).score == 0.0);
}
