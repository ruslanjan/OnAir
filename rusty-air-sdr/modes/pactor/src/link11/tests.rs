// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::testutil::{abuse, feed, samples};

fn sig(fast: bool, snr: f64, cfo: f64, ppm: f64) -> Vec<Complex32> {
    let opt = LoopOpt {
        snr_db: Some(snr),
        cfo_hz: cfo,
        ppm,
        ..default_opt()
    };
    let cfg = Link11GenCfg {
        fast,
        ..Link11GenCfg::default()
    };
    let mut g = Link11Gen::new(&cfg, &opt);
    let f = if fast { FAST_F } else { SLOW_F } as usize;
    let one = (0.2 * FS) as usize + 66 * f;
    samples(&mut g, 2 * one + (0.5 * FS) as usize)
}

fn check(x: &[Complex32], fast: bool, cfo: f64, max_bad: usize, what: &str) -> Vec<String> {
    let mut rx = Link11Receiver::new();
    let r = feed(&mut rx, x, 4096);
    assert_eq!(r.decodes.len(), 2, "{what}: {:?}", r.decodes);
    let want: Vec<String> = test_frames().iter().map(phase_row).collect();
    for d in &r.decodes {
        let get = |k: &str| d.fields.iter().find(|(a, _)| a == k).unwrap().1.clone();
        assert_eq!(get("data_frames"), "60", "{what}");
        assert_eq!(get("frame_rate").starts_with("fast"), fast, "{what}");
        let dop: f64 = get("doppler_hz").parse().unwrap();
        assert!((dop - cfo).abs() < 3.0, "{what}: Doppler {dop}");
        let off: f64 = get("phase_offset_deg").parse().unwrap();
        assert!((off - 45.0).abs() <= 3.0, "{what}: offset {off}");
        let got = get("phases");
        let bad = got
            .split(' ')
            .zip(&want)
            .flat_map(|(a, b)| a.bytes().zip(b.bytes()))
            .filter(|(a, b)| a != b)
            .count();
        assert!(bad <= max_bad, "{what}: {bad} wrong phase changes");
    }
    r.decodes.iter().map(|d| d.summary.clone()).collect()
}

#[test]
fn messages_with_noise_and_offsets() {
    // SNR in 3 kHz; the phase changes of 2 x 60 x 15 symbols
    check(&sig(true, 99.0, 0.0, 0.0), true, 0.0, 0, "fast clean");
    check(&sig(true, 10.0, 0.0, 0.0), true, 0.0, 40, "fast 10 dB");
    check(
        &sig(true, 10.0, 30.0, 50.0),
        true,
        30.0,
        40,
        "fast 10 dB +30 Hz",
    );
    check(
        &sig(false, 9.0, -40.0, -50.0),
        false,
        -40.0,
        60,
        "slow 9 dB -40 Hz",
    );
    check(
        &sig(true, 9.0, 40.0, -50.0),
        true,
        40.0,
        60,
        "fast 9 dB +40 Hz",
    );
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let x = sig(true, 15.0, 10.0, 0.0);
    let mut want = None;
    for b in [1usize, 37, 4096] {
        let mut rx = Link11Receiver::new();
        let l: Vec<String> = feed(&mut rx, &x, b)
            .decodes
            .iter()
            .map(|d| format!("{} {:?}", d.summary, d.fields))
            .collect();
        assert_eq!(l.len(), 2);
        match &want {
            None => want = Some(l),
            Some(w) => assert_eq!(w, &l, "block {b}"),
        }
    }
}

#[test]
fn noise_and_garbage_do_not_panic() {
    abuse(&mut Link11Receiver::new(), FS);
    let mut rng = rusty_air_sdr_mode_hfutil::common::Rng::new(3);
    let noise: Vec<Complex32> = (0..(FS * 5.0) as usize)
        .map(|_| Complex32::new(rng.gauss() as f32, rng.gauss() as f32))
        .collect();
    assert!(
        feed(&mut Link11Receiver::new(), &noise, 4096)
            .decodes
            .is_empty()
    );
}

#[test]
fn a_receiver_tuned_beside_the_dial_frequency() {
    // tuned to the middle of the signal (as the off-air recording of the Signal Identification Wiki is), and above it
    for (cfo, snr, bad) in [
        (-1749.0, 99.0, 0),
        (-1749.0, 10.0, 40),
        (1310.0, 10.0, 40),
        (-3300.0, 10.0, 40),
        (95.0, 10.0, 40),
    ] {
        for fast in [true, false] {
            let s = check(
                &sig(fast, snr, cfo, 0.0),
                fast,
                cfo,
                bad,
                &format!("{cfo} Hz at {snr} dB, fast {fast}"),
            );
            assert!(s[0].contains("from the dial frequency"), "{}", s[0]);
        }
    }
}
