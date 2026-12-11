// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! FLEX tests: every speed through noise, with a frequency and a clock error, inverted FM, block sizes, bad input. SNR: carrier power over
//! the noise in 25 kHz (the channel).

use super::ID;
use super::rx::FlexReceiver;
use super::signal::{FlexGen, GenOptions, PageKind, SPEED_IDS, speed_name, test_pages};
use crate::testutil::{field, junk, noise, run};
use rusty_air_sdr_core::Decode;

const RATE: f64 = 48_000.0;

fn go(opt: GenOptions, snr: f64, block: usize, seconds: f64) -> Vec<Decode> {
    let mut g = FlexGen::new(ID, opt);
    let mut rx = FlexReceiver::new(ID);
    let n = if snr > 90.0 {
        0.0
    } else {
        noise(FlexGen::power(), snr, RATE, 25_000.0)
    };
    run(&mut g, &mut rx, RATE, seconds, n, block, 21)
}

fn expected(speed: i32) -> Vec<String> {
    let mut v: Vec<(usize, String)> = Vec::new();
    let nph = super::signal::phases(speed);
    for (k, p) in test_pages(speed).iter().enumerate() {
        let s = match p.kind {
            PageKind::Tone => format!("FLEX {} {} tone", speed_name(speed), p.cap),
            PageKind::Numeric => {
                format!("FLEX {} {} numeric: {}", speed_name(speed), p.cap, p.text)
            }
            PageKind::Alpha => format!("FLEX {} {} alpha: {}", speed_name(speed), p.cap, p.text),
        };
        v.push((k % nph, s));
    }
    // the receiver reports phase by phase
    v.sort_by_key(|x| x.0);
    v.into_iter().map(|x| x.1).collect()
}

/// One frame of each speed in `speeds`, `copies` times: every page exactly, nothing damaged, nothing else.
fn check(d: &[Decode], speeds: &[i32], copies: usize) {
    let mut want = Vec::new();
    for _ in 0..copies {
        for &s in speeds {
            want.extend(expected(s));
        }
    }
    let got: Vec<String> = d.iter().map(|x| x.summary.clone()).collect();
    assert_eq!(got, want);
    assert!(d.iter().all(|x| field(x, "damaged") == Some("false")));
}

fn seconds(speeds: &[i32], copies: usize) -> f64 {
    // a frame is 1.89 s plus the 0.5 s gap; a little extra for the last one to be read
    copies as f64 * speeds.len() as f64 * 2.39 + 0.3
}

#[test]
fn clean_all_speeds() {
    let s = SPEED_IDS.to_vec();
    let d = go(GenOptions::default(), 100.0, 4096, seconds(&s, 2));
    check(&d, &s, 2);
    assert_eq!(field(&d[0], "frame"), Some("3"));
}

#[test]
fn clean_signal_loses_no_code_words() {
    // the words after the messages are fill, not counted
    let s = SPEED_IDS.to_vec();
    let mut g = FlexGen::new(ID, GenOptions::default());
    let mut rx = FlexReceiver::new(ID);
    run(&mut g, &mut rx, RATE, seconds(&s, 1), 0.0, 4096, 21);
    let t = rusty_air_sdr_core::Receiver::status(&rx).text;
    assert!(t.ends_with("0 repaired, 0 lost"), "{t}");
}

#[test]
fn two_level_in_noise_with_offset_and_clock_error() {
    // 6 dB in 25 kHz (all pages still pass at 2 dB)
    let s = vec![3, 4];
    let opt = GenOptions {
        speeds: s.clone(),
        cfo_hz: 1200.0,
        ppm: 150.0,
        invert: false,
    };
    check(&go(opt, 6.0, 4096, seconds(&s, 2)), &s, 2);
    let opt = GenOptions {
        speeds: s.clone(),
        cfo_hz: -1200.0,
        ppm: -150.0,
        invert: true,
    };
    check(&go(opt, 6.0, 4096, seconds(&s, 2)), &s, 2);
}

#[test]
fn four_level_in_noise_with_offset_and_clock_error() {
    // 8 dB in 25 kHz (all pages still pass at 4 dB)
    let s = vec![5, 6];
    let opt = GenOptions {
        speeds: s.clone(),
        cfo_hz: 800.0,
        ppm: 100.0,
        invert: false,
    };
    check(&go(opt, 8.0, 4096, seconds(&s, 2)), &s, 2);
    let opt = GenOptions {
        speeds: s.clone(),
        cfo_hz: -800.0,
        ppm: -100.0,
        invert: true,
    };
    check(&go(opt, 8.0, 4096, seconds(&s, 2)), &s, 2);
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let s = vec![4, 6];
    let opt = || GenOptions {
        speeds: s.clone(),
        ..Default::default()
    };
    let sec = seconds(&s, 1);
    let a: Vec<String> = go(opt(), 25.0, 4096, sec)
        .into_iter()
        .map(|d| d.summary)
        .collect();
    let b: Vec<String> = go(opt(), 25.0, 37, sec)
        .into_iter()
        .map(|d| d.summary)
        .collect();
    let c: Vec<String> = go(opt(), 25.0, 1, sec)
        .into_iter()
        .map(|d| d.summary)
        .collect();
    assert_eq!(a.len(), 10);
    assert_eq!(a, b);
    assert_eq!(a, c);
}

#[test]
fn bad_input_and_pure_noise() {
    let mut rx = FlexReceiver::new(ID);
    junk(&mut rx);
    let d = go(GenOptions::default(), -10.0, 4096, 10.0);
    assert!(d.is_empty(), "{d:?}");
}
