// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Multitone tests: the tone sequence and the FSK burst through noise with a frequency and clock error, audio FFSK, block sizes, bad input.
//! SNR: carrier power over the noise in 20 kHz, as the C++ test signal states it.

use super::ID;
use super::rx::{MultitoneReceiver, RATE};
use super::signal::{Content, GenOptions, MultitoneGen};
use crate::testutil::{field, junk, noise, run};
use rusty_air_sdr_core::Decode;

fn go(opt: GenOptions, snr: f64, block: usize, seconds: f64) -> Vec<Decode> {
    let mut g = MultitoneGen::new(ID, opt);
    let mut rx = MultitoneReceiver::new(ID);
    let n = if snr > 90.0 {
        0.0
    } else {
        noise(MultitoneGen::power(), snr, RATE, 20_000.0)
    };
    run(&mut g, &mut rx, RATE, seconds, n, block, 3)
}

fn tones_ok(d: &Decode) {
    assert_eq!(field(d, "kind"), Some("tone sequence"), "{d:?}");
    let t = field(d, "tones").unwrap_or("");
    let hz: Vec<f64> = t
        .split("; ")
        .filter_map(|x| x.split(' ').next()?.parse().ok())
        .collect();
    assert_eq!(hz.len(), 3, "{t}");
    for (got, want) in hz.iter().zip([238.3, 474.6, 1000.0]) {
        assert!((got - want).abs() < 3.0, "{t}");
    }
}

fn data_ok(d: &Decode) {
    assert_eq!(field(d, "kind"), Some("FSK data"), "{d:?}");
    assert_eq!(field(d, "nearest standard baud"), Some("1200"), "{d:?}");
    assert_eq!(field(d, "best run"), Some("11"), "{d:?}");
    assert_eq!(field(d, "valid words"), Some("11"), "{d:?}");
}

#[test]
fn tones_and_data_in_noise_with_offset_and_clock_error() {
    for (cfo, ppm, inv) in [
        (0.0, 0.0, false),
        (1500.0, 300.0, false),
        (-1500.0, -300.0, true),
    ] {
        let opt = GenOptions {
            cfo_hz: cfo,
            ppm,
            invert: inv,
            ..Default::default()
        };
        // 15 dB in 20 kHz
        let d = go(opt, 15.0, 4096, 20.0);
        assert_eq!(d.len(), 4, "{d:#?}");
        tones_ok(&d[0]);
        data_ok(&d[1]);
        tones_ok(&d[2]);
        data_ok(&d[3]);
    }
}

#[test]
fn audio_ffsk() {
    let opt = GenOptions {
        content: Content::Ffsk,
        cfo_hz: 700.0,
        ..Default::default()
    };
    let d = go(opt, 20.0, 4096, 10.0);
    assert_eq!(d.len(), 1, "{d:#?}");
    assert_eq!(field(&d[0], "kind"), Some("FFSK data"), "{d:?}");
    let c: usize = field(&d[0], "0x605A count")
        .and_then(|x| x.parse().ok())
        .unwrap_or(0);
    assert!(c >= 2, "{d:?}");
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let s = |d: Vec<Decode>| d.into_iter().map(|x| x.summary).collect::<Vec<_>>();
    let a = s(go(GenOptions::default(), 20.0, 4096, 10.0));
    assert_eq!(a.len(), 2);
    assert_eq!(a, s(go(GenOptions::default(), 20.0, 37, 10.0)));
    assert_eq!(a, s(go(GenOptions::default(), 20.0, 1, 10.0)));
}

#[test]
fn bad_input_and_silence() {
    let mut rx = MultitoneReceiver::new(ID);
    junk(&mut rx);
    let d = go(
        GenOptions {
            content: Content::Nothing,
            ..Default::default()
        },
        0.0,
        4096,
        10.0,
    );
    assert!(d.is_empty(), "{d:?}");
}
