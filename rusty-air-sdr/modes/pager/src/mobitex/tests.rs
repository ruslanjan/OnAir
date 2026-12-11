// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! MOBITEX tests: the test signal through noise, with a frequency and clock error, block sizes, bad input. SNR: carrier power over the
//! noise in 8 kHz (the bit rate), as the C++ test signal states it.

use super::ID;
use super::rx::{MobitexReceiver, RATE};
use super::signal::{GenOptions, MobitexGen, TEST_BASE, TEST_SYNC};
use crate::testutil::{field, junk, noise, run};
use rusty_air_sdr_core::Decode;

fn go(opt: GenOptions, snr: f64, block: usize, seconds: f64) -> (Vec<Decode>, MobitexReceiver) {
    let mut g = MobitexGen::new(ID, opt);
    let mut rx = MobitexReceiver::new(ID);
    let n = if snr > 90.0 {
        0.0
    } else {
        noise(MobitexGen::power(), snr, RATE, 8000.0)
    };
    let d = run(&mut g, &mut rx, RATE, seconds, n, block, 9);
    (d, rx)
}

fn all_good(d: &[Decode], frames: usize) {
    assert_eq!(d.len(), frames, "{d:#?}");
    for (i, x) in d.iter().enumerate() {
        // the sync word has no FEC: before it is learned a bit error in it shows
        if i >= 3 {
            assert_eq!(field(x, "sync"), Some(format!("{TEST_SYNC:04X}").as_str()));
        }
        assert_eq!(field(x, "base"), Some(TEST_BASE.to_string().as_str()));
        assert_eq!(field(x, "crc ok"), Some("2"), "{x:?}");
        assert!(x.summary.contains("RustyAirSDR test 1"), "{}", x.summary);
        assert!(x.summary.contains("RustyAirSDR test 2"), "{}", x.summary);
    }
}

#[test]
fn clean_signal_and_sync_learning() {
    let (d, rx) = go(GenOptions::default(), 100.0, 4096, 8.0);
    all_good(&d, 4);
    assert_eq!(field(&d[3], "sync learned"), Some("true"));
    assert!(rx.status().text.contains("A5C3"), "{}", rx.status().text);
}

#[test]
fn noise_offset_and_clock_error() {
    // 12 dB in 8 kHz (Eb/N0 12 dB), 800 Hz off, 100 ppm clock error
    let (d, _) = go(
        GenOptions {
            cfo_hz: 800.0,
            ppm: 100.0,
        },
        12.0,
        4096,
        8.0,
    );
    all_good(&d, 4);
    let (d, _) = go(
        GenOptions {
            cfo_hz: -600.0,
            ppm: -100.0,
        },
        12.0,
        4096,
        8.0,
    );
    all_good(&d, 4);
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let s = |d: Vec<Decode>| d.into_iter().map(|x| x.summary).collect::<Vec<_>>();
    let a = s(go(GenOptions::default(), 15.0, 4096, 4.0).0);
    assert_eq!(a.len(), 2);
    assert_eq!(a, s(go(GenOptions::default(), 15.0, 37, 4.0).0));
    assert_eq!(a, s(go(GenOptions::default(), 15.0, 1, 4.0).0));
}

#[test]
fn bad_input() {
    let mut rx = MobitexReceiver::new(ID);
    junk(&mut rx);
    let (d, _) = go(GenOptions::default(), -5.0, 4096, 4.0);
    assert!(d.is_empty(), "{d:?}");
}
