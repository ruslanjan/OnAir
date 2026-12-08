// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::modem::WORK;
use super::rx::LbjReceiver;
use super::testsig::{LbjGen, TEST_MESSAGES};
use crate::util::testing::{Run, feed, garbage, generate};

fn run(snr: f64, cfo: f64, clock: f64, inv: bool, blocks: &[usize]) -> Run {
    let mut g = LbjGen::new(WORK * clock, snr, cfo, inv, 7);
    let iq = generate(&mut g, (WORK * 6.6) as usize);
    let mut rx = LbjReceiver::new();
    feed(&mut rx, &iq, blocks)
}

fn expect_all(r: &Run, what: &str) {
    for m in TEST_MESSAGES {
        let km = format!("{:.1}", m.2 as f64 / 10.0);
        assert!(
            r.decodes.iter().any(|d| Run::field(d, "train") == Some(m.0)
                && Run::field(d, "km") == Some(km.as_str())
                && Run::field(d, "speed_kmh") == Some(m.1.to_string().as_str())
                && Run::field(d, "direction") == Some(m.3)),
            "{what}: {} missing in {:?}",
            m.0,
            r.summaries()
        );
    }
    assert!(
        r.decodes.len() <= TEST_MESSAGES.len() + 1,
        "{what}: {:?}",
        r.summaries()
    );
}

#[test]
fn clean_and_noisy() {
    expect_all(&run(99.0, 0.0, 1.0, false, &[4096]), "clean");
    // 12 dB carrier-to-noise in 25 kHz
    expect_all(&run(12.0, 0.0, 1.0, false, &[4096]), "12 dB");
}

#[test]
fn offsets_and_polarity() {
    // 1.5 kHz carrier offset, bit clock 200 ppm fast, reversed polarity, 15 dB
    expect_all(&run(15.0, 1500.0, 1.0002, true, &[4096]), "offset");
    expect_all(&run(15.0, -2000.0, 0.9998, false, &[4096]), "offset 2");
}

#[test]
fn block_sizes_same() {
    let a = run(20.0, 300.0, 1.0, false, &[4096]).summaries();
    let b = run(20.0, 300.0, 1.0, false, &[1, 37, 4096]).summaries();
    assert_eq!(a, b);
    assert_eq!(a.len(), TEST_MESSAGES.len());
}

#[test]
fn no_panic_on_garbage() {
    garbage(&mut LbjReceiver::new());
}
