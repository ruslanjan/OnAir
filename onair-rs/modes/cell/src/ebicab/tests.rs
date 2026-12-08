// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::EBICAB_RATE;
use super::rx::EbicabReceiver;
use super::testsig::{EbicabGen, EbicabGenConfig};
use crate::util::testing::{Run, feed, garbage, generate};

fn run(c: EbicabGenConfig, secs: f64, blocks: &[usize]) -> Run {
    let mut g = EbicabGen::new(c);
    let iq = generate(&mut g, (EBICAB_RATE * secs) as usize);
    let mut rx = EbicabReceiver::new(EBICAB_RATE);
    feed(&mut rx, &iq, blocks)
}

fn expect_all(r: &Run, what: &str) {
    for (fmt, bg, pig) in [
        ("long", "1201", "0"),
        ("long", "1201", "1"),
        ("short", "1202", "0"),
    ] {
        assert!(
            r.decodes
                .iter()
                .any(|d| Run::field(d, "format") == Some(fmt)
                    && Run::field(d, "nid_c") == Some("466")
                    && Run::field(d, "nid_bg") == Some(bg)
                    && Run::field(d, "n_pig") == Some(pig)),
            "{what}: {fmt} {bg}/{pig} missing in {:?}",
            r.summaries()
        );
    }
    // every decode is one of the three
    assert!(
        r.decodes
            .iter()
            .all(|d| Run::field(d, "nid_c") == Some("466")),
        "{what}"
    );
}

#[test]
fn clean_and_noisy() {
    let c = EbicabGenConfig::new(EBICAB_RATE);
    expect_all(&run(c.clone(), 0.1, &[4096]), "clean");
    // Eb/N0 14 dB
    expect_all(
        &run(EbicabGenConfig { ebn0_db: 14.0, ..c }, 0.1, &[4096]),
        "14 dB",
    );
}

#[test]
fn offsets_and_inversion() {
    let c = EbicabGenConfig {
        ebn0_db: 16.0,
        cfo_hz: 40e3,
        clock_ppm: 2000.0,
        invert: true,
        seed: 3,
        ..EbicabGenConfig::new(EBICAB_RATE)
    };
    let r = run(c, 0.1, &[4096]);
    expect_all(&r, "offset");
    assert!(
        r.decodes
            .iter()
            .all(|d| Run::field(d, "inverted") == Some("true"))
    );
    let c = EbicabGenConfig {
        ebn0_db: 16.0,
        cfo_hz: -30e3,
        clock_ppm: -3000.0,
        seed: 4,
        ..EbicabGenConfig::new(EBICAB_RATE)
    };
    expect_all(&run(c, 0.1, &[4096]), "offset 2");
}

#[test]
fn block_sizes_same() {
    let c = EbicabGenConfig {
        ebn0_db: 18.0,
        ..EbicabGenConfig::new(EBICAB_RATE)
    };
    let a = run(c.clone(), 0.08, &[4096]).summaries();
    let b = run(c, 0.08, &[1, 37, 4096]).summaries();
    assert_eq!(a, b);
    assert!(!a.is_empty());
}

#[test]
fn random_bursts_listed() {
    let c = EbicabGenConfig {
        telegrams: Vec::new(),
        ..EbicabGenConfig::new(EBICAB_RATE)
    };
    let r = run(c, 0.1, &[4096]);
    assert!(r.decodes.is_empty());
    assert!(r.table("bursts").is_some_and(|t| !t.rows.is_empty()));
}

#[test]
fn no_panic_on_garbage() {
    garbage(&mut EbicabReceiver::new(EBICAB_RATE));
}
