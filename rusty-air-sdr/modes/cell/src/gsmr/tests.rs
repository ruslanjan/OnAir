// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::rx::GsmrReceiver;
use super::testsig::{GsmrGen, TEST_CENTRE_HZ, test_cells};
use crate::util::testing::{Run, feed, garbage, generate};
use rusty_air_sdr_core::Receiver;

// a narrower capture than the mode's default keeps the tests fast; both test cells fit in 2.4 Msps
const RATE: f64 = 2.4e6;

fn run(snr: f64, cfo: f64, ppm: f64, blocks: &[usize]) -> Run {
    let mut g = GsmrGen::new(test_cells(), RATE, snr, cfo, ppm, 5);
    let iq = generate(&mut g, (RATE * 2.25) as usize);
    let mut rx = GsmrReceiver::new(RATE);
    rx.set_tuning(TEST_CENTRE_HZ, 0.0);
    feed(&mut rx, &iq, blocks)
}

fn expect(r: &Run, what: &str) {
    let t = r.table("gsm_cells").expect("table");
    for (arfcn, bsic, cell) in [("960", "1-2", "12001"), ("968", "1-5", "12002")] {
        let row = t.rows.iter().find(|row| row[0] == arfcn);
        assert!(row.is_some(), "{what}: ARFCN {arfcn} missing: {:?}", t.rows);
        let row = row.unwrap();
        assert_eq!(row[3], bsic, "{what}: {row:?}");
        assert_eq!(row[4], "001-01", "{what}: {row:?}");
        assert_eq!(row[6], "4711", "{what}: {row:?}");
        assert_eq!(row[7], cell, "{what}: {row:?}");
        assert!(
            row[11].contains("SI1") && row[11].contains("SI2") && row[11].contains("SI4"),
            "{what}: {row:?}"
        );
        assert!(
            row[12].contains(&format!("{}", arfcn.parse::<u32>().unwrap() - 2)),
            "{what}: {row:?}"
        );
    }
    assert_eq!(t.rows.len(), 2, "{what}: {:?}", t.rows);
    let d = &r.decodes;
    assert!(
        d.iter().any(|d| Run::field(d, "cell_id") == Some("12001")),
        "{what}: {:?}",
        r.summaries()
    );
}

#[test]
fn clean_and_noisy() {
    expect(&run(99.0, 0.0, 0.0, &[65536]), "clean");
    // 12 dB in 200 kHz for the stronger cell (the weaker is 2.7 dB below)
    expect(&run(12.0, 0.0, 0.0, &[65536]), "12 dB");
}

#[test]
fn offsets() {
    // 3 kHz offset and a 2 ppm clock error at 15 dB
    expect(&run(15.0, 3000.0, 2.0, &[65536]), "offset");
}

#[test]
fn block_sizes_same() {
    let a = run(20.0, -1500.0, 0.0, &[65536]).summaries();
    let b = run(20.0, -1500.0, 0.0, &[1, 37, 4096]).summaries();
    assert_eq!(a, b);
    assert!(!a.is_empty());
}

#[test]
fn no_panic_on_garbage() {
    garbage(&mut GsmrReceiver::new(RATE));
}
