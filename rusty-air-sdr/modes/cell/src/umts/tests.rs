// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::UMTS_RATE;
use super::rx::UmtsReceiver;
use super::testsig::{UmtsGen, test_cells};
use crate::util::testing::{Run, feed, garbage, generate};

fn run(snr: f64, cfo: f64, ppm: f64, blocks: &[usize]) -> Run {
    let mut g = UmtsGen::new(&test_cells(cfo), UMTS_RATE, snr, ppm, 3);
    let iq = generate(&mut g, (UMTS_RATE * 0.085) as usize);
    let mut rx = UmtsReceiver::new();
    feed(&mut rx, &iq, blocks)
}

fn expect(r: &Run, what: &str) {
    let t = r.table("umts_cells").expect("table");
    for (psc, id) in [("17", "1193046"), ("280", "2311527")] {
        let row = t.rows.iter().find(|row| row[0] == psc);
        assert!(row.is_some(), "{what}: PSC {psc} missing: {:?}", t.rows);
        let row = row.unwrap();
        assert_eq!(row[5], "001-01", "{what}: PLMN of {psc}: {row:?}");
        assert_eq!(row[6], id, "{what}: cell id of {psc}: {row:?}");
    }
    assert_eq!(t.rows.len(), 2, "{what}: {:?}", t.rows);
}

#[test]
fn clean_and_noisy() {
    expect(&run(99.0, 0.0, 0.0, &[65536]), "clean");
    // 0 dB SNR over the 7.68 MHz band
    expect(&run(0.0, 0.0, 0.0, &[65536]), "0 dB");
}

#[test]
fn offsets() {
    // 4 kHz carrier offset and a 20 ppm sample clock error at 3 dB
    expect(&run(3.0, 4000.0, 20.0, &[65536]), "offset");
    expect(&run(3.0, -5000.0, -15.0, &[65536]), "offset 2");
}

#[test]
fn carrier_beside_the_dial() {
    // the dial 100 kHz below and 180 kHz above the carrier: far outside the +-7.5 kHz of the cell search
    expect(&run(3.0, 100e3, 0.0, &[65536]), "100 kHz");
    let r = run(3.0, -180e3, 5.0, &[65536]);
    expect(&r, "-180 kHz");
    let t = r.table("umts_cells").unwrap();
    let cfo: f64 = t.rows.iter().find(|row| row[0] == "17").unwrap()[4]
        .parse()
        .unwrap();
    assert!((cfo + 180e3).abs() < 500.0, "offset {cfo}");
}

#[test]
fn block_sizes_same() {
    let a = run(5.0, 1000.0, 0.0, &[65536]).summaries();
    let b = run(5.0, 1000.0, 0.0, &[1, 37, 4096]).summaries();
    assert_eq!(a, b);
    assert!(!a.is_empty());
}

#[test]
fn no_panic_on_garbage() {
    garbage(&mut UmtsReceiver::new());
}
