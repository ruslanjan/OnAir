// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::phy::{FS, basic_midamble, midamble, sync_dl};
use super::rx::TdscdmaReceiver;
use super::testsig::{TdscdmaGen, test_cells};
use crate::util::testing::{Run, feed, field, garbage, generate};

/// Two scans: 80 ms + the skip + 80 ms.
const SPAN: usize = (FS * 0.6) as usize;

fn run(cfo: f64, snr: f64, ppm: f64, blocks: &[usize]) -> Run {
    let mut g = TdscdmaGen::new(&test_cells(), cfo, snr, ppm, 3);
    let x = generate(&mut g, SPAN);
    let mut rx = TdscdmaReceiver::new();
    feed(&mut rx, &x, blocks)
}

fn cell(r: &Run, sync_dl: &str) -> Option<String> {
    r.decodes
        .iter()
        .rev()
        .find(|d| field(d, "sync_dl") == Some(sync_dl))
        .and_then(|d| field(d, "cell_parameter").map(String::from))
}

fn check(r: &Run, what: &str) {
    assert_eq!(
        cell(r, "9").as_deref(),
        Some("37"),
        "{what}: {:?}",
        r.summaries()
    );
    assert_eq!(
        cell(r, "22").as_deref(),
        Some("90"),
        "{what}: {:?}",
        r.summaries()
    );
    let t = r.table("tdscdma_cells").unwrap();
    assert_eq!(t.rows[0][0], "9", "{what}");
}

#[test]
fn codes() {
    // the midamble shifts are cyclic shifts of the basic code by W = 16 chips
    let m = basic_midamble(37);
    let m1 = midamble(37, 1, 8);
    assert_eq!(m1[0], m[7 * 16]);
    assert_eq!(m1[20], m[(7 * 16 + 20) % 128]);
    let c = |a: &[rusty_air_sdr_core::Complex32], b: &[rusty_air_sdr_core::Complex32]| {
        a.iter()
            .zip(b)
            .map(|(x, y)| x * y.conj())
            .sum::<rusty_air_sdr_core::Complex32>()
            .norm()
    };
    let s0 = sync_dl(0);
    assert!((c(&s0, &s0) - 64.0).abs() < 1e-3);
    for k in 1..32 {
        assert!(c(&s0, &sync_dl(k)) < 32.0);
    }
}

#[test]
fn finds_cells() {
    check(&run(0.0, 10.0, 0.0, &[8192]), "clean");
}

#[test]
fn offsets_and_noise() {
    check(&run(2500.0, 0.0, 0.0, &[8192]), "+2.5 kHz, 0 dB");
    check(&run(-1200.0, 3.0, 2.0, &[8192]), "-1.2 kHz, 2 ppm");
    // the stronger cell alone down to -5 dB over the whole band
    let r = run(1000.0, -5.0, 0.0, &[8192]);
    assert_eq!(cell(&r, "9").as_deref(), Some("37"), "{:?}", r.summaries());
    let r = run(800.0, 0.0, 0.0, &[8192]);
    let d = r
        .decodes
        .iter()
        .rev()
        .find(|d| field(d, "sync_dl") == Some("9"))
        .unwrap();
    let cfo: f64 = field(d, "cfo_hz").unwrap().parse().unwrap();
    assert!((cfo - 800.0).abs() < 100.0, "{cfo}");
}

#[test]
fn block_sizes_agree() {
    let a = run(300.0, 6.0, 0.0, &[1]).summaries();
    let b = run(300.0, 6.0, 0.0, &[37]).summaries();
    let c = run(300.0, 6.0, 0.0, &[4096]).summaries();
    assert!(!a.is_empty());
    assert_eq!(a, b);
    assert_eq!(a, c);
}

#[test]
fn garbage_does_not_panic() {
    garbage(&mut TdscdmaReceiver::new(), 300_000);
}

/// cargo test --release -- --ignored --nocapture tds_snr_sweep
#[test]
#[ignore]
fn tds_snr_sweep() {
    for snr in [-9.0, -6.0, -4.0, -2.0, 0.0] {
        let r = run(1000.0, snr, 0.0, &[8192]);
        println!(
            "{snr} dB: {:?} {:?} {:?}",
            cell(&r, "9"),
            cell(&r, "22"),
            r.summaries()
        );
    }
}
