// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::frame::WIDTHS;
use super::live::KaftRx;
use super::rx::INPUT_RATE;
use super::signal::{DEMO_NAME, Sender};
use crate::testutil::{add_noise, burst_power, clock, garbage, run, shift, summaries};
use rusty_air_sdr_core::Complex32;

/// One pass of a file at Es/N0 `snr` (noise measured in the symbol rate), with a carrier offset and a clock offset.
fn signal(tx: &mut Sender, snr: f64, hz: f64, ppm: f64, seed: u64) -> Vec<Complex32> {
    let mut x = tx.pass();
    let ps = burst_power(&x);
    if ppm != 0.0 {
        x = clock(&x, ppm);
    }
    shift(&mut x, hz, INPUT_RATE);
    add_noise(&mut x, ps, snr, WIDTHS[tx.width].sym_rate, INPUT_RATE, seed);
    x
}

fn file(n: usize) -> Vec<u8> {
    (0..n).map(|i| (i * 7 + i / 251) as u8).collect()
}

#[test]
fn demo_with_offsets() {
    let x = signal(&mut Sender::demo(), 4.0, 3_500.0, 20.0, 1);
    let d = run(&mut KaftRx::new(), &x, 65536);
    assert_eq!(d.len(), 1, "{:?}", summaries(&d));
    assert!(d[0].summary.contains(DEMO_NAME), "{}", d[0].summary);
    assert!(
        d[0].fields
            .iter()
            .any(|(k, v)| k == "text" && v.starts_with("RustyAirSDR KAFT demo file."))
    );
}

#[test]
fn same_decodes_in_any_block_size() {
    let x = signal(&mut Sender::demo(), 8.0, -2_000.0, 0.0, 2);
    let want = summaries(&run(&mut KaftRx::new(), &x, 4096));
    assert_eq!(want.len(), 1);
    for b in [1, 37] {
        assert_eq!(
            summaries(&run(&mut KaftRx::new(), &x, b)),
            want,
            "block {b}"
        );
    }
}

#[test]
fn wide_and_multi_frame() {
    // 1 MHz with 16-QAM (several frames in a burst) and 500 kHz with 64-QAM
    for (w, p, snr, n) in [(0usize, 4usize, 14.0, 20_000usize), (1, 5, 20.0, 9_000)] {
        let data = file(n);
        let mut tx = Sender::new("data.bin", &data, "LY1KA", p, w, 77);
        let x = signal(
            &mut tx,
            snr,
            -15_000.0 / (w as f64 + 1.0),
            0.0,
            3 + w as u64,
        );
        let d = run(&mut KaftRx::new(), &x, 100_000);
        assert_eq!(d.len(), 1, "width {w} P{p}: {:?}", summaries(&d));
        assert!(
            d[0].summary.contains(&format!("data.bin ({n} bytes)")),
            "{}",
            d[0].summary
        );
    }
}

#[test]
fn second_pass_fills_gaps_and_repeat_is_ignored() {
    // the first pass is too weak for every block, the second completes the file, the third is the same file again
    let data = file(6_000);
    let mut tx = Sender::new("x.bin", &data, "ONAIR", 2, 2, 9);
    let mut x = signal(&mut tx, 1.5, 3_000.0, 0.0, 11);
    x.extend(signal(&mut tx, 6.0, 3_000.0, 0.0, 12));
    x.extend(signal(&mut tx, 6.0, 3_000.0, 0.0, 13));
    let d = run(&mut KaftRx::new(), &x, 50_000);
    assert_eq!(d.len(), 1, "{:?}", summaries(&d));
}

#[test]
fn noise_only_and_garbage() {
    let mut x = vec![Complex32::new(0.0, 0.0); INPUT_RATE as usize];
    add_noise(&mut x, 1.0, 0.0, INPUT_RATE, INPUT_RATE, 5);
    assert!(run(&mut KaftRx::new(), &x, 8192).is_empty());
    garbage(&mut KaftRx::new(), INPUT_RATE);
}

/// Lowest Es/N0 that still gives the demo file, per profile (cargo test --release -- --ignored thresholds --nocapture).
#[test]
#[ignore]
fn thresholds() {
    for p in 0..10 {
        let mut lo = None;
        for step in 0..24 {
            let snr = (super::frame::PROFILES[p].req_esn0_db - 4.0).round() + 0.5 * f64::from(step);
            let ok = (0..3).all(|s| {
                let mut tx = Sender::new("t.bin", &file(3000), "ONAIR", p, 2, 1);
                let x = signal(&mut tx, snr, 1_000.0, 0.0, 100 + s);
                run(&mut KaftRx::new(), &x, 65536).len() == 1
            });
            if ok {
                lo = Some(snr);
                break;
            }
        }
        println!("P{p}: {lo:?} dB");
    }
}
