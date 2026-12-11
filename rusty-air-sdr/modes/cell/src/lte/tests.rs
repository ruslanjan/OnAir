// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::LTE_RATE;
use super::rx::LteReceiver;
use super::testsig::{LteGen, Placed, default_scene, test_cell};
use crate::util::testing::{Run, feed, garbage, generate};
use rusty_air_sdr_core::{Decode, Receiver};

fn run(cells: Vec<Placed>, snr: f64, cfo: f64, ppm: f64, blocks: &[usize], seed: u64) -> Run {
    let mut g = LteGen::new(cells, LTE_RATE, snr, cfo, ppm, seed);
    let iq = generate(&mut g, (LTE_RATE * 0.052) as usize);
    let mut rx = LteReceiver::new(LTE_RATE);
    rx.set_tuning(1842.5e6, 0.0);
    feed(&mut rx, &iq, blocks)
}

fn f<'a>(d: &'a Decode, k: &str) -> &'a str {
    Run::field(d, k).unwrap_or("")
}

fn sib1_of(r: &Run, pci: usize) -> &Decode {
    let p = pci.to_string();
    r.decodes
        .iter()
        .find(|d| f(d, "pci") == p && !f(d, "tac").is_empty())
        .unwrap_or_else(|| panic!("no SIB1 of PCI {pci}: {:?}", r.summaries()))
}

fn one(pci: usize, n_rb: usize, ports: usize, id: u32) -> Vec<Placed> {
    vec![Placed {
        cfg: test_cell(pci, n_rb, ports, id),
        off_hz: 0.0,
        delay_sec: 0.0013,
        gain_db: 0.0,
    }]
}

fn check(d: &Decode, n_rb: &str, ports: &str, id: u32) {
    assert_eq!(
        (
            f(d, "bandwidth_rb"),
            f(d, "ports"),
            f(d, "plmn"),
            f(d, "tac"),
            f(d, "band")
        ),
        (n_rb, ports, "001-01", "4660", "3")
    );
    assert_eq!(f(d, "cell_identity"), id.to_string());
    assert!(["100", "101"].contains(&f(d, "sfn")), "sfn {}", f(d, "sfn"));
}

#[test]
fn clean_and_noisy() {
    // 10 MHz, 2 ports: clean and at 3 dB SNR inside the carrier; 1.4 MHz, 1 port at 3 dB
    for snr in [99.0, 3.0] {
        let r = run(one(101, 50, 2, 0x1A2B301), snr, 0.0, 0.0, &[65536], 1);
        check(sib1_of(&r, 101), "50", "2", 0x1A2B301);
        assert_eq!(
            r.table("lte_cells").unwrap().rows.len(),
            1,
            "{:?}",
            r.summaries()
        );
    }
    let r = run(one(7, 6, 1, 0x77701), 3.0, 0.0, 0.0, &[65536], 2);
    check(sib1_of(&r, 7), "6", "1", 0x77701);
}

#[test]
fn offsets() {
    // +-9 kHz carrier offset and +-10 ppm clock at 6 dB, the 5 MHz 4-port cell
    for (cfo, ppm) in [(9e3, 10.0), (-9e3, -10.0)] {
        let r = run(one(302, 25, 4, 0x1A2B402), 6.0, cfo, ppm, &[65536], 3);
        let d = sib1_of(&r, 302);
        check(d, "25", "4", 0x1A2B402);
        let c: f64 = f(d, "cfo_hz").parse().unwrap();
        assert!((c - cfo).abs() < 300.0, "cfo {c}");
    }
}

#[test]
fn two_cells() {
    // the default scene: a second, 6 dB weaker cell 2.3 ms later on the same carrier, 15 dB SNR
    let r = run(default_scene(), 15.0, 2e3, 0.0, &[65536], 4);
    check(sib1_of(&r, 101), "50", "2", 0x1A2B301);
    let d = r
        .decodes
        .iter()
        .find(|d| f(d, "pci") == "302" && !f(d, "ports").is_empty())
        .unwrap_or_else(|| panic!("{:?}", r.summaries()));
    assert_eq!((f(d, "bandwidth_rb"), f(d, "ports")), ("25", "4"));
}

#[test]
fn noise_gives_nothing() {
    let mut g = LteGen::new(Vec::new(), LTE_RATE, 0.0, 0.0, 0.0, 9);
    let iq = generate(&mut g, (LTE_RATE * 0.052) as usize);
    let r = feed(&mut LteReceiver::new(LTE_RATE), &iq, &[65536]);
    assert!(r.decodes.is_empty(), "{:?}", r.summaries());
}

#[test]
fn block_sizes_same() {
    let a = run(one(101, 50, 2, 1), 10.0, 1e3, 0.0, &[65536], 5).summaries();
    let b = run(one(101, 50, 2, 1), 10.0, 1e3, 0.0, &[1, 37, 4096], 5).summaries();
    assert_eq!(a, b);
    assert!(!a.is_empty());
}

#[test]
fn no_panic_on_garbage() {
    garbage(&mut LteReceiver::new(LTE_RATE));
}
