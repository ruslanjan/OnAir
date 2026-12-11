// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Generator -> noise -> receiver tests of the COSPAS-SARSAT mode.

use super::RATE;
use super::rx::SarsatReceiver;
use super::tx::{GenOptions, SarsatGen};
use rusty_air_sdr_core::{Complex32, Decode, Generator, ModeId, Receiver, RxOutput};

const ID: ModeId = ModeId("cospas_sarsat_406_mhz");

fn signal(o: &GenOptions, tail: f64) -> Vec<Complex32> {
    let mut g = SarsatGen::new(ID, RATE, o);
    let mut x = vec![Complex32::default(); g.cycle_len() + (tail * RATE) as usize];
    g.generate(&mut x);
    x
}

fn run(x: &[Complex32], block: usize) -> Vec<Decode> {
    let mut rx = SarsatReceiver::new(ID, RATE);
    let mut out = RxOutput::default();
    let mut all = Vec::new();
    for c in x.chunks(block.max(1)) {
        out.clear();
        rx.process(c, &mut out);
        all.append(&mut out.decodes);
    }
    all
}

fn ids(d: &[Decode]) -> Vec<String> {
    let mut v: Vec<String> = d
        .iter()
        .map(|d| {
            d.fields
                .iter()
                .find(|f| f.0 == "hex_id")
                .map(|f| f.1.clone())
                .unwrap_or_default()
        })
        .collect();
    v.sort();
    v
}

#[test]
fn clean_cycle_all_beacons() {
    let o = GenOptions {
        snr_db: 30.0,
        second: vec![0, 1],
        ..GenOptions::default()
    };
    let x = signal(&o, 2.0);
    let d = run(&x, 4096);
    assert_eq!(
        d.len(),
        7,
        "{:#?}",
        d.iter().map(|d| &d.summary).collect::<Vec<_>>()
    );
    let lt = d
        .iter()
        .find(|d| d.summary.contains("Lithuania") && d.summary.contains("EPIRB"))
        .expect("EPIRB");
    let (la, lo) = lt.position.expect("position");
    assert!((la - 55.7041).abs() < 0.002 && (lo - 20.9873).abs() < 0.002);
    assert!(
        d.iter()
            .any(|d| d.summary.contains("New Zealand") && d.position.is_some())
    );
    assert_eq!(
        d.iter()
            .filter(|d| d.fields.iter().any(|f| f.1.starts_with("second")))
            .count(),
        2
    );
}

#[test]
fn noise_offsets_and_blocks() {
    // 12 dB C/N in 2.4 kHz (about 28 dB-Hz C/N0 + 6), carrier -7 kHz, bit rate +0.6 %
    let o = GenOptions {
        snr_db: 12.0,
        carrier_hz: -7000.0,
        rate_pct: 0.6,
        second: vec![],
        seed: 7,
        ..GenOptions::default()
    };
    let x = signal(&o, 1.0);
    let a = run(&x, 4096);
    assert_eq!(
        a.len(),
        5,
        "{:#?}",
        a.iter().map(|d| &d.summary).collect::<Vec<_>>()
    );
    let b = run(&x, 37);
    assert_eq!(ids(&a), ids(&b));
    let c = run(&x[..x.len() / 3], 1);
    assert!(!c.is_empty());
    assert!(
        ids(&a).starts_with(&[])
            && c.iter()
                .all(|d| ids(&a).contains(&ids(std::slice::from_ref(d))[0]))
    );
}

#[test]
fn inverted_and_second_generation_in_noise() {
    let o = GenOptions {
        snr_db: 15.0,
        inverted: true,
        first: vec![2],
        second: vec![1, 3],
        seed: 3,
        ..GenOptions::default()
    };
    let d = run(&signal(&o, 1.5), 4096);
    assert_eq!(
        d.len(),
        3,
        "{:#?}",
        d.iter().map(|d| &d.summary).collect::<Vec<_>>()
    );
    assert!(
        d.iter()
            .any(|d| d.summary.contains("ELT") && d.summary.contains("Germany"))
    );
}

#[test]
fn junk_does_not_decode_or_panic() {
    let mut rx = SarsatReceiver::new(ID, RATE);
    let mut out = RxOutput::default();
    let mut r = crate::util::Rng::new(5);
    let mut x = vec![Complex32::default(); (RATE * 4.0) as usize];
    r.add_noise(&mut x, 0.1);
    x[1000] = Complex32::new(f32::NAN, 1.0);
    x[2000] = Complex32::new(f32::INFINITY, 1e30);
    rx.process(&x, &mut out);
    rx.process(&[], &mut out);
    // a steady carrier and random phase data
    let mut ph = 0.0f32;
    let y: Vec<Complex32> = (0..(RATE * 3.0) as usize)
        .map(|i| {
            ph += 0.3 + if (i / 400) % 3 == 0 { 0.5 } else { 0.0 };
            Complex32::new(ph.cos(), ph.sin()) * 0.3
        })
        .collect();
    rx.process(&y, &mut out);
    assert!(out.decodes.is_empty());
    let _ = rx.status();
    assert!(rx.set_param("repeat_combining", "maybe").is_err());
    assert!(rx.set_param("repeat_combining", "false").is_ok());
}

/// Sensitivity sweep: `cargo test --release -p rusty-air-sdr-mode-sarsat -- --ignored sarsat_sweep --nocapture`.
#[test]
#[ignore]
fn sarsat_sweep() {
    for snr in [-2.0, 0.0, 2.0] {
        let mut n = 0;
        for seed in 1..=3 {
            let o = GenOptions {
                snr_db: snr,
                second: vec![],
                seed,
                ..GenOptions::default()
            };
            n += run(&signal(&o, 1.0), 4096).len();
        }
        println!("first generation, C/N {snr} dB in 2.4 kHz: {n}/15");
    }
    for snr in [4.0, 6.0, 8.0, 10.0, 12.0] {
        let mut n = 0;
        for seed in 1..=3 {
            let o = GenOptions {
                snr_db: snr,
                first: vec![],
                second: vec![0, 1],
                seed,
                ..GenOptions::default()
            };
            n += run(&signal(&o, 0.5), 4096).len();
        }
        println!("second generation, C/N {snr} dB in 2.4 kHz: {n}/6");
    }
}

#[test]
fn repeat_combining_weak_beacon() {
    // one beacon at -5 dB C/N in 2.4 kHz, repeating every 3 s (the receiver told to expect that interval)
    let o = GenOptions {
        snr_db: -5.0,
        first: vec![0],
        second: vec![],
        gap_sec: 2.48,
        seed: 11,
        ..GenOptions::default()
    };
    let mut g = SarsatGen::new(ID, RATE, &o);
    let mut x = vec![Complex32::default(); (RATE * 27.5) as usize];
    g.generate(&mut x);
    let mut rx = SarsatReceiver::new(ID, RATE);
    rx.set_repeat_period(2.5, 3.5);
    let mut out = RxOutput::default();
    let mut all = Vec::new();
    for c in x.chunks(4096) {
        out.clear();
        rx.process(c, &mut out);
        all.append(&mut out.decodes);
    }
    println!("{:?}", rx.status());
    assert!(!all.is_empty(), "nothing decoded");
    assert!(
        all.iter().all(|d| d.summary.contains("Lithuania")),
        "{:#?}",
        all.iter().map(|d| &d.summary).collect::<Vec<_>>()
    );
    println!(
        "{:?}",
        all.iter()
            .map(|d| d
                .fields
                .iter()
                .find(|f| f.0 == "combined_bursts")
                .map(|f| f.1.clone()))
            .collect::<Vec<_>>()
    );
}
