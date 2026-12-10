// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Generator -> noise -> receiver tests of the Meteosat HRDCP mode.

use super::hrdcp_rx::HrdcpReceiver;
use super::hrdcp_tx::{GenOptions, HrdcpGen, SYNOP, big_data, test_platforms};
use super::{HRDCP_DEFAULT_HZ, HRDCP_RATE as RATE};
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Decode, Generator, ModeId, Receiver, RxOutput};

const ID: ModeId = ModeId("meteosat_hrdcp");

fn signal(o: &GenOptions, sec: f64) -> Vec<Complex32> {
    let mut g = HrdcpGen::new(ID, RATE, o);
    let mut x = vec![Complex32::default(); (sec * RATE) as usize];
    for c in x.chunks_mut(8192) {
        g.generate(c);
    }
    x
}

fn run(x: &[Complex32], block: usize) -> Vec<Decode> {
    let mut rx = HrdcpReceiver::new(ID, RATE);
    rx.set_tuning(HRDCP_DEFAULT_HZ, 0.0);
    let mut out = RxOutput::default();
    let mut all = Vec::new();
    for c in x.chunks(block.max(1)) {
        out.clear();
        rx.process(c, &mut out);
        all.append(&mut out.decodes);
    }
    all
}

fn field<'a>(d: &'a Decode, k: &str) -> &'a str {
    d.fields
        .iter()
        .find(|f| f.0 == k)
        .map_or("", |f| f.1.as_str())
}

#[test]
fn synop_report_blocks() {
    // The short report alone, Eb/N0 4 dB.
    let o = GenOptions {
        ebn0_db: 4.0,
        tx: vec![test_platforms()[0].clone()],
        ..GenOptions::default()
    };
    let len = HrdcpGen::new(ID, RATE, &o).burst_seconds(0);
    let x = signal(&o, 0.5 + len + 0.3);
    for block in [4096, 37, 1] {
        let d = run(&x, block);
        assert_eq!(
            d.len(),
            1,
            "block {block}: {:?}",
            d.iter().map(|d| &d.summary).collect::<Vec<_>>()
        );
        let d = &d[0];
        assert_eq!(field(d, "address"), "162096C4");
        assert_eq!(field(d, "sequence"), "1");
        assert_eq!(field(d, "health"), "0101010101");
        assert_eq!(field(d, "type"), "self-timed");
        assert_eq!(field(d, "channel"), "174");
        assert_eq!(
            field(d, "text"),
            String::from_utf8_lossy(SYNOP).replace("\r\n", "").trim()
        );
        let f: f64 = field(d, "freq_hz").parse().unwrap();
        assert!((f - 402.2945e6).abs() < 5.0, "{f}");
    }
}

#[test]
fn two_platforms_offset_drift_clock() {
    // Both platforms, the two-frame alert among them; 250 Hz transmitter offset, 0.5 Hz/s drift, 100 ppm symbol clock, Eb/N0 5 dB.
    let mut tx = test_platforms();
    for t in &mut tx {
        t.extra_hz = 250.0;
        t.drift_hz_per_sec = 0.5;
        t.ppm = 100.0;
    }
    let o = GenOptions {
        ebn0_db: 5.0,
        tx,
        seed: 4,
        ..GenOptions::default()
    };
    let g = HrdcpGen::new(ID, RATE, &o);
    let len = g.burst_seconds(1);
    let d = run(&signal(&o, 1.0 + len + 0.3), 4096);
    assert_eq!(
        d.len(),
        2,
        "{:?}",
        d.iter().map(|d| &d.summary).collect::<Vec<_>>()
    );
    let b = d
        .iter()
        .find(|d| field(d, "sequence") == "300")
        .expect("alert");
    assert_eq!(field(b, "frames"), "2");
    assert_eq!(field(b, "type"), "alert");
    assert_eq!(field(b, "format"), "binary");
    assert_eq!(field(b, "bytes"), big_data().len().to_string());
    assert!(
        field(b, "text").starts_with("0B 30 55"),
        "{}",
        field(b, "text")
    );
}

#[test]
fn junk_does_not_decode_or_panic() {
    let mut r = Rng::new(9);
    let mut x: Vec<Complex32> = (0..(3.0 * RATE) as usize)
        .map(|_| Complex32::new(r.gauss() as f32 * 0.05, r.gauss() as f32 * 0.05))
        .collect();
    for i in (0..x.len()).step_by(6007) {
        x[i] = Complex32::new(f32::NAN, f32::INFINITY);
    }
    for v in &mut x[100_000..150_000] {
        *v = Complex32::new(-1e30, 1e30);
    }
    assert!(run(&x, 4096).is_empty());
    assert!(run(&[], 1).is_empty());
    // a bare carrier: found, followed, no marker, dropped
    let mut ph = 0.0f64;
    let c: Vec<Complex32> = (0..(6.0 * RATE) as usize)
        .map(|_| {
            ph += 2.0 * std::f64::consts::PI * 12_000.0 / RATE;
            Complex32::new(0.1 * ph.cos() as f32, 0.1 * ph.sin() as f32)
        })
        .collect();
    assert!(run(&c, 4096).is_empty());
}

#[test]
#[ignore]
fn hrdcp_sweep() {
    for eb in [1.0, 2.0, 3.0, 4.0, 6.0] {
        let mut n = 0;
        for seed in 1..=4 {
            let o = GenOptions {
                ebn0_db: eb,
                seed,
                tx: vec![test_platforms()[0].clone()],
                ..GenOptions::default()
            };
            n += run(&signal(&o, 8.0), 4096).len();
        }
        println!("Eb/N0 {eb}: {n} of 4");
    }
}
