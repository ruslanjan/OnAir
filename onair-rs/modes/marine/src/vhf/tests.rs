// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Marine VHF tests: several channels at once through noise, the channel names, what plays (priority 16, a picked
//! channel), block sizes, bad input.

use super::*;
use crate::util::{Collected, abuse, feed_blocks, generate};

fn run_rx(rx: &mut MarineVhfReceiver, x: &[Complex32], block: usize) -> Collected {
    let mut c = Collected::default();
    feed_blocks(rx, x, block, &mut c);
    c
}

fn calls(c: &Collected) -> Vec<(String, f64)> {
    let mut v: Vec<(String, f64)> = c
        .decodes
        .iter()
        .map(|d| {
            let f = |k: &str| d.fields.iter().find(|(n, _)| n == k).unwrap().1.clone();
            (f("channel"), f("duration_s").parse().unwrap())
        })
        .collect();
    v.sort_by(|a, b| a.0.cmp(&b.0));
    v
}

fn signal(snr: f64, cfo: f64, secs: f64) -> Vec<Complex32> {
    let mut g = MarineVhfGen::with(demo_traffic(), DEFAULT_DIAL, 100.0, snr, cfo, 2);
    generate(&mut g, (secs * RATE) as usize)
}

#[test]
fn channels_at_once() {
    // 15 dB carrier to noise in 12.5 kHz (channel 6 at 9 dB), every transmitter 1.5 kHz off
    let x = signal(15.0, 1500.0, 6.5);
    let mut rx = MarineVhfReceiver::new();
    let c = run_rx(&mut rx, &x, 4096);
    let v = calls(&c);
    let names: Vec<&str> = v.iter().map(|x| x.0.as_str()).collect();
    assert_eq!(names, ["13", "16", "6", "72"], "{:?}", c.decodes);
    for (ch, d) in &v {
        let want = demo_traffic()
            .iter()
            .find(|t| {
                channels::find_frequency(Region::International, t.mhz, 0.001)
                    .unwrap()
                    .0
                    .label()
                    == *ch
            })
            .unwrap()
            .len;
        assert!((d - want).abs() < 0.35, "ch {ch}: {d} s, sent {want} s");
    }
    let d16 = c
        .decodes
        .iter()
        .find(|d| d.summary.contains("ch 16"))
        .unwrap();
    assert!(
        d16.fields
            .iter()
            .any(|(k, v)| k == "use" && v.contains("istress")),
        "{d16:?}"
    );
    let start: f64 = d16
        .fields
        .iter()
        .find(|(k, _)| k == "start_s")
        .unwrap()
        .1
        .parse()
        .unwrap();
    assert!((start - 3.0).abs() < 0.2, "{start}");
}

#[test]
fn what_plays() {
    let x = signal(20.0, 0.0, 4.2);
    // automatic: channel 13 (the strongest open) at 2.0 s, the priority channel 16 at 4.0 s although 72 opens too
    let mut rx = MarineVhfReceiver::new();
    run_rx(&mut rx, &x[..(2.0 * RATE) as usize], 4096);
    assert!(
        rx.status().text.contains("playing: ch 13"),
        "{}",
        rx.status().text
    );
    run_rx(&mut rx, &x[(2.0 * RATE) as usize..], 4096);
    assert!(
        rx.status().text.contains("playing: ch 16"),
        "{}",
        rx.status().text
    );
    // a picked channel
    let mut rx = MarineVhfReceiver::new();
    rx.set_param("play", "ch 6").unwrap();
    let mut out = RxOutput::default();
    let mut energy = 0.0f32;
    for (i, b) in x[..(2.4 * RATE) as usize].chunks(4096).enumerate() {
        out.clear();
        rx.process(b, &mut out);
        if i as f64 * 4096.0 / RATE > 1.3 {
            energy += out
                .audio
                .as_ref()
                .unwrap()
                .samples
                .iter()
                .map(|v| v * v)
                .sum::<f32>();
        }
    }
    assert!(
        rx.status().text.contains("playing: ch 6"),
        "{}",
        rx.status().text
    );
    assert!(energy > 10.0, "{energy}");
}

#[test]
fn block_sizes_agree() {
    let txs = vec![Tx {
        mhz: 156.65,
        start: 0.3,
        len: 0.8,
        level: 1.0,
    }];
    let mut g = MarineVhfGen::with(txs, DEFAULT_DIAL, 100.0, 20.0, 0.0, 3);
    let x = generate(&mut g, (2.6 * RATE) as usize);
    let want: Vec<String> = run_rx(&mut MarineVhfReceiver::new(), &x, 4096)
        .decodes
        .iter()
        .map(|d| d.summary.clone())
        .collect();
    assert_eq!(want.len(), 1, "{want:?}");
    for b in [37, 1] {
        let got: Vec<String> = run_rx(&mut MarineVhfReceiver::new(), &x, b)
            .decodes
            .iter()
            .map(|d| d.summary.clone())
            .collect();
        assert_eq!(got, want, "block {b}");
    }
}

#[test]
fn generator_decodes() {
    let mut g = MarineVhfGen::new();
    let x = generate(&mut g, (6.0 * RATE) as usize);
    let c = run_rx(&mut MarineVhfReceiver::new(), &x, 4096);
    assert_eq!(calls(&c).len(), 4, "{:?}", c.decodes);
}

#[test]
fn bad_input() {
    let mut rx = MarineVhfReceiver::new();
    abuse(&mut rx, RATE);
    assert!(rx.set_param("play", "ch 99").is_err());
    assert!(rx.set_param("region", "XX").is_err());
    rx.set_tuning(f64::NAN, 0.0);
    let mut rng = Rng::new(9);
    let x: Vec<Complex32> = (0..RATE as usize * 2)
        .map(|_| Complex32::new(rng.gauss() as f32, rng.gauss() as f32))
        .collect();
    let c = run_rx(&mut MarineVhfReceiver::new(), &x, 4096);
    assert!(c.decodes.is_empty());
}
