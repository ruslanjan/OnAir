// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! DSC tests: MF/HF and VHF calls through noise, with carrier and clock offsets, block sizes and bad input.

use super::*;
use crate::util::{Collected, abuse, add_noise, feed_blocks};

fn run(x: &[Complex32], block: usize, band: &str) -> Collected {
    let mut rx = DscReceiver::new();
    rx.set_param("band", band).unwrap();
    let mut c = Collected::default();
    feed_blocks(&mut rx, x, block, &mut c);
    c
}

fn signal(vhf: bool, cfg: &TxCfg, snr: f64, bw: f64, seed: u64) -> Vec<Complex32> {
    let mut v = vec![Complex32::default(); RATE as usize];
    v.extend(render(&demo_bursts(vhf), cfg));
    add_noise(
        &mut v,
        sigma_for(f64::from(cfg.amp * cfg.amp), snr, bw, RATE),
        &mut Rng::new(seed),
    );
    v
}

fn kinds(c: &Collected) -> Vec<String> {
    c.decodes
        .iter()
        .map(|d| {
            d.fields
                .iter()
                .find(|(k, _)| k == "kind")
                .unwrap()
                .1
                .clone()
        })
        .collect()
}

const ALL4: [&str; 4] = [
    "Distress alert",
    "All ships safety call",
    "Individual call",
    "Distress alert acknowledgement",
];

#[test]
fn hf_calls_with_noise_and_offset() {
    // 8 dB SNR in 3 kHz (about 18 dB in the 300 Hz of the FSK pair), 230 Hz off, 100 ppm clock error
    let cfg = TxCfg {
        offset_hz: 230.0,
        clock_ppm: 100.0,
        ..TxCfg::default()
    };
    let x = signal(false, &cfg, 8.0, 3000.0, 1);
    let c = run(&x, 4096, "MF/HF");
    assert_eq!(kinds(&c), ALL4, "{:?}", c.decodes);
    let d = &c.decodes[0];
    assert_eq!(
        d.position.map(|(a, b)| (a.round(), b.round())),
        Some((51.0, -1.0))
    );
}

#[test]
fn vhf_calls_with_noise_and_offset() {
    // 12 dB in 12.5 kHz, 1.5 kHz carrier offset, 200 ppm clock error
    let cfg = TxCfg {
        offset_hz: -1500.0,
        clock_ppm: 200.0,
        ..TxCfg::default()
    };
    let x = signal(true, &cfg, 12.0, 12_500.0, 2);
    let c = run(&x, 4096, "VHF");
    assert_eq!(kinds(&c), ALL4, "{:?}", c.decodes);
}

#[test]
fn block_sizes_agree() {
    let cfg = TxCfg::default();
    let mut x = signal(true, &cfg, 25.0, 12_500.0, 3);
    x.truncate(RATE as usize * 4);
    let want: Vec<String> = run(&x, 4096, "auto")
        .decodes
        .iter()
        .map(|d| d.summary.clone())
        .collect();
    assert!(!want.is_empty());
    for b in [1, 37] {
        let got: Vec<String> = run(&x, b, "auto")
            .decodes
            .iter()
            .map(|d| d.summary.clone())
            .collect();
        assert_eq!(got, want, "block {b}");
    }
}

#[test]
fn generator_decodes() {
    let mut g = DscGen::new();
    let n = g.loop_.len() + RATE as usize;
    let x = crate::util::generate(&mut g, n);
    let c = run(&x, 4096, "auto");
    let k = kinds(&c);
    assert!(k.len() >= 8, "{k:?}");
}

#[test]
fn bad_input() {
    let mut rx = DscReceiver::new();
    abuse(&mut rx, RATE);
    assert!(rx.set_param("band", "x").is_err());
    let mut c = Collected::default();
    let mut rng = Rng::new(9);
    let x: Vec<Complex32> = (0..RATE as usize * 5)
        .map(|_| Complex32::new(rng.gauss() as f32, rng.gauss() as f32))
        .collect();
    feed_blocks(&mut rx, &x, 4096, &mut c);
    assert!(c.decodes.is_empty());
}
