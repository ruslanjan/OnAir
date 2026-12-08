// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! NAVTEX tests: the demo messages through noise, off frequency, with a clock error and fading; repeats merged; block
//! sizes; bad input.

use super::*;
use crate::util::{Collected, abuse, add_noise, feed_blocks};

fn run(x: &[Complex32], block: usize) -> Collected {
    let mut rx = NavtexReceiver::new();
    let mut c = Collected::default();
    feed_blocks(&mut rx, x, block, &mut c);
    c
}

fn headers(c: &Collected) -> Vec<String> {
    c.decodes
        .iter()
        .map(|d| {
            d.fields
                .iter()
                .find(|(k, _)| k == "header")
                .unwrap()
                .1
                .clone()
        })
        .collect()
}

fn signal(cfg: &TxCfg, snr: f64, seed: u64) -> Vec<Complex32> {
    let mut v = vec![Complex32::default(); RATE as usize / 2];
    v.extend(render_demo(cfg, 3.0));
    add_noise(
        &mut v,
        sigma_for(f64::from(cfg.amp * cfg.amp), snr, 3000.0, RATE),
        &mut Rng::new(seed),
    );
    v
}

#[test]
fn messages_with_noise_and_offset() {
    // 3 dB SNR in 3 kHz (13 dB in 300 Hz), 900 Hz off the dial, 150 ppm bit clock error
    let cfg = TxCfg {
        offset_hz: -900.0,
        clock_ppm: 150.0,
        ..TxCfg::default()
    };
    let c = run(&signal(&cfg, 3.0, 1), 4096);
    assert_eq!(headers(&c), ["AA01", "AB02", "AE03"], "{:?}", c.decodes);
    let d = &c.decodes[0];
    let f = |k: &str| {
        d.fields
            .iter()
            .find(|(n, _)| n == k)
            .map(|x| x.1.clone())
            .unwrap_or_default()
    };
    assert_eq!(f("subject"), "Navigational warning");
    assert_eq!(f("number"), "01");
    assert_eq!(f("errors"), "0");
    assert!(f("areas").contains("English Channel"), "{}", f("areas"));
    let (la, lo) = d.position.unwrap();
    assert!((la - 50.871_67).abs() < 1e-3 && (lo - 1.413_33).abs() < 1e-3);
    assert!(
        d.fields
            .iter()
            .any(|(k, v)| k == "text" && v.contains("SHARP LOOKOUT"))
    );
}

#[test]
fn fading_path() {
    let cfg = TxCfg {
        offset_hz: 300.0,
        ..TxCfg::default()
    };
    let mut v = vec![Complex32::default(); RATE as usize / 2];
    v.extend(render_demo(&cfg, 3.0));
    Fader::new(3).process(&mut v);
    add_noise(
        &mut v,
        sigma_for(f64::from(cfg.amp * cfg.amp), 15.0, 3000.0, RATE),
        &mut Rng::new(4),
    );
    let c = run(&v, 4096);
    // time diversity carries the text through the fades; at least two of the three come out
    assert!(headers(&c).len() >= 2, "{:?}", headers(&c));
}

#[test]
fn repeats_are_merged() {
    let cfg = TxCfg::default();
    let one = modulate(&message_bits(DEMO[1], 2.0), &cfg);
    let mut v = one.clone();
    v.extend(vec![Complex32::default(); RATE as usize]);
    v.extend(one);
    add_noise(
        &mut v,
        sigma_for(0.04, 20.0, 3000.0, RATE),
        &mut Rng::new(5),
    );
    let c = run(&v, 4096);
    assert_eq!(headers(&c), ["AB02"]);
    let t = c.tables.last().unwrap();
    assert_eq!(t.rows.len(), 1);
    assert_eq!(t.rows[0][3], "2");
}

#[test]
fn block_sizes_agree() {
    let cfg = TxCfg {
        offset_hz: 50.0,
        ..TxCfg::default()
    };
    let mut v = vec![Complex32::default(); 1000];
    v.extend(modulate(&message_bits(DEMO[0], 2.0), &cfg));
    v.extend(vec![Complex32::default(); 4800]);
    add_noise(
        &mut v,
        sigma_for(0.04, 15.0, 3000.0, RATE),
        &mut Rng::new(6),
    );
    let want: Vec<String> = run(&v, 4096)
        .decodes
        .iter()
        .map(|d| d.summary.clone())
        .collect();
    assert_eq!(want.len(), 1);
    for b in [1, 37] {
        let got: Vec<String> = run(&v, b)
            .decodes
            .iter()
            .map(|d| d.summary.clone())
            .collect();
        assert_eq!(got, want, "block {b}");
    }
}

#[test]
fn generator_decodes() {
    let mut g = NavtexGen::new();
    let n = g.loop_.len();
    let x = crate::util::generate(&mut g, n);
    let c = run(&x, 4096);
    assert_eq!(headers(&c), ["AA01", "AB02", "AE03"]);
}

#[test]
fn header_number() {
    assert_eq!(number("AA01"), Some(1));
    assert_eq!(number("EA0*"), None);
    assert_eq!(number(""), None);
}

#[test]
fn bad_input() {
    let mut rx = NavtexReceiver::new();
    abuse(&mut rx, RATE);
    let mut rng = Rng::new(9);
    let x: Vec<Complex32> = (0..RATE as usize * 5)
        .map(|_| Complex32::new(rng.gauss() as f32, rng.gauss() as f32))
        .collect();
    let mut c = Collected::default();
    feed_blocks(&mut rx, &x, 4096, &mut c);
    assert!(c.decodes.is_empty());
}
