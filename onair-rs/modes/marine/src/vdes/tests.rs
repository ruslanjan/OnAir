// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! VDES tests: the demo ASM frames and VDE-TER bursts through noise with carrier and clock offsets; block sizes;
//! bad input.

use super::*;
use crate::util::{Collected, abuse, feed_blocks};

fn run(x: &[Complex32], block: usize) -> Collected {
    let mut rx = VdesReceiver::new();
    rx.set_tuning(DEFAULT_DIAL, 0.0);
    let mut c = Collected::default();
    feed_blocks(&mut rx, x, block, &mut c);
    c
}

fn field(d: &Decode, k: &str) -> String {
    d.fields
        .iter()
        .find(|(n, _)| n == k)
        .map(|x| x.1.clone())
        .unwrap_or_default()
}

fn asm_hex(c: &Collected) -> Vec<String> {
    c.decodes
        .iter()
        .filter(|d| d.summary.starts_with("ASM"))
        .map(|d| field(d, "hex"))
        .collect()
}

fn vde(c: &Collected) -> Vec<(String, String)> {
    c.decodes
        .iter()
        .filter(|d| d.summary.starts_with("VDE"))
        .map(|d| (field(d, "bandwidth_khz"), field(d, "modulation")))
        .collect()
}

fn want_vde() -> Vec<(String, String)> {
    demo()
        .1
        .iter()
        .map(|v| {
            (
                (v.n_sub * 25).to_string(),
                MOD_NAMES[v.modulation].to_owned(),
            )
        })
        .collect()
}

#[test]
fn demo_with_noise_and_offsets() {
    // 14 dB in 25 kHz (an ASM burst sees about 11 dB in its 48 kHz), 1.5 kHz off, 50 ppm clock error
    let (a, v) = demo();
    let cfg = RenderCfg {
        duration: 3.0,
        snr_db: 14.0,
        cfo_hz: 1500.0,
        sro_ppm: 50.0,
        seed: 2,
        ..RenderCfg::default()
    };
    let x = render(&a, &v, &cfg);
    let c = run(&x, 4096);
    let want: Vec<String> = a.iter().map(|s| hex_of(&s.payload)).collect();
    assert_eq!(asm_hex(&c), want);
    assert_eq!(vde(&c), want_vde(), "{:#?}", c.decodes);
    // the AIS-like one has its position
    let d = c
        .decodes
        .iter()
        .find(|d| !field(d, "mmsi").is_empty())
        .expect("AIS-like ASM");
    assert_eq!(field(d, "mmsi"), "257123450");
    let (la, lo) = d.position.unwrap();
    assert!((la - 59.91).abs() < 1e-3 && (lo - 10.73).abs() < 1e-3);
    assert!(field(d, "nmea").starts_with("!AIVDM,1,1,,A,"));
    // the carrier offset of a VDE-TER burst
    let b = c
        .decodes
        .iter()
        .find(|d| d.summary.starts_with("VDE"))
        .unwrap();
    let cfo: f64 = field(b, "cfo_hz").parse().unwrap();
    assert!((cfo - 1500.0).abs() < 900.0, "{cfo}");
}

#[test]
fn weak_asm() {
    // 8 dB in 25 kHz: about 5 dB in the 48 kHz of an ASM channel
    let (a, _) = demo();
    let x = render(
        &a[..3],
        &[],
        &RenderCfg {
            duration: 1.4,
            snr_db: 8.0,
            cfo_hz: -800.0,
            seed: 3,
            ..RenderCfg::default()
        },
    );
    let c = run(&x, 4096);
    assert!(asm_hex(&c).len() >= 2, "{:?}", asm_hex(&c));
}

#[test]
fn block_sizes_agree() {
    let (a, v) = demo();
    let x = render(
        &a[..1],
        &v[..1],
        &RenderCfg {
            duration: 0.4,
            snr_db: 25.0,
            ..RenderCfg::default()
        },
    );
    let want: Vec<String> = run(&x, 4096)
        .decodes
        .iter()
        .map(|d| d.summary.clone())
        .collect();
    assert_eq!(want.len(), 2, "{want:?}");
    for b in [1, 37] {
        let got: Vec<String> = run(&x, b)
            .decodes
            .iter()
            .map(|d| d.summary.clone())
            .collect();
        assert_eq!(got, want, "block {b}");
    }
}

#[test]
fn generator_decodes() {
    let mut g = VdesGen::new();
    let n = g.cyc.len();
    let c = run(&crate::util::generate(&mut g, n), 4096);
    assert_eq!(asm_hex(&c).len(), 6);
    assert_eq!(vde(&c), want_vde());
}

#[test]
fn classifier() {
    for m in 1..=3 {
        let s = vde_symbols(m, 400, 7);
        assert_eq!(classify_symbols(&s).0, m);
    }
}

#[test]
fn bad_input() {
    let mut rx = VdesReceiver::new();
    abuse(&mut rx, RATE);
    let mut rng = Rng::new(9);
    let x: Vec<Complex32> = (0..RATE as usize)
        .map(|_| Complex32::new(rng.gauss() as f32, rng.gauss() as f32))
        .collect();
    let c = run(&x, 4096);
    assert!(asm_hex(&c).is_empty());
    rx.set_tuning(f64::NAN, 0.0);
    rx.set_tuning(100e6, 0.0);
    let mut out = RxOutput::default();
    rx.process(&x[..1000], &mut out);
}
