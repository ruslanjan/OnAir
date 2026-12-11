// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::synth::{GenConfig, IridiumGen, PAGER_TEXTS};
use super::*;
use rusty_air_sdr_core::Generator;

fn run(cfg: GenConfig, secs: f64, block: usize) -> (Vec<Decode>, IridiumRx) {
    let mut g = IridiumGen::new(ID, RATE, cfg);
    let mut rx = IridiumRx::new();
    rx.set_tuning(DEFAULT_HZ, 0.0);
    let mut out = RxOutput::default();
    let mut decodes = Vec::new();
    let total = (secs * RATE) as usize;
    let mut buf = vec![C::default(); 65536];
    let mut done = 0;
    while done < total {
        let n = buf.len().min(total - done);
        g.generate(&mut buf[..n]);
        for c in buf[..n].chunks(block) {
            out.clear();
            rx.process(c, &mut out);
            decodes.append(&mut out.decodes);
        }
        done += n;
    }
    (decodes, rx)
}

fn kinds(d: &[Decode], k: &str) -> usize {
    d.iter()
        .filter(|x| x.fields.iter().any(|(a, b)| a == "type" && b == k))
        .count()
}

#[test]
fn generator_decodes() {
    let (d, rx) = run(GenConfig::default(), 10.0, 65536);
    for x in &d {
        eprintln!("{}", x.summary);
    }
    eprintln!("{}", rx.status().text);
    assert!(kinds(&d, "IRA") >= 3, "ring alerts");
    assert!(d.iter().any(|x| x.position.is_some()));
    assert!(kinds(&d, "IBC") >= 1, "time");
    let pager: Vec<&Decode> = d
        .iter()
        .filter(|x| x.summary.starts_with("Pager"))
        .collect();
    assert!(pager.len() >= 3);
    assert!(
        pager
            .iter()
            .any(|x| x.summary.contains(&PAGER_TEXTS[1][..60]))
    );
    assert!(kinds(&d, "ACARS") >= 2, "acars");
    assert!(
        d.iter()
            .any(|x| x.summary.starts_with("ACARS from") && x.position.is_some())
    );
    assert!(kinds(&d, "SafetyCast") >= 1, "safetycast");
    assert!(rx.status().locked);
}

#[test]
#[ignore]
fn scan_snr() {
    for snr in [10.0, 12.0, 14.0, 16.0, 18.0, 20.0] {
        let cfg = GenConfig {
            esn0_db: snr,
            voice: false,
            ..GenConfig::default()
        };
        let (d, rx) = run(cfg, 4.0, 65536);
        eprintln!(
            "Es/N0 {snr}: {} decodes, {} | {}",
            d.len(),
            rx.status().text,
            rx.frames_bad
        );
    }
}

fn frames(rx: &IridiumRx) -> (u64, u64) {
    (rx.frames_ok, rx.frames_bad)
}

#[test]
fn noise_thresholds() {
    // Es/N0 of a zenith burst (lower satellites up to 4 dB less), no traffic bursts
    let cfg = GenConfig {
        esn0_db: 16.0,
        voice: false,
        seed: 1,
        ..GenConfig::default()
    };
    let (d, rx) = run(cfg, 3.0, 65536);
    let (ok, bad) = frames(&rx);
    assert!(ok >= 180 && bad * 20 <= ok, "16 dB: {ok} ok {bad} bad");
    assert!(kinds(&d, "IRA") >= 3);
    let cfg = GenConfig {
        esn0_db: 12.0,
        voice: false,
        seed: 2,
        ..GenConfig::default()
    };
    let (_, rx) = run(cfg, 3.0, 65536);
    let (ok, bad) = frames(&rx);
    assert!(ok >= 100, "12 dB: {ok} ok {bad} bad");
}

#[test]
fn offsets() {
    // radio 25 kHz off, sample clock 40 ppm fast
    let cfg = GenConfig {
        cfo_hz: 25e3,
        sro_ppm: 40.0,
        seed: 3,
        ..GenConfig::default()
    };
    let (d, rx) = run(cfg, 3.0, 65536);
    let (ok, bad) = frames(&rx);
    assert!(ok >= 200 && bad * 20 <= ok, "{ok} ok {bad} bad");
    assert!(kinds(&d, "IRA") >= 3 && kinds(&d, "IBC") >= 1);
    let cfg = GenConfig {
        cfo_hz: -30e3,
        sro_ppm: -40.0,
        doppler: false,
        seed: 4,
        ..GenConfig::default()
    };
    let (_, rx) = run(cfg, 2.0, 65536);
    assert!(frames(&rx).0 >= 120);
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let cfg = || GenConfig {
        seed: 5,
        ..GenConfig::default()
    };
    let sum = |d: &[Decode]| d.iter().map(|x| x.summary.clone()).collect::<Vec<_>>();
    let (a, _) = run(cfg(), 1.2, 4096);
    let (b, _) = run(cfg(), 1.2, 37);
    let (c, _) = run(cfg(), 1.2, 1);
    assert!(!a.is_empty());
    assert_eq!(sum(&a), sum(&b));
    assert_eq!(sum(&a), sum(&c));
}

#[test]
fn bad_input_and_noise() {
    let mut rx = IridiumRx::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    rx.process(&vec![C::new(f32::NAN, f32::INFINITY); 100_000], &mut out);
    rx.process(&vec![C::new(1e30, -1e30); 50_000], &mut out);
    rx.process(&vec![C::new(1.0, 0.0); 50_000], &mut out);
    let mut n = crate::util::Noise::new(9);
    let mut v = vec![C::default(); (RATE * 2.0) as usize];
    n.add_sigma(&mut v, 0.05);
    out.clear();
    rx.process(&v, &mut out);
    assert!(
        out.decodes.is_empty(),
        "{:?}",
        out.decodes.first().map(|d| &d.summary)
    );
    // random bytes as samples
    for x in v.iter_mut() {
        *x = C::new(
            (n.next_u32() as i32) as f32 / 2e9,
            (n.next_u32() as i32) as f32 / 2e9,
        );
    }
    rx.process(&v, &mut out);
    let _ = rx.status();
    rx.reset();
    assert!(rx.set_param("threshold", "50").is_err());
    assert!(rx.set_param("threshold", "15").is_ok());
}
