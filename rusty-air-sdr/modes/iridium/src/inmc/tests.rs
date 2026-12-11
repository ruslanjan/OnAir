// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::synth::{GenConfig, InmcGen, TEXTS};
use super::*;
use rusty_air_sdr_core::Generator;

fn run(cfg: GenConfig, secs: f64, block: usize) -> (Vec<Decode>, InmcRx) {
    let mut g = InmcGen::new(ID, RATE, cfg);
    let mut rx = InmcRx::new();
    let mut out = RxOutput::default();
    let mut decodes = Vec::new();
    let total = (secs * RATE) as usize;
    let mut buf = vec![C::default(); 16384];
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

fn texts(d: &[Decode]) -> Vec<String> {
    d.iter()
        .filter_map(|x| {
            x.fields
                .iter()
                .find(|(k, _)| k == "text")
                .map(|(_, v)| v.clone())
        })
        .collect()
}
/// the expected text of loop message i as the receiver shows it (CR dropped)
fn want(i: usize) -> String {
    TEXTS[i].3.replace('\r', "")
}

#[test]
fn generator_decodes() {
    // the loop of five messages (31 packets, 3 per frame) takes about 11 frames: 100 s shows every one
    let (d, rx) = run(GenConfig::default(), 100.0, 16384);
    for x in &d {
        eprintln!("{}", x.summary);
    }
    eprintln!("{}", rx.status().text);
    let t = texts(&d);
    for i in 0..5 {
        assert!(t.contains(&want(i)), "message {i} missing");
    }
    assert_eq!(d.len(), 5, "one decode per message");
    assert!(
        d.iter()
            .any(|x| x.summary.contains("NAVAREA IX") && x.summary.contains("231/26"))
    );
    assert!(rx.status().locked);
    let c = &rx.core().chans[0].1;
    assert!(c.parser.ncs.valid && c.parser.ncs.frame_no > 1000);
}

#[test]
fn offsets_and_polarity() {
    // carrier offset (inside the +-20 kHz search), drift, clock error and inverted polarity
    for (cfo, drift, ppm, inv) in [(7300.0, 3.0, 80.0, true), (-12500.0, -2.0, -80.0, false)] {
        let cfg = GenConfig {
            cfo_hz: cfo,
            drift_hz_per_s: drift,
            sro_ppm: ppm,
            invert: inv,
            seed: 2,
            ..Default::default()
        };
        let (d, rx) = run(cfg, 45.0, 16384);
        assert!(!d.is_empty(), "cfo {cfo}: {}", rx.status().text);
        assert!(rx.core().chans[0].1.stats.frames_ok >= 3);
    }
}

#[test]
fn noise_thresholds() {
    // Eb/N0 of the information bits: 4 dB decodes every frame (scan_ebn0)
    let (d, rx) = run(
        GenConfig {
            ebn0_db: 4.0,
            seed: 5,
            ..Default::default()
        },
        45.0,
        16384,
    );
    let c = &rx.core().chans[0].1;
    assert!(
        c.stats.frames_ok >= 3 && c.stats.frames_bad == 0,
        "{}",
        rx.status().text
    );
    assert!(!d.is_empty());
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let cfg = GenConfig {
        seed: 3,
        ..Default::default()
    };
    let s = |d: Vec<Decode>| d.into_iter().map(|x| x.summary).collect::<Vec<_>>();
    let a = s(run(cfg, 30.0, 4096).0);
    assert!(!a.is_empty());
    assert_eq!(a, s(run(cfg, 30.0, 37).0));
    assert_eq!(a, s(run(cfg, 30.0, 1).0));
}

#[test]
fn bad_input_and_noise() {
    let mut rx = InmcRx::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    rx.process(&vec![C::new(f32::NAN, f32::NEG_INFINITY); 20_000], &mut out);
    rx.process(&vec![C::new(1.0, 0.0); 100_000], &mut out);
    let mut nz = crate::util::Noise::new(4);
    let mut x = vec![C::default(); (20.0 * RATE) as usize];
    for v in x.iter_mut() {
        *v = C::new(
            (nz.uniform() * 2.0 - 1.0) as f32 * 1e4,
            (nz.uniform() * 2.0 - 1.0) as f32,
        );
    }
    rx.process(&x, &mut out);
    x.iter_mut().for_each(|v| *v = C::default());
    nz.add_sigma(&mut x, 0.1);
    rx.process(&x, &mut out);
    assert!(out.decodes.is_empty());
    let _ = rx.status();
    rx.reset();
}

#[test]
#[ignore]
fn scan_ebn0() {
    for e in [1.0, 2.0, 3.0, 4.0, 5.0, 6.0] {
        let (d, rx) = run(
            GenConfig {
                ebn0_db: e,
                seed: 7,
                ..Default::default()
            },
            90.0,
            16384,
        );
        let c = &rx.core().chans[0].1;
        eprintln!(
            "Eb/N0 {e} dB: frames ok {} bad {} messages {}",
            c.stats.frames_ok,
            c.stats.frames_bad,
            d.len()
        );
    }
}
