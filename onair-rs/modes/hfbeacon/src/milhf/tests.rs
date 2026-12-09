// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! HF waveform identifier on synthetic signals at 10 dB SNR in 3 kHz (port of tests/milhf/test_milhf_ident.cpp): the
//! right waveform must be ranked first, noise must give no signal.

use super::signal::{MilGen, Wave};
use super::*;
use crate::common::abuse;

fn audio(w: Wave, snr: f64, seed: u64, secs: f64) -> Vec<f32> {
    let mut g = MilGen::new(w, RATE, snr, seed);
    let mut x = vec![Complex32::default(); (secs * RATE) as usize];
    g.fill(&mut x);
    let mut a = Vec::new();
    Front::new().process(&x, &mut a);
    a
}

fn top(w: Wave, snr: f64, seed: u64) -> (String, AnalysisResult) {
    let r = analyze(&audio(w, snr, seed, 6.0), RATE);
    (
        r.cands.first().map(|c| c.name.clone()).unwrap_or_default(),
        r,
    )
}

#[test]
fn waveforms_ranked_first_at_10_db() {
    let trials = 8;
    let mut ok = [0usize; 7];
    for t in 0..trials {
        let s = 1000 + t as u64;
        let (a, r) = top(Wave::STANAG4285, 10.0, s);
        if a == "STANAG 4285" {
            ok[0] += 1;
        }
        if r.cands
            .iter()
            .any(|c| c.name.contains("2400 Bd serial-tone"))
        {
            ok[1] += 1;
        }
        if t == 0 {
            assert!(
                (r.f.baud_hz - 2400.0).abs() < 10.0 && r.f.order == 8 && r.f.frame_lag_sym == 256,
                "{:?}",
                r.f
            );
        }
        if top(Wave::MIL110A, 10.0, s).0.contains("188-110A") {
            ok[2] += 1;
        }
        if top(
            Wave::SerialTone {
                fc: 1830.0,
                frame: 256,
                known: 80,
            },
            10.0,
            s,
        )
        .0 == "STANAG 4285"
        {
            ok[3] += 1;
        }
        if top(Wave::Link11, 10.0, s).0.contains("Link 11") {
            ok[4] += 1;
        }
        if top(Wave::Mfsk12, 10.0, s).0.contains("Multi-tone MFSK") {
            ok[5] += 1;
        }
        if top(Wave::Ale, 10.0, s).0.contains("2G-ALE") {
            ok[6] += 1;
        }
    }
    // the C++ test asks for 16 of 20 (18 of 20 for the family): the same shares of 8
    assert!(
        ok[0] >= 7
            && ok[1] >= 8
            && ok[2] >= 7
            && ok[3] >= 7
            && ok[4] >= 7
            && ok[5] >= 7
            && ok[6] >= 7,
        "{ok:?}"
    );
}

#[test]
fn buzzer_and_noise() {
    let (a, r) = top(Wave::Buzzer, 10.0, 7);
    assert!(a.starts_with("Buzzer"), "{a}: {:?}", r.f);
    assert!(
        (r.f.carrier_hz - 1000.0).abs() < 3.0 && (r.f.env_mod_hz - 2.0).abs() < 0.3,
        "{:?}",
        r.f
    );
    // as the C++ test: real white noise straight into the analysis, and complex noise through the receiver's front end
    let mut fp = 0;
    for s in 0..30 {
        let mut rng = crate::common::Rng::new(5000 + s);
        let x: Vec<f32> = (0..(6.0 * RATE) as usize)
            .map(|_| 0.3 * rng.gauss() as f32)
            .collect();
        let r = analyze(&x, RATE);
        if r.f.signal || !r.cands.is_empty() {
            fp += 1;
        }
        let r = analyze(&audio(Wave::Noise, 10.0, 50 + s, 6.0), RATE);
        if r.f.signal || !r.cands.is_empty() {
            fp += 1;
        }
    }
    assert_eq!(fp, 0, "false positives on noise");
    assert!(analyze(&[0.1; 4000], RATE).cands.is_empty());
    assert!(
        analyze(&audio(Wave::Noise, 0.0, 1, 6.0), 48_000.0)
            .cands
            .is_empty()
    );
}

#[test]
fn receiver_decodes_each_change_once() {
    let run = |block: usize| {
        let mut rx = MilhfReceiver::new();
        let mut g = MilhfGen::new();
        let mut x = vec![Complex32::default(); (45.0 * RATE) as usize];
        g.generate(&mut x);
        let mut sums = Vec::new();
        let mut out = RxOutput::default();
        for c in x.chunks(block) {
            out.clear();
            rx.process(c, &mut out);
            sums.extend(out.decodes.iter().map(|d| d.summary.clone()));
        }
        (sums, rx)
    };
    let (a, rx) = run(4096);
    assert!(
        a.first().is_some_and(|s| s.starts_with("STANAG 4285")),
        "{a:?}"
    );
    assert!(a.iter().any(|s| s.contains("188-110A")), "{a:?}");
    assert!(a.len() <= 6, "{a:?}");
    assert!(rx.status().text.starts_with("HF ID (estimate)"));
    assert_eq!(a, run(37).0);
    assert_eq!(a, run(1).0);
}

#[test]
fn survives_abuse() {
    let mut rx = MilhfReceiver::new();
    abuse(&mut rx);
}

#[test]
fn clock_offset() {
    // a sound card 300 ppm off: made at 12003.6 Hz, analysed as 12 kHz; the dial 40 Hz off as well
    let mut ok = 0;
    for s in 0..4 {
        let mut g = MilGen::new(
            Wave::SerialTone {
                fc: 1840.0,
                frame: 256,
                known: 80,
            },
            RATE * 1.0003,
            10.0,
            300 + s,
        );
        let mut x = vec![Complex32::default(); (6.0 * RATE) as usize];
        g.fill(&mut x);
        let mut a = Vec::new();
        Front::new().process(&x, &mut a);
        if analyze(&a, RATE)
            .cands
            .first()
            .is_some_and(|c| c.name == "STANAG 4285")
        {
            ok += 1;
        }
    }
    assert!(ok >= 3, "{ok}/4");
}
