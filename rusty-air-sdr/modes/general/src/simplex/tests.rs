// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::test_util::run;

fn tx_decodes(snr: f32, cfo: f64, block: usize) -> Vec<Decode> {
    let mut g = SimplexFmGen::new(None);
    let mut rx = SimplexFmRx::new();
    let var = noise_var(0.5, snr, 12_500.0, FS);
    run(&mut g, &mut rx, FS, 10.5, cfo, var, block, 9).0
}

#[test]
fn transmissions_and_ctcss() {
    // two 3 s transmissions in 10.5 s
    for snr in [30.0, 12.0] {
        let d = tx_decodes(snr, 0.0, 4096);
        assert_eq!(d.len(), 2, "snr {snr}: {d:?}");
        for x in &d {
            assert!(x.summary.contains("CTCSS 88.5"), "{}", x.summary);
            let secs: f64 = x.fields[0].1.parse().unwrap();
            assert!((secs - 3.0).abs() < 0.2, "{secs}");
        }
    }
}

#[test]
fn offset_and_blocks() {
    let a = tx_decodes(20.0, 1_500.0, 4096);
    assert_eq!(a.len(), 2);
    for b in [1, 37] {
        let d = tx_decodes(20.0, 1_500.0, b);
        let s: Vec<_> = d.iter().map(|x| x.summary.clone()).collect();
        let t: Vec<_> = a.iter().map(|x| x.summary.clone()).collect();
        assert_eq!(s, t);
    }
}

#[test]
fn audio_tone_and_squelch() {
    let mut g = SimplexFmGen::new(Some(25.0));
    let mut rx = SimplexFmRx::new();
    let mut buf = vec![Complex32::default(); 48_000];
    let mut out = RxOutput::default();
    // 1 s of noise only: squelch shut, silence
    g.generate(&mut buf);
    rx.process(&buf, &mut out);
    let a = out.audio.take().unwrap().samples;
    assert!(a[24_000..].iter().all(|v| v.abs() < 1e-6));
    g.generate(&mut buf);
    out.clear();
    rx.process(&buf, &mut out);
    out.clear();
    g.generate(&mut buf);
    rx.process(&buf, &mut out);
    assert!(rx.status().locked);
    let a = out.audio.take().unwrap().samples;
    let amp = rusty_air_sdr_dsp::goertzel::tone_amplitude(&a[8_000..40_000], 48_000.0, 1_000.0);
    assert!((amp - 0.25).abs() < 0.04, "{amp}");
}

#[test]
fn tone_gate() {
    let mut g = SimplexFmGen::new(None);
    let mut rx = SimplexFmRx::new();
    rx.set_param("tone", "100.0").unwrap();
    let (d, _) = run(
        &mut g,
        &mut rx,
        FS,
        10.5,
        0.0,
        noise_var(0.5, 25.0, 12_500.0, FS),
        4096,
        3,
    );
    assert!(d.is_empty());
    let mut g = SimplexFmGen::new(None);
    rx.set_param("tone", "88.5").unwrap();
    let (d, _) = run(
        &mut g,
        &mut rx,
        FS,
        10.5,
        0.0,
        noise_var(0.5, 25.0, 12_500.0, FS),
        4096,
        3,
    );
    assert_eq!(d.len(), 2);
    assert!(rx.set_param("tone", "99.9").is_err());
    assert!(rx.set_param("width", "25 kHz").is_ok());
}

#[test]
fn bad_input() {
    let mut rx = SimplexFmRx::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    rx.process(
        &vec![Complex32::new(f32::NAN, f32::INFINITY); 5000],
        &mut out,
    );
    let mut r = Rng::new(1);
    let junk: Vec<Complex32> = (0..50_000)
        .map(|_| Complex32::new(r.gauss() * 1e6, r.gauss()))
        .collect();
    rx.process(&junk, &mut out);
    let _ = rx.status();
}
