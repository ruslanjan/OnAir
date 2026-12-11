// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use crate::cquam::*;
use rusty_air_sdr_core::{Complex32, Generator, Receiver, RxOutput};

fn signal(g: &mut CquamGen, secs: f64) -> Vec<Complex32> {
    let mut x = vec![Complex32::new(0.0, 0.0); (secs * RATE) as usize];
    g.generate(&mut x);
    x
}

/// Runs the receiver; returns the decode summaries and the last second of stereo audio.
fn run(rx: &mut CquamReceiver, x: &[Complex32], block: usize) -> (Vec<String>, Vec<f32>) {
    let mut sums = Vec::new();
    let mut audio = Vec::new();
    let mut out = RxOutput::default();
    for c in x.chunks(block) {
        out.clear();
        rx.process(c, &mut out);
        sums.extend(out.decodes.iter().map(|d| d.summary.clone()));
        if let Some(a) = &out.audio {
            assert_eq!(a.channels, 2);
            audio.extend_from_slice(&a.samples);
        }
    }
    let keep = (RATE as usize * 2).min(audio.len());
    (sums, audio[audio.len() - keep..].to_vec())
}

/// Amplitude of a tone in one channel of interleaved stereo.
fn tone(st: &[f32], ch: usize, hz: f64) -> f64 {
    let (mut re, mut im, mut n) = (0.0f64, 0.0f64, 0.0f64);
    for (i, f) in st.chunks(2).enumerate() {
        let p = std::f64::consts::TAU * hz * i as f64 / RATE;
        re += f[ch] as f64 * p.cos();
        im += f[ch] as f64 * p.sin();
        n += 1.0;
    }
    2.0 * (re * re + im * im).sqrt() / n.max(1.0)
}

#[test]
fn stereo_found_and_separated() {
    // 25 dB C/N in 10 kHz, 120 Hz carrier offset, left channel silent
    let mut g = CquamGen::with(0, true, 120.0, 25.0, 0.0);
    let x = signal(&mut g, 8.0);
    let mut rx = CquamReceiver::new();
    let (sums, audio) = run(&mut rx, &x, 4096);
    assert!(sums.iter().any(|s| s.contains("C-QUAM stereo")), "{sums:?}");
    let t = rx.telemetry();
    assert_eq!(t.state, 2, "{t:?}");
    assert!((t.cfo_hz - 120.0).abs() < 3.0, "{}", t.cfo_hz);
    assert!((t.pilot_pct - 5.0).abs() < 1.5, "{}", t.pilot_pct);
    // right tone (660 Hz) on the right, not on the left
    let r = tone(&audio, 1, 660.0);
    let l = tone(&audio, 0, 660.0);
    assert!(r > 0.25, "right {r}");
    assert!(l < 0.1 * r, "left {l} right {r}");
}

#[test]
fn plain_am_is_mono() {
    let mut g = CquamGen::with(1, false, -50.0, 30.0, 0.0);
    let x = signal(&mut g, 6.0);
    let mut rx = CquamReceiver::new();
    let (sums, audio) = run(&mut rx, &x, 4096);
    assert!(sums.iter().any(|s| s.contains("mono")), "{sums:?}");
    assert_eq!(rx.telemetry().state, 1);
    let l = tone(&audio, 0, 440.0);
    let r = tone(&audio, 1, 440.0);
    assert!(l > 0.1 && (l - r).abs() < 0.02 * l, "{l} {r}");
}

#[test]
fn low_snr_threshold() {
    // stereo still found at 12 dB C/N with fading
    let mut g = CquamGen::with(0, false, 30.0, 12.0, 0.3);
    let x = signal(&mut g, 10.0);
    let mut rx = CquamReceiver::new();
    let (sums, _) = run(&mut rx, &x, 4096);
    assert!(sums.iter().any(|s| s.contains("C-QUAM stereo")), "{sums:?}");
}

#[test]
fn noise_only_stays_unlocked() {
    let mut g = CquamGen::with(2, false, 0.0, 20.0, 0.0);
    let x = signal(&mut g, 4.0);
    let mut rx = CquamReceiver::new();
    let (sums, _) = run(&mut rx, &x, 4096);
    assert!(sums.is_empty(), "{sums:?}");
    assert_eq!(rx.telemetry().state, 0);
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let mut g = CquamGen::with(0, false, 80.0, 25.0, 0.0);
    let x = signal(&mut g, 4.0);
    let mut prev: Option<Vec<String>> = None;
    for b in [1, 37, 4096] {
        let mut rx = CquamReceiver::new();
        let (sums, _) = run(&mut rx, &x, b);
        if let Some(p) = &prev {
            assert_eq!(p, &sums);
        }
        prev = Some(sums);
    }
    assert!(prev.unwrap().iter().any(|s| s.contains("stereo")));
}

#[test]
fn garbage_does_not_panic() {
    let mut rx = CquamReceiver::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut n = crate::util::Noise::new(5);
    let mut x: Vec<Complex32> = (0..50_000)
        .map(|_| Complex32::new(n.gauss() * 100.0, n.gauss()))
        .collect();
    x[10] = Complex32::new(f32::NAN, 1.0);
    x[20] = Complex32::new(f32::INFINITY, f32::NEG_INFINITY);
    rx.process(&x, &mut out);
    for v in [Complex32::new(f32::NAN, f32::NAN); 1000] {
        rx.process(&[v], &mut out);
    }
    let _ = rx.status();
    assert!(rx.set_param("width", "20000").is_err());
    assert!(rx.set_param("width", "8000").is_ok());
    assert!(rx.set_param("stereo", "mono").is_ok());
    rx.reset();
}
