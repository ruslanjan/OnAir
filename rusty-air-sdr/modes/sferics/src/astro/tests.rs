// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Tests of the radio astronomy mode: the hydrogen-line test signal through the receiver.

use super::*;

fn field(d: &Decode, k: &str) -> Option<f64> {
    d.fields
        .iter()
        .find(|f| f.0 == k)
        .and_then(|f| f.1.parse().ok())
}

/// Feeds secs of a generator (mixed by mix_hz) to the receiver; the decodes.
fn feed(rx: &mut AstroRx, g: &mut AstroGen, secs: f64, block: usize, mix_hz: f64) -> Vec<Decode> {
    let total = (secs * RATE) as usize;
    let mut buf = vec![Complex32::default(); block];
    let mut out = RxOutput::default();
    let mut dec = Vec::new();
    let mut done = 0;
    let w = 2.0 * PI * mix_hz / RATE;
    let mut ph = 0.0f64;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        if mix_hz != 0.0 {
            for v in buf[..n].iter_mut() {
                *v *= Complex32::new(ph.cos() as f32, ph.sin() as f32);
                ph = (ph + w) % (2.0 * PI);
            }
        }
        out.clear();
        rx.process(&buf[..n], &mut out);
        for i in &out.images {
            assert!(i.is_valid());
        }
        dec.append(&mut out.decodes);
        done += n;
    }
    dec
}

fn rx_with(n: usize, secs: f64, smooth: usize) -> AstroRx {
    let mut rx = AstroRx::new(RATE);
    rx.set_fft_size(n);
    rx.set_integration(secs);
    rx.set_param("smooth", &smooth.to_string()).unwrap();
    rx
}

#[test]
fn finds_the_line_at_minus_20_db() {
    // the C++ test line: 1 % of the noise per bin, 20 km/s wide, at -42 km/s; 16 s of 2.5 Msps, 1024 bins
    let mut rx = rx_with(1024, 16.0, 15);
    let mut g = AstroGen::new(RATE, Some(SYNTH_LINE_DB), 1);
    let d = feed(&mut rx, &mut g, 16.1, 65536, 0.0);
    assert_eq!(d.len(), 1);
    let v = field(&d[0], "velocity_kms").expect("line seen");
    assert!((v - SYNTH_LINE_KMS).abs() < 3.0, "{v}");
    assert!(field(&d[0], "snr").unwrap() >= 5.0);
    let pk = field(&d[0], "peak_pct").unwrap();
    assert!((pk - 1.0).abs() < 0.35, "{pk}");
}

#[test]
fn line_with_a_tuning_offset() {
    // the radio 50 kHz above the rest frequency: the line 50 kHz lower in the capture, the same velocity
    let mut rx = rx_with(2048, 4.0, 9);
    rx.set_tuning(HI_HZ + 50e3, 0.0);
    let mut g = AstroGen::new(RATE, Some(-13.0), 2);
    let d = feed(&mut rx, &mut g, 4.05, 4096, -50e3);
    let v = field(&d[0], "velocity_kms").expect("line seen");
    assert!((v - SYNTH_LINE_KMS).abs() < 3.0, "{v}");
}

#[test]
fn on_minus_off_with_a_reference() {
    let mut rx = rx_with(2048, 4.0, 9);
    rx.set_param("baseline", "-1").unwrap();
    let mut off = AstroGen::new(RATE, None, 3);
    let d = feed(&mut rx, &mut off, 4.05, 8192, 0.0);
    assert!(field(&d[0], "velocity_kms").is_none(), "{:?}", d[0]);
    rx.set_param("store_reference", "true").unwrap();
    rx.set_param("use_reference", "true").unwrap();
    let mut on = AstroGen::new(RATE, Some(-13.0), 4);
    let d = feed(&mut rx, &mut on, 4.0, 8192, 0.0);
    let d = d.last().unwrap();
    // no baseline fit: the reference takes the band shape off by itself
    let v = field(d, "velocity_kms").expect("line seen");
    assert!((v - SYNTH_LINE_KMS).abs() < 3.0, "{v}");
    let csv = rx.csv().unwrap();
    let s = dsp::from_csv(&csv).unwrap();
    assert_eq!(s.freq_hz.len(), 2048);
    assert!((s.centre_hz - HI_HZ).abs() < 1e-3);
}

#[test]
fn noise_only_shows_no_line() {
    let mut rx = rx_with(2048, 4.0, 9);
    let mut g = AstroGen::new(RATE, None, 5);
    let d = feed(&mut rx, &mut g, 8.1, 8192, 0.0);
    assert_eq!(d.len(), 2);
    for x in &d {
        assert!(field(x, "velocity_kms").is_none(), "{x:?}");
    }
}

#[test]
fn block_sizes_give_the_same_spectrum() {
    let run = |block| {
        let mut rx = rx_with(1024, 0.2, 1);
        let mut g = AstroGen::new(RATE, Some(-10.0), 6);
        let d = feed(&mut rx, &mut g, 0.45, block, 0.0);
        (d.len(), rx.latest().unwrap().spectrum.clone())
    };
    let a = run(4096);
    assert_eq!(a.0, 2);
    assert_eq!(a, run(37));
    assert_eq!(a, run(1));
}

#[test]
fn bad_input_does_not_panic() {
    let mut rx = rx_with(1024, 0.05, 3);
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut r = Rng::new(1);
    let v: Vec<Complex32> = (0..300_000)
        .map(|i| match i % 7 {
            0 => Complex32::new(f32::NAN, 0.0),
            1 => Complex32::new(f32::INFINITY, 1.0),
            _ => Complex32::new((r.gauss() * 1e30) as f32, 0.0),
        })
        .collect();
    rx.process(&v, &mut out);
    rx.set_tuning(f64::NAN, 0.0);
    assert!(rx.set_param("fft", "1000").is_err());
    rx.set_param("fft", "16384").unwrap();
    rx.process(&v, &mut out);
    let _ = rx.status();
    let empty = dsp::process(&[], &[], &Params::default());
    assert!(empty.peak.is_none());
    assert!(dsp::from_csv("garbage").is_none());
    rx.reset();
}
