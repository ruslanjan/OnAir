// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::testutil::*;

/// (SINAD of the 1 kHz tone, its amplitude) of one channel of the audio after the first second
fn sinad(a: &[f32], ch: usize) -> (f64, f64) {
    let v: Vec<f64> = a
        .iter()
        .skip(ch)
        .step_by(2)
        .skip(48_000)
        .map(|&x| x as f64)
        .collect();
    let n = v.len() as f64;
    if n < 1000.0 {
        return (-99.0, 0.0);
    }
    let mean = v.iter().sum::<f64>() / n;
    let (mut c, mut s, mut tot) = (0.0, 0.0, 0.0);
    for (i, x) in v.iter().enumerate() {
        let w = 2.0 * PI * 1000.0 * i as f64 / 48_000.0;
        c += (x - mean) * w.cos();
        s += (x - mean) * w.sin();
        tot += (x - mean).powi(2);
    }
    let tone = 2.0 * (c * c + s * s) / n / n;
    let rest = (tot / n - tone).max(1e-12);
    (
        10.0 * (tone.max(1e-12) / rest).log10(),
        2.0 * (c * c + s * s).sqrt() / n,
    )
}

/// Runs the receiver and collects the audio.
fn go(x: &[C32], fs: f64) -> (rusty_air_sdr_core::RxOutput, Vec<f32>) {
    let mut rx = X40Rx::new(ID, Kind::Measure, fs, Box::<StlLink>::default());
    let mut audio = Vec::new();
    let mut last = rusty_air_sdr_core::RxOutput::default();
    for c in x.chunks(4096) {
        let mut o = rusty_air_sdr_core::RxOutput::default();
        rx.process(c, &mut o);
        if let Some(a) = o.audio.take() {
            audio.extend(a.samples);
        }
        last.text.extend(o.text);
        last.tables.extend(o.tables);
    }
    (last, audio)
}

#[test]
fn composite_and_mono() {
    for (dev, off) in [(60_000.0, 0.0), (75_000.0, 25_000.0), (60_000.0, -40_000.0)] {
        let x = link_signal(
            &Link {
                dev,
                offset: off,
                cnr_db: 45.0,
                ..Link::default()
            },
            RATE,
            3.0,
        );
        let (o, a) = go(&x, RATE);
        assert_eq!(
            fact(&o, "what is this"),
            "composite (stereo multiplex)",
            "{dev} {off}: {}",
            status_text(&o)
        );
        assert!(fact(&o, "pilot 19 kHz").starts_with("locked"));
        assert!(fact(&o, "RDS").starts_with("present"));
        let pk = fact_num(&o, "peak deviation");
        assert!(
            pk > 0.85 * dev / 1000.0 && pk < 1.2 * dev / 1000.0,
            "{dev}: peak {pk}"
        );
        assert!(
            (fact_num(&o, "carrier offset") * 1000.0 - off).abs() < 3000.0,
            "{}",
            fact(&o, "carrier offset")
        );
        let (s, amp) = sinad(&a, 0);
        // C/N 45 dB in 200 kHz: the 1 kHz tone at > 30 dB SINAD, at its level (0.8 of full scale where 100 % is the deviation setting)
        assert!(s > 30.0, "{dev} {off}: SINAD {s:.1}");
        assert!(
            (amp - 0.8 * dev / 60_000.0).abs() < 0.12,
            "{dev}: amplitude {amp:.2}"
        );
    }
    for off in [0.0, 30_000.0] {
        let x = link_signal(
            &Link {
                dev: 40_000.0,
                stereo: false,
                rds: false,
                offset: off,
                cnr_db: 45.0,
                ..Link::default()
            },
            RATE,
            3.0,
        );
        let (o, a) = go(&x, RATE);
        assert!(
            fact(&o, "what is this").starts_with("mono"),
            "{off}: {}",
            fact(&o, "what is this")
        );
        assert_eq!(fact(&o, "pilot 19 kHz"), "absent");
        assert!(sinad(&a, 0).0 > 30.0);
    }
}

#[test]
fn stereo_separation_and_threshold() {
    // left only: the right channel holds the tone at least 20 dB lower
    let x = link_signal(
        &Link {
            left: 0.8,
            right: 0.0,
            cnr_db: 45.0,
            ..Link::default()
        },
        RATE,
        3.0,
    );
    let (_, a) = go(&x, RATE);
    let (_, al) = sinad(&a, 0);
    let (_, ar) = sinad(&a, 1);
    assert!(al > 0.5 && ar < 0.1 * al, "left {al:.3} right {ar:.3}");
    // C/N 20 dB in 200 kHz: still named composite stereo
    let x = link_signal(
        &Link {
            cnr_db: 20.0,
            ..Link::default()
        },
        RATE,
        3.0,
    );
    let (o, _) = go(&x, RATE);
    assert_eq!(
        fact(&o, "what is this"),
        "composite (stereo multiplex)",
        "{}",
        status_text(&o)
    );
}

#[test]
fn noise_digital_blocks() {
    for (pw, seed) in [(1e-6, 11u64), (1.0, 12), (100.0, 13)] {
        let mut x = vec![C32::new(0.0, 0.0); (RATE * 3.0) as usize];
        add_noise(&mut x, (pw / 2.0f64).sqrt(), seed);
        let (o, _) = go(&x, RATE);
        assert_eq!(fact(&o, "what is this"), "nothing", "noise {pw}");
        assert!(o.text.is_empty(), "noise {pw}: {:?}", o.text);
    }
    for over in [10.0, 20.0] {
        let x = digital(RATE, 2.0, 220_000.0, over, 21);
        let (o, _) = go(&x, RATE);
        assert_eq!(
            fact(&o, "what is this"),
            "digital-unknown",
            "{over}: {}",
            status_text(&o)
        );
    }
    let x = link_signal(
        &Link {
            cnr_db: 40.0,
            ..Link::default()
        },
        RATE,
        1.5,
    );
    let want = events(&run(receiver().as_mut(), &x, 4096));
    assert!(!want.is_empty());
    for b in [1, 37] {
        assert_eq!(events(&run(receiver().as_mut(), &x, b)), want, "block {b}");
    }
    let mut rx = receiver();
    assert!(rx.set_param("deemphasis", "50").is_ok());
    assert!(rx.set_param("deviation_khz", "abc").is_err());
    robustness(receiver(), RATE);
}
