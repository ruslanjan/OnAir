// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Tests of the overlap search (`demod/cancel.rs`): a weaker reply that starts inside a stronger one, or a weaker reply
//! that a stronger one hides after its start, decodes after the subtraction of the stronger one.

use super::AdsbReceiver;
use super::signal::{self, Rng};
use onair_core::{Complex32, Receiver, RxOutput};

/// `overlap`: the subtraction and the separation slicer on or off. The callsigns decoded from a strong frame at 10 ms and a weak frame (`weak_amp`, carrier offset `freq_hz`, phase `ph`)
/// `delay_us` after it (before it when negative), in noise 30 dB below the strong frame.
fn decode_pair(
    overlap: (bool, bool),
    weak_amp: f32,
    delay_us: f64,
    freq_hz: f64,
    ph: f64,
    seed: u64,
) -> (Vec<String>, (u64, u64)) {
    let len = 30_000;
    let strong = signal::encode_ident(0x4CA1FA, "STRONG1");
    let weak = signal::encode_ident(0x3C6544, "WEAK22");
    let mut sig = signal::frame_signal(&strong, 112, 0.5, 10_000.0, len);
    let w = signal::frame_signal(&weak, 112, weak_amp, 10_000.0 + delay_us, len);
    for (n, (s, v)) in sig.iter_mut().zip(w).enumerate() {
        let a = ph + std::f64::consts::TAU * freq_hz * n as f64 / 2e6;
        *s += v * Complex32::from_polar(1.0, a as f32);
    }
    let mut rng = Rng::new(seed);
    let sd = (0.25f32 / 1000.0 / 2.0).sqrt();
    let mut gauss = || {
        let u = rng.uni().max(1e-300);
        ((-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * rng.uni()).cos()) as f32 * sd
    };
    for v in sig.iter_mut() {
        *v += Complex32::new(gauss(), gauss());
    }
    let mut rx = AdsbReceiver::new();
    (rx.demod.overlap, rx.demod.separate) = overlap;
    let mut out = RxOutput::default();
    rx.process(&sig, &mut out);
    let calls = out
        .decodes
        .iter()
        .filter_map(|d| d.fields.iter().find(|(k, _)| k == "callsign").map(|(_, v)| v.clone()))
        .collect();
    (calls, rx.demod.overlap_counts())
}

/// Weak frames decoded, strong frames decoded and tries, in a set of delays, phases and carrier offsets; panics on a
/// decode that was not sent.
fn weak_decodes(overlap: (bool, bool), weak_amp: f32, delays: &[f64]) -> (usize, usize, usize) {
    let (mut found, mut strong, mut total) = (0, 0, 0);
    for (i, &delay) in delays.iter().enumerate() {
        for (k, &(freq, ph)) in [(25e3, 1.0), (60e3, 2.5), (-110e3, 4.0), (170e3, 5.5)]
            .iter()
            .enumerate()
        {
            let (d, _) = decode_pair(overlap, weak_amp, delay, freq, ph, (i * 7 + k) as u64);
            assert!(d.iter().all(|c| c == "STRONG1" || c == "WEAK22"), "{d:?}");
            assert!(d.len() <= 2, "{d:?}");
            strong += d.iter().filter(|c| *c == "STRONG1").count();
            found += d.iter().filter(|c| *c == "WEAK22").count();
            total += 1;
        }
    }
    (found, strong, total)
}

#[test]
fn weak_reply_inside_a_strong_one_decodes_after_subtraction() {
    let delays = [17.3, 31.0, 48.6, 66.2, 83.9];
    let (on, strong_on, total) = weak_decodes((true, true), 0.15, &delays);
    let (off, strong_off, _) = weak_decodes((false, false), 0.15, &delays);
    assert!(
        strong_on >= strong_off,
        "strong frames: overlap {strong_on}, without {strong_off}"
    );
    eprintln!("weak inside: overlap {on} of {total}, without {off}");
    assert!(on * 10 >= total * 8, "overlap {on} of {total}");
    assert!(on >= off + total / 2, "overlap {on}, without {off}");
}

#[test]
fn weak_reply_before_a_strong_one_is_tried_again() {
    let delays = [-21.4, -42.7, -63.1];
    let (on, strong_on, total) = weak_decodes((true, true), 0.15, &delays);
    let (off, strong_off, _) = weak_decodes((false, false), 0.15, &delays);
    assert!(
        strong_on >= strong_off,
        "strong frames: overlap {strong_on}, without {strong_off}"
    );
    eprintln!("weak before: overlap {on} of {total}, without {off}");
    assert!(on * 10 >= total * 7, "overlap {on} of {total}");
    assert!(on >= off + total / 2, "overlap {on}, without {off}");
}

#[test]
fn a_frame_alone_decodes_once() {
    for seed in 0..5 {
        let (d, (cancelled, recovered)) = decode_pair((true, true), 0.0, 40.0, 0.0, 0.0, seed);
        assert_eq!(d, ["STRONG1"]);
        assert_eq!((cancelled, recovered), (1, 0));
    }
}

#[test]
fn separation_slicer_decodes_replies_of_near_level() {
    // two replies 6 to 8 dB apart, the weaker one inside the stronger one: no decode is wrong (weak_decodes checks it),
    // and the separation slicer adds decodes
    let delays = [9.7, 23.1, 36.4, 51.8, 72.5];
    let (mut on, mut off) = (0, 0);
    for amp in [0.2, 0.25] {
        let (w_on, s_on, total) = weak_decodes((true, true), amp, &delays);
        let (w_off, s_off, _) = weak_decodes((true, false), amp, &delays);
        eprintln!("amp {amp}: separation strong {s_on} weak {w_on}; without strong {s_off} weak {w_off}; of {total}");
        on += w_on + s_on;
        off += w_off + s_off;
    }
    assert!(on > off, "separation {on}, without {off}");
}
