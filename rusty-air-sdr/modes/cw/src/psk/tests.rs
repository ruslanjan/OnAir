// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! PSK31 tests: the test band, QPSK, offsets, weak signals, block sizes, bad input.

use super::signal::{PskGen, PskSignal, test_signals};
use super::{Modulation, PskReceiver};
use crate::common::{Collected, RATE, abuse, feed_blocks, generate};
use rusty_air_sdr_core::Receiver;

fn run(rx: &mut PskReceiver, sigs: Vec<PskSignal>, sec: f64, block: usize, seed: u64) -> Collected {
    let mut g = PskGen::new(RATE, sigs, 0.02, seed);
    let x = generate(&mut g, (sec * RATE) as usize);
    let mut c = Collected::default();
    feed_blocks(rx, &x, block, &mut c);
    c
}

#[test]
fn test_band() {
    let mut rx = PskReceiver::new();
    let c = run(&mut rx, test_signals(), 30.0, 4096, 1);
    let all: String = c
        .channel_text()
        .into_iter()
        .map(|(_, t)| t + "\n")
        .collect();
    for w in [
        "CQ CQ CQ DE LY2ABC LY2ABC KO24",
        "NAME JOHN QTH LONDON",
        "CQ TEST DE OK1XX",
        "TNX FER QSO 73",
    ] {
        assert!(all.contains(w), "{w} missing:\n{:?}", c.channel_text());
    }
    assert!(c.decodes.iter().any(|d| d.summary.contains("LY2ABC")));
    assert!(rx.status().locked);
}

#[test]
fn weak_bpsk31_and_offsets() {
    // 10 dB in 31 Hz (-9 dB in 2500 Hz), 80 ppm clock error, a drifting carrier
    let s = PskSignal {
        offset_hz: 1817.3,
        snr_db: 10.0,
        clock_ppm: 80.0,
        drift_hz_per_min: 6.0,
        text: "CQ CQ DE LY2ABC LY2ABC PSE K\n".into(),
        ..PskSignal::default()
    };
    let mut rx = PskReceiver::new();
    let c = run(&mut rx, vec![s], 30.0, 4096, 2);
    assert!(
        c.channel_text()[0].1.contains("DE LY2ABC LY2ABC"),
        "{:?}",
        c.channel_text()
    );
}

/// Signals that only the slow carrier detect opens: 8 dB in the baud rate (BPSK31) and 9 dB (QPSK31, which needed
/// 13 dB before the decoder's fit opened the DCD).
#[test]
fn weak_signals_open_the_slow_dcd() {
    for (m, snr, seed) in [(Modulation::Bpsk31, 8.0, 11), (Modulation::Qpsk31, 9.0, 12)] {
        let s = PskSignal {
            offset_hz: 1217.3,
            mode: m,
            snr_db: snr,
            text: "CQ CQ DE LY2ABC LY2ABC PSE K\nCQ CQ DE LY2ABC LY2ABC PSE K\n".into(),
            start_sec: 2.0,
            ..PskSignal::default()
        };
        let mut rx = PskReceiver::new();
        rx.set_mode(m);
        let c = run(&mut rx, vec![s], 40.0, 4096, seed);
        assert!(
            c.all_text().contains("DE LY2ABC LY2ABC"),
            "{m:?}: {:?}",
            c.channel_text()
        );
    }
}

/// A decoder put on a frequency with only noise prints next to nothing, in every modulation.
#[test]
fn a_decoder_on_noise_stays_quiet() {
    for m in [Modulation::Bpsk31, Modulation::Qpsk31, Modulation::Qpsk63] {
        let mut rx = PskReceiver::new();
        rx.set_mode(m);
        rx.set_param("focus", "1500").unwrap();
        let c = run(&mut rx, Vec::new(), 120.0, 4096, 13);
        let n = c.all_text().chars().filter(|c| !c.is_whitespace()).count();
        assert!(
            n <= 8,
            "{m:?}: {n} characters from noise: {:?}",
            c.channel_text()
        );
    }
}

#[test]
fn qpsk_and_fast_modes() {
    for (m, snr) in [
        (Modulation::Qpsk31, 16.0),
        (Modulation::Qpsk63, 16.0),
        (Modulation::Bpsk63, 10.0),
        (Modulation::Bpsk125, 12.0),
        (Modulation::Bpsk250, 12.0),
        (Modulation::Qpsk125, 16.0),
    ] {
        let s = PskSignal {
            offset_hz: 1400.0,
            mode: m,
            snr_db: snr,
            text: "OK1XX DE SP5AB TNX FER QSO 73\n".into(),
            ..PskSignal::default()
        };
        let mut rx = PskReceiver::new();
        rx.set_mode(m);
        let c = run(&mut rx, vec![s], 16.0, 4096, 3);
        assert!(
            c.all_text().contains("TNX FER QSO 73"),
            "{m:?}: {:?}",
            c.channel_text()
        );
    }
}

#[test]
fn lower_sideband_window() {
    let s = PskSignal {
        offset_hz: -1500.0,
        text: "CQ DE EA3XYZ K\n".into(),
        ..PskSignal::default()
    };
    let mut rx = PskReceiver::new();
    let c = run(&mut rx, vec![s.clone()], 10.0, 4096, 4);
    assert!(!c.all_text().contains("EA3XYZ"));
    let mut rx = PskReceiver::new();
    rx.set_param("window", "both sidebands").unwrap();
    let c = run(&mut rx, vec![s], 10.0, 4096, 4);
    assert!(c.all_text().contains("EA3XYZ"), "{:?}", c.channel_text());
}

#[test]
fn block_sizes() {
    let s = vec![PskSignal {
        offset_hz: 900.0,
        text: "TEST LY2ABC\n".into(),
        ..PskSignal::default()
    }];
    let mut want: Option<String> = None;
    for b in [1usize, 37, 4096] {
        let mut rx = PskReceiver::new();
        let c = run(&mut rx, s.clone(), 8.0, b, 5);
        let t = c.all_text();
        assert!(t.contains("TEST LY2ABC"), "{t}");
        if let Some(w) = &want {
            assert_eq!(w, &t);
        }
        want = Some(t);
    }
}

#[test]
fn noise_and_bad_input() {
    let mut rx = PskReceiver::new();
    let c = run(&mut rx, Vec::new(), 10.0, 4096, 6);
    assert!(c.decodes.len() <= 1, "{:?}", c.decodes);
    abuse(&mut rx, RATE);
    let _ = rx.set_param("mode", "QPSK63");
    abuse(&mut rx, RATE);
}
