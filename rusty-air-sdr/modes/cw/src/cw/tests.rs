// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! CW tests: the four-station test band through the skimmer, offsets, single frequency, whole span, bad input,
//! block sizes.

use super::signal::{CwGen, CwSignal, test_signals};
use super::{CwReceiver, RATE};
use crate::common::{Collected, abuse, feed_blocks, generate};
use rusty_air_sdr_core::Receiver;

fn run(rx: &mut CwReceiver, g: &mut CwGen, sec: f64, block: usize) -> Collected {
    let x = generate(g, (sec * RATE) as usize);
    let mut c = Collected::default();
    feed_blocks(rx, &x, block, &mut c);
    c
}

fn calls(c: &Collected) -> Vec<String> {
    c.decodes
        .iter()
        .filter_map(|d| {
            d.fields
                .iter()
                .find(|(k, _)| k == "callsign")
                .map(|(_, v)| v.clone())
        })
        .collect()
}

#[test]
fn test_band_decodes_every_station() {
    let mut g = CwGen::new(RATE, test_signals(), 0.02, 3);
    let mut rx = CwReceiver::new();
    let c = run(&mut rx, &mut g, 30.0, 4096);
    let text = c.channel_text();
    let all: String = text.iter().map(|(k, t)| format!("[{k}] {t}\n")).collect();
    for w in ["LY2ABC", "DL1XYZ", "G4ABC", "OK1XX", "599"] {
        assert!(all.contains(w), "{w} missing in\n{all}");
    }
    let cs = calls(&c);
    for w in ["LY2ABC", "DL1XYZ", "G4ABC", "OK1XX"] {
        assert!(cs.iter().any(|c| c == w), "no spot {w}: {cs:?}");
    }
    assert!(rx.status().locked);
    assert!(!c.tables.is_empty());
}

#[test]
fn weak_signal_at_3db_in_500hz() {
    // threshold: a 20 WPM station at +3 dB in 500 Hz is still read
    let s = CwSignal {
        offset_hz: 1234.0,
        snr_db: 3.0,
        text: "CQ DE LY2ABC LY2ABC K".into(),
        ..CwSignal::default()
    };
    let mut g = CwGen::new(RATE, vec![s], 0.02, 9);
    let mut rx = CwReceiver::new();
    let c = run(&mut rx, &mut g, 24.0, 4096);
    assert!(calls(&c).iter().any(|c| c == "LY2ABC"), "{}", c.all_text());
}

#[test]
fn speed_change_and_drift() {
    // 12 then 40 WPM from one station that drifts 30 Hz a minute
    let mut a = CwSignal {
        offset_hz: -2000.0,
        wpm: 12.0,
        text: "CQ DE OK1XX OK1XX K".into(),
        repeat: false,
        drift_hz_per_min: 30.0,
        ..CwSignal::default()
    };
    let mut g1 = CwGen::new(RATE, vec![a.clone()], 0.02, 4);
    let mut rx = CwReceiver::new();
    let mut c = run(&mut rx, &mut g1, CwGen::message_sec(&a) + 1.5, 1000);
    a.wpm = 40.0;
    a.text = "DL1XYZ DE OK1XX TU 73 DL1XYZ".into();
    a.start_sec = 0.0;
    a.offset_hz = -1990.0;
    let mut g2 = CwGen::new(RATE, vec![a.clone()], 0.02, 5);
    let c2 = run(&mut rx, &mut g2, CwGen::message_sec(&a) + 2.0, 1000);
    c.text.extend(c2.text);
    c.decodes.extend(c2.decodes);
    let cs = calls(&c);
    assert!(cs.iter().any(|c| c == "OK1XX"), "{}", c.all_text());
    assert!(cs.iter().any(|c| c == "DL1XYZ"), "{}", c.all_text());
}

#[test]
fn single_frequency_and_whole_span() {
    let sigs = vec![
        CwSignal {
            offset_hz: 900.0,
            text: "CQ DE LY2ABC K".into(),
            ..CwSignal::default()
        },
        CwSignal {
            offset_hz: -15_000.0,
            text: "CQ DE G4ABC K".into(),
            ..CwSignal::default()
        },
    ];
    // single: only the focus
    let mut rx = CwReceiver::new();
    rx.set_param("focus", "905").unwrap();
    rx.set_param("single", "true").unwrap();
    let mut g = CwGen::new(RATE, sigs.clone(), 0.02, 6);
    let c = run(&mut rx, &mut g, 14.0, 4096);
    let cs = calls(&c);
    assert!(
        cs.contains(&"LY2ABC".to_string()) && !cs.contains(&"G4ABC".to_string()),
        "{cs:?}"
    );
    // whole span: -15 kHz is outside the window, found by the slice skimmers
    let mut rx = CwReceiver::new();
    rx.set_param("span", "whole").unwrap();
    let mut g = CwGen::new(RATE, sigs.clone(), 0.02, 6);
    let c = run(&mut rx, &mut g, 14.0, 4096);
    let cs = calls(&c);
    assert!(
        cs.contains(&"LY2ABC".to_string()) && cs.contains(&"G4ABC".to_string()),
        "{cs:?}"
    );
    // the default window does not reach -15 kHz
    let mut rx = CwReceiver::new();
    let mut g = CwGen::new(RATE, sigs.clone(), 0.02, 6);
    let c = run(&mut rx, &mut g, 14.0, 4096);
    assert!(!calls(&c).contains(&"G4ABC".to_string()));
    // the whole span at 192 kHz
    let mut rx = CwReceiver::with_rate(192_000.0);
    rx.set_param("span", "whole").unwrap();
    let far = vec![CwSignal {
        offset_hz: 61_000.0,
        text: "CQ DE 9A1AA K".into(),
        ..CwSignal::default()
    }];
    let mut g = CwGen::new(192_000.0, far, 0.02, 8);
    let x = generate(&mut g, 192_000 * 12);
    let mut c = Collected::default();
    feed_blocks(&mut rx, &x, 8192, &mut c);
    assert!(calls(&c).contains(&"9A1AA".to_string()), "{}", c.all_text());
}

#[test]
fn block_sizes_give_the_same_text() {
    let s = vec![CwSignal {
        offset_hz: 600.0,
        wpm: 30.0,
        text: "TEST LY2ABC".into(),
        snr_db: 15.0,
        ..CwSignal::default()
    }];
    let mut want = None;
    for b in [1usize, 37, 4096] {
        let mut g = CwGen::new(RATE, s.clone(), 0.02, 2);
        let mut rx = CwReceiver::new();
        let c = run(&mut rx, &mut g, 8.0, b);
        let t = c.all_text();
        assert!(t.contains("LY2ABC"), "{t}");
        match &want {
            None => want = Some(t),
            Some(w) => assert_eq!(w, &t),
        }
    }
}

#[test]
fn noise_and_bad_input() {
    let mut rx = CwReceiver::new();
    let mut g = CwGen::new(RATE, Vec::new(), 0.02, 2);
    let c = run(&mut rx, &mut g, 10.0, 4096);
    assert!(c.decodes.is_empty());
    abuse(&mut rx, RATE);
    for (k, v) in [
        ("span", "whole"),
        ("window", "99999"),
        ("threshold", "x"),
        ("nope", "1"),
    ] {
        let _ = rx.set_param(k, v);
    }
    abuse(&mut rx, RATE);
}
