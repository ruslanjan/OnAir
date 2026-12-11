// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use crate::kbd33;
use crate::rx::*;
use rusty_air_sdr_core::Receiver;
use rusty_air_sdr_mode_cw::common::{Collected, abuse, feed_blocks, generate};

fn run(g: &mut IfkpGen, sec: f64, block: usize) -> Collected {
    let x = generate(g, (sec * RATE) as usize);
    let mut rx = IfkpReceiver::new();
    let mut c = Collected::default();
    feed_blocks(&mut rx, &x, block, &mut c);
    c
}

fn has_line(c: &Collected, text: &str) -> bool {
    c.decodes.iter().any(|d| d.summary == text.trim())
}

#[test]
fn test_station() {
    // the C++ test station: speed 1.0 (3.9 baud) at 1500 Hz, here at 3 dB in the 387 Hz band (-6 dB in 3 kHz)
    let mut g = IfkpGen::new(TEST_TEXT, 1, 1500.0, 3.0, 3);
    let c = run(&mut g, 40.0, 4096);
    assert!(has_line(&c, TEST_TEXT), "{}\n{:?}", c.all_text(), c.decodes);
    let d = c.decodes.iter().find(|d| has_line(&c, &d.summary)).unwrap();
    assert!(
        d.fields
            .iter()
            .any(|(k, v)| k == "callsigns" && v.contains("LY2ABC"))
    );
    assert!(d.fields.iter().any(|(k, v)| k == "speed" && v == "1.0"));
}

#[test]
fn speeds_offset_clock_drift() {
    // each speed found by itself; tones off the 11.7 Hz grid, 100 ppm clock error, 2 Hz a minute drift, 10 dB
    for (speed, sec, centre) in [(2usize, 30.0, 2213.7), (0, 75.0, 811.3)] {
        let mut g = IfkpGen::new(TEST_TEXT, speed, centre, 10.0, 7 + speed as u64);
        g.clock_ppm = 100.0;
        g.drift_hz_min = 2.0;
        let c = run(&mut g, sec, 4096);
        assert!(
            has_line(&c, TEST_TEXT),
            "speed {speed}: {}\n{:?}",
            c.all_text(),
            c.decodes
        );
        let want = kbd33::SPEED_NAMES[speed];
        assert!(
            c.decodes
                .iter()
                .all(|d| d.fields.iter().any(|(k, v)| k == "speed" && v == want))
        );
    }
}

#[test]
fn speed_setting() {
    let mut rx = IfkpReceiver::new();
    assert!(rx.set_param("speed", "2.0").is_ok());
    assert!(rx.set_param("speed", "9").is_err());
    assert!(rx.set_param("nope", "1").is_err());
    assert_eq!(rx.params()[0].value, "2.0");
    rx.set_param("speed", "auto").unwrap();
    assert_eq!(rx.params()[0].value, "auto");
}

#[test]
fn block_sizes() {
    let mut g = IfkpGen::new(TEST_TEXT, 2, 900.0, 12.0, 11);
    let x = generate(&mut g, (25.0 * RATE) as usize);
    let mut outs = Vec::new();
    for b in [1usize, 37, 4096] {
        let mut rx = IfkpReceiver::new();
        let mut c = Collected::default();
        feed_blocks(&mut rx, &x, b, &mut c);
        assert!(has_line(&c, TEST_TEXT), "block {b}: {}", c.all_text());
        outs.push((
            c.all_text(),
            c.decodes
                .iter()
                .map(|d| d.summary.clone())
                .collect::<Vec<_>>(),
        ));
    }
    assert_eq!(outs[0], outs[1]);
    assert_eq!(outs[0], outs[2]);
}

#[test]
fn noise_and_bad_input() {
    let mut rx = IfkpReceiver::new();
    abuse(&mut rx, RATE);
    let mut g = IfkpGen::new("", 1, 1500.0, -100.0, 5);
    g.tones.clear();
    let c = run(&mut g, 30.0, 4096);
    assert!(c.decodes.is_empty(), "{:?}", c.decodes);
}
