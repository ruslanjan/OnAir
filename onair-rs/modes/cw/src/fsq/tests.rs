// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::{Collected, abuse, feed_blocks, generate};

fn run(g: &mut FsqGen, sec: f64, block: usize) -> Collected {
    let x = generate(g, (sec * RATE) as usize);
    let mut rx = FsqReceiver::new();
    let mut c = Collected::default();
    feed_blocks(&mut rx, &x, block, &mut c);
    c
}

fn has_msg(c: &Collected) -> bool {
    c.decodes
        .iter()
        .any(|d| d.summary.contains("LY2ABC -> LY2XYZ?") && d.summary.contains("snr please"))
}

#[test]
fn parse() {
    let m = parse_line(&format!(
        "LY2ABC:{} LY2XYZ? how are you",
        kbd33::crc8hex("LY2ABC")
    ));
    assert_eq!(
        (m.from.as_str(), m.crc_ok, m.to.as_str(), m.trigger),
        ("LY2ABC", true, "LY2XYZ", '?')
    );
    assert_eq!(m.text, "how are you");
    assert!(!parse_line("LY2ABC:00 allcall hello").crc_ok || kbd33::crc8hex("LY2ABC") == "00");
    assert_eq!(parse_line("LY2ABC:00 allcall hello").to, "allcall");
}

#[test]
fn test_station() {
    // 3 baud at 1500 Hz, 3 dB in the 290 Hz band (-7 dB in 3 kHz); about 0 dB is the limit
    let mut g = FsqGen::new(&test_text(), 2, 1500.0, 3.0, 3);
    let c = run(&mut g, 50.0, 4096);
    let t = c.all_text();
    assert!(has_msg(&c), "{t}\n{:?}", c.decodes);
}

#[test]
fn speeds_offset_clock_drift() {
    // every speed is found by itself; tones off the 8.79 Hz grid, 100 ppm clock error, 2 Hz a minute drift
    for (speed, sec) in [(4usize, 35.0), (1, 60.0)] {
        let mut g = FsqGen::new(&test_text(), speed, 2213.7, 10.0, 7 + speed as u64);
        g.clock_ppm = 100.0;
        g.drift_hz_min = 2.0;
        let c = run(&mut g, sec, 4096);
        assert!(
            has_msg(&c),
            "speed {speed}: {}\n{:?}",
            c.all_text(),
            c.decodes
        );
    }
}

#[test]
fn block_sizes() {
    let mut g = FsqGen::new(&test_text(), 3, 900.0, 12.0, 11);
    let x = generate(&mut g, (30.0 * RATE) as usize);
    let mut texts = Vec::new();
    for b in [1usize, 37, 4096] {
        let mut rx = FsqReceiver::new();
        let mut c = Collected::default();
        feed_blocks(&mut rx, &x, b, &mut c);
        assert!(has_msg(&c), "block {b}: {}", c.all_text());
        texts.push((
            c.all_text(),
            c.decodes
                .iter()
                .map(|d| d.summary.clone())
                .collect::<Vec<_>>(),
        ));
    }
    assert_eq!(texts[0], texts[1]);
    assert_eq!(texts[0], texts[2]);
}

#[test]
fn noise_and_bad_input() {
    let mut rx = FsqReceiver::new();
    abuse(&mut rx, RATE);
    let mut g = FsqGen::new("", 2, 1500.0, -100.0, 5);
    g.tones.clear();
    let c = run(&mut g, 30.0, 4096);
    assert!(c.decodes.is_empty());
}
