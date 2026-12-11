// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::{Collected, abuse, feed_blocks, generate};

fn run(g: &mut Mt63Gen, sec: f64, block: usize) -> Collected {
    let x = generate(g, (sec * RATE) as usize);
    let mut rx = Mt63Receiver::new();
    let mut c = Collected::default();
    feed_blocks(&mut rx, &x, block, &mut c);
    c
}

#[test]
fn test_station() {
    // MT63-1000 short at 1500 Hz, 3 dB in 1 kHz (-2 dB in 3 kHz); about 0 dB is the limit
    let mut g = Mt63Gen::new(TEST_TEXT, 1000, false, 1500.0, 3.0, 3);
    let c = run(&mut g, 25.0, 4096);
    let t = c.all_text();
    assert!(t.contains("DE LY2ABC LY2ABC KO24 MT63 TEST PSE K"), "{t}");
    assert!(c.decodes.iter().any(|d| d.summary.contains("LY2ABC KO24")));
}

#[test]
fn modes_offset_clock_drift() {
    // 500 Hz long interleave and 2000 Hz short: 23 Hz off the nominal centre, 100 ppm clock error, 3 Hz a minute drift
    for (bw, long, centre, sec) in [(2000u32, false, 1823.0, 20.0), (500, true, 1123.0, 50.0)] {
        let mut g = Mt63Gen::new(TEST_TEXT, bw, long, centre, 6.0, bw as u64);
        g.clock_ppm = 100.0;
        g.drift_hz_min = 3.0;
        let c = run(&mut g, sec, 4096);
        let t = c.all_text();
        assert!(t.contains("LY2ABC KO24 MT63 TEST"), "{bw}: {t}");
    }
}

#[test]
fn block_sizes() {
    let mut g = Mt63Gen::new(TEST_TEXT, 1000, false, 1500.0, 10.0, 21);
    let x = generate(&mut g, (14.0 * RATE) as usize);
    let mut r = Vec::new();
    for b in [1usize, 37, 4096] {
        let mut rx = Mt63Receiver::new();
        let mut c = Collected::default();
        feed_blocks(&mut rx, &x, b, &mut c);
        assert!(c.all_text().contains("LY2ABC"), "{b}: {}", c.all_text());
        r.push((
            c.all_text(),
            c.decodes
                .iter()
                .map(|d| d.summary.clone())
                .collect::<Vec<_>>(),
        ));
    }
    assert_eq!(r[0], r[1]);
    assert_eq!(r[0], r[2]);
}

#[test]
fn noise_and_bad_input() {
    let mut rx = Mt63Receiver::new();
    abuse(&mut rx, RATE);
    let mut g = Mt63Gen::new("", 1000, false, 1500.0, -200.0, 4);
    let c = run(&mut g, 20.0, 4096);
    assert!(
        c.decodes.is_empty() && c.all_text().trim().is_empty(),
        "{}",
        c.all_text()
    );
}
