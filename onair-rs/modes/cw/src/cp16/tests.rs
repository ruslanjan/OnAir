// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::{Collected, abuse, feed_blocks, generate};

fn run(g: &mut Cp16Gen, sec: f64, block: usize) -> Collected {
    let x = generate(g, (sec * RATE) as usize);
    let mut rx = Cp16Receiver::new();
    let mut c = Collected::default();
    feed_blocks(&mut rx, &x, block, &mut c);
    c
}

#[test]
fn test_text_upper() {
    // 15 Hz from 1000 Hz, 2 s a character, each carrier -6 dB in 2.5 kHz (about -10 dB is the limit)
    let mut g = Cp16Gen::new(TEST_TEXT, Params::default(), -6.0, 3);
    let c = run(&mut g, 75.0, 4096);
    let t = c.all_text();
    assert!(t.contains("DE BG1ABC"), "{t}");
    assert!(c.images > 0);
}

#[test]
fn lower_sideband_other_speed_clock() {
    // lower sideband, 19 Hz spacing from 1107 Hz (the CRAC sample), 2 s a character, a 300 ppm slow clock
    let p = Params {
        base_hz: 1107.0,
        spacing_hz: 19.0,
        char_sec: 2.0,
        lsb: true,
    };
    let mut g = Cp16Gen::new(TEST_TEXT, p, 10.0, 5);
    g.clock_ppm = 300.0;
    let c = run(&mut g, 60.0, 4096);
    let t = c.all_text();
    assert!(t.contains("DE BG1ABC"), "{t}");
    assert!(
        c.decodes.iter().any(|d| d
            .fields
            .iter()
            .any(|(k, v)| k == "sideband" && v == "lower")),
        "{:?}",
        c.decodes
    );
}

#[test]
fn block_sizes() {
    // 20 Hz spacing, 1.5 s a character
    let p = Params {
        char_sec: 1.5,
        spacing_hz: 20.0,
        ..Params::default()
    };
    let mut g = Cp16Gen::new(TEST_TEXT, p, 12.0, 8);
    let x = generate(&mut g, (40.0 * RATE) as usize);
    let mut r = Vec::new();
    for b in [1usize, 37, 4096] {
        let mut rx = Cp16Receiver::new();
        let mut c = Collected::default();
        feed_blocks(&mut rx, &x, b, &mut c);
        assert!(c.all_text().contains("BG1ABC"), "{b}: {}", c.all_text());
        r.push((
            c.all_text(),
            c.decodes
                .iter()
                .map(|d| d.summary.clone())
                .collect::<Vec<_>>(),
            c.images,
        ));
    }
    assert_eq!(r[0], r[1]);
    assert_eq!(r[0], r[2]);
}

#[test]
fn noise_and_bad_input() {
    let mut rx = Cp16Receiver::new();
    abuse(&mut rx, RATE);
    let mut g = Cp16Gen::new("", Params::default(), -100.0, 4);
    let c = run(&mut g, 30.0, 4096);
    assert!(
        c.decodes.is_empty() && c.all_text().trim().is_empty(),
        "{}",
        c.all_text()
    );
}
