// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::{Collected, abuse, feed_blocks, generate};

fn run(g: &mut RosGen, sec: f64, block: usize) -> Collected {
    let x = generate(g, (sec * RATE) as usize);
    let mut rx = RosReceiver::new();
    let mut c = Collected::default();
    feed_blocks(&mut rx, &x, block, &mut c);
    c
}

#[test]
fn sub_modes_detected() {
    // the reported physical layer at 0 dB in 2.5 kHz, 37 Hz off and drifting 0.2 Hz/s
    for (baud, id) in [(16.0, "ros16"), (8.0, "ros8"), (4.0, "ros4")] {
        let mut g = RosGen::new(RosKind::Ros, baud, 0.0, baud as u64);
        g.cfo_hz = 37.0;
        g.drift_hz_s = 0.2;
        let c = run(&mut g, 20.0, 4096);
        assert!(
            c.decodes
                .iter()
                .any(|d| d.fields.iter().any(|(k, v)| k == "sub_mode" && v == id)),
            "{baud}: {:?}",
            c.decodes
        );
    }
}

#[test]
fn not_ros() {
    for k in [RosKind::Noise, RosKind::Rtty, RosKind::Carrier] {
        let mut g = RosGen::new(k, 16.0, 10.0, 3);
        let c = run(&mut g, 20.0, 4096);
        assert!(c.decodes.is_empty(), "{k:?}: {:?}", c.decodes);
    }
}

#[test]
fn block_sizes_and_bad_input() {
    let mut g = RosGen::new(RosKind::Ros, 16.0, 6.0, 9);
    let x = generate(&mut g, (14.0 * RATE) as usize);
    let mut sums = Vec::new();
    for b in [1usize, 37, 4096] {
        let mut rx = RosReceiver::new();
        let mut c = Collected::default();
        feed_blocks(&mut rx, &x, b, &mut c);
        sums.push(
            c.decodes
                .iter()
                .map(|d| format!("{} {:?}", d.summary, d.fields))
                .collect::<Vec<_>>(),
        );
    }
    assert!(!sums[0].is_empty());
    assert_eq!(sums[0], sums[1]);
    assert_eq!(sums[0], sums[2]);
    let mut rx = RosReceiver::new();
    abuse(&mut rx, RATE);
}
