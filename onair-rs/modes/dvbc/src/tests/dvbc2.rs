// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::common::*;
use crate::c::rx::RxOut;
use crate::c2::frame::{CARRIER_SPACING, SAMPLE_RATE};
use crate::c2::rx::C2Demod;
use crate::c2::tx::{C2Generator, GenConfig};
use onair_core::Complex32;

pub const TUNE_HZ: f64 = 346e6;

pub fn tune_carrier() -> i64 {
    (TUNE_HZ / CARRIER_SPACING).round() as i64
}

/// Generates `secs`, decodes in blocks of `block`; the number of packets that continue the sent stream.
fn run(cfg: GenConfig, secs: f64, block: usize, center: bool) -> (usize, C2Demod) {
    let (src, sent) = recorded_source();
    let mut src = Some(src);
    let mut g = C2Generator::new(cfg, move |_| {
        src.take().unwrap_or_else(|| Box::new(|| [0x47u8; 188]))
    });
    let mut d = C2Demod::new();
    if center {
        d.set_center_hz(TUNE_HZ);
    }
    let n = (secs * SAMPLE_RATE) as usize;
    let mut x = vec![Complex32::new(0.0, 0.0); n];
    g.generate(&mut x);
    let mut out = Vec::new();
    for c in x.chunks(block) {
        d.feed(c, &mut out);
    }
    let mut got = Vec::new();
    for o in out {
        match o {
            RxOut::Packet(p) => got.push(p),
            RxOut::Loss => {
                assert!(
                    got.is_empty(),
                    "loss after {} packets: {:?}",
                    got.len(),
                    d.status()
                );
            }
        }
    }
    let sent = sent.lock().unwrap();
    eprintln!("{:?}", d.status());
    (check_exact(&sent, &got), d)
}

#[test]
fn c2_default_256qam() {
    let mut c = GenConfig::default_system(1, tune_carrier());
    c.snr_db = 35.0;
    let (n, d) = run(c, 0.6, 8192, true);
    let s = d.status();
    assert_eq!(s.blocks_bad, 0);
    assert!(n > 1000, "{n}");
}
