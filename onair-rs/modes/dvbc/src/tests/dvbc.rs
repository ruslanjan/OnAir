// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::common::*;
use crate::c::rx::{DvbcDemod, RxOut};
use crate::c::signal::{Signal, SignalConfig};
use onair_core::Complex32;

/// Generates `secs` of signal, decodes it in blocks of `block`, returns the clean packets and the status.
fn run(cfg: SignalConfig, secs: f64, block: usize, demod: Option<DvbcDemod>) -> (usize, DvbcDemod) {
    let (src, sent) = recorded_source();
    let fs = cfg.sample_rate;
    let mut sig = Signal::new(cfg, src);
    let mut d = demod.unwrap_or_else(|| DvbcDemod::new(fs));
    let n = (secs * fs) as usize;
    let mut x = vec![Complex32::new(0.0, 0.0); n];
    sig.generate(&mut x);
    let mut out = Vec::new();
    for c in x.chunks(block) {
        d.feed(c, &mut out);
    }
    let mut got = Vec::new();
    let mut losses = 0;
    for o in out {
        match o {
            RxOut::Packet(p) => {
                assert_eq!(p[1] & 0x80, 0, "an uncorrectable packet after {} good", got.len());
                got.push(p);
            }
            RxOut::Loss => losses += 1,
        }
    }
    assert_eq!(losses, 0, "the stream was interrupted");
    let sent = sent.lock().unwrap();
    (check_exact(&sent, &got), d)
}

#[test]
fn dvbc_64qam_clean() {
    let cfg = SignalConfig {
        snr_db: 35.0,
        ..Default::default()
    };
    let (n, d) = run(cfg, 0.25, 4096, None);
    eprintln!("{:?}", d.status());
    assert!(n > 500, "{n} packets");
}
