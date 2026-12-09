// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::wb::signal::{GenSpec, generate};

/// Fewest bit errors over alignments of up to ±24 bits and an inversion;
/// the first 50 bits (the loops' start) are left out.
pub fn bit_errors(sent: &[u8], got: &[u8]) -> (usize, usize) {
    let mut best = (usize::MAX, 0);
    for d in -24i64..=24 {
        for inv in [false, true] {
            let idx: Vec<(usize, usize)> = (50..got.len())
                .filter_map(|i| {
                    let j = i as i64 + d;
                    (j >= 0 && (j as usize) < sent.len()).then_some((i, j as usize))
                })
                .collect();
            if idx.len() < 100 {
                continue;
            }
            let e = idx
                .iter()
                .filter(|&&(i, j)| (got[i] != sent[j]) != inv)
                .count();
            if e < best.0 {
                best = (e, idx.len());
            }
        }
    }
    best
}

#[test]
fn demodulates_known_signals() {
    // (kind, baud, Es/N0 dB, differential)
    let cases = [
        (Kind::Fsk2, 1200.0, 15.0, false),
        (Kind::Fsk4, 2400.0, 20.0, false),
        (Kind::Msk, 2400.0, 15.0, false),
        (Kind::Ask, 1000.0, 15.0, false),
        (Kind::Bpsk, 2400.0, 12.0, true),
        (Kind::Qpsk, 2400.0, 15.0, true),
        (Kind::Psk8, 2400.0, 20.0, true),
    ];
    for (kind, baud, snr, diff) in cases {
        let rate = 16.0 * baud;
        let g = GenSpec {
            kind,
            rate,
            baud,
            nbits: 6000,
            snr_db: snr,
            differential: diff,
            offset_hz: 0.0,
            ..GenSpec::default()
        };
        let s = generate(&g);
        let p = DemodParams {
            kind,
            baud,
            differential: diff,
            bw_hz: 3.5 * baud,
            ..DemodParams::default()
        };
        let r = demodulate(&s.x, rate, &p);
        assert!(r.ok, "{kind:?}: {}", r.msg);
        let (e, n) = bit_errors(&s.bits, &r.bits);
        assert!(
            (e as f64) < 0.002 * n as f64,
            "{kind:?}: {e} of {n} bits wrong"
        );
        assert!((r.baud - baud).abs() < 0.005 * baud);
        assert!(r.eye_len == 33 && r.eye.len() >= 33);
    }
}

#[test]
fn qam16_constellation() {
    let baud = 2400.0;
    let rate = 16.0 * baud;
    let s = generate(&GenSpec {
        kind: Kind::Qam16,
        rate,
        baud,
        nbits: 16000,
        snr_db: 25.0,
        offset_hz: 150.0,
        ..GenSpec::default()
    });
    let r = demodulate(
        &s.x,
        rate,
        &DemodParams {
            kind: Kind::Qam16,
            baud,
            ..DemodParams::default()
        },
    );
    assert!(r.ok);
    assert!(r.snr_db > 20.0, "qam snr {}", r.snr_db);
    assert!((r.cfo_hz - 150.0).abs() < 5.0, "cfo {}", r.cfo_hz);
}
