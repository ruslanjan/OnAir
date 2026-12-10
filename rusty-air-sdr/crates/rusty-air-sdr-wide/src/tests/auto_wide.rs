// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Finding B12: on the FM broadcast band the automatic search named the
//! stations JT4, Hellschreiber, FST4, MT63, CODAR or QAM, started those
//! decoders, and the rows changed places every second.

use super::*;
use crate::auto::{Auto, AutoConfig, AutoState};
use std::f64::consts::TAU;

/// Two wideband FM stations (75 kHz deviation, 19 kHz pilot) in noise.
fn fm_band(rate: f64, secs: f64) -> Vec<Complex32> {
    let n = (rate * secs) as usize;
    let mut x = span(&[], rate, secs, 0.003);
    x.truncate(n);
    for (st, amp) in [(-300e3, 0.2f32), (250e3, 0.08)] {
        let mut ph = 0.0f64;
        for (i, v) in x.iter_mut().enumerate() {
            let t = i as f64 / rate;
            let audio = 0.45 * (TAU * 440.0 * t).sin()
                + 0.3 * (TAU * 3150.0 * t + 1.0).sin()
                + 0.15 * (TAU * 9300.0 * t).sin()
                + 0.1 * (TAU * 19e3 * t).sin();
            ph += TAU * (st + 75e3 * audio) / rate;
            ph %= TAU;
            *v += Complex32::from_polar(amp, ph as f32);
        }
    }
    x
}

#[test]
fn fm_stations_get_no_narrow_decoder_and_rows_stay_in_order() {
    let rate = 1.2e6;
    let x = fm_band(rate, 3.0);
    let mut b = Bank::new();
    let mut auto = Auto::new(AutoConfig::default());
    let mut orders: Vec<Vec<u32>> = Vec::new();
    for blk in x.chunks(16_384) {
        auto.process(blk, CENTER, rate, &mut b);
        b.process(blk, CENTER, rate);
        orders.push(auto.entries().iter().map(|e| e.id).collect());
    }
    let e = auto.entries();
    assert!(!e.is_empty());
    for en in &e {
        assert_eq!(en.state, AutoState::NoDecoder, "{en:?}");
        assert!(en.identity.starts_with("FM broadcast station"), "{en:?}");
        assert!(en.mode.is_none(), "{en:?}");
    }
    assert!(b.is_empty(), "a receiver was started");
    // lowest frequency first
    assert!(e.windows(2).all(|w| w[0].abs_hz <= w[1].abs_hz), "{e:?}");
    // the ids that stay keep their order from block to block
    for w in orders.windows(2) {
        let kept: Vec<u32> = w[1].iter().copied().filter(|i| w[0].contains(i)).collect();
        let before: Vec<u32> = w[0].iter().copied().filter(|i| kept.contains(i)).collect();
        assert_eq!(kept, before);
    }
}
