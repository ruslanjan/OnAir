// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tune beside the DC spike: the wrapped edge of the span holds no real
//! signal, so no channel runs there and the identifier finds nothing there.

use super::*;
use crate::bank::usable_span;
use crate::capture::{Capture, CaptureState, Job};

#[test]
fn a_channel_on_the_wrapped_edge_is_out_of_span() {
    let mut b = Bank::new();
    let rate = 1.0e6;
    // 400 kHz above the centre: inside the span without a shift
    b.add_receiver(
        ChannelId(1),
        ChannelSpec::new(ModeId("bomb"), CENTER + 400e3),
        &BOMB_INFO,
        Box::new(Steady(20.0)),
    )
    .unwrap();
    let x = vec![Complex32::new(0.01, 0.0); 8192];
    b.process(&x, CENTER, rate);
    assert_eq!(b.view().channels[0].state, ChannelState::Running);
    // the radio 100 kHz below: the top 100 kHz are the wrapped edge
    b.set_dc_shift(100e3);
    assert_eq!(b.usable_span(), (-450e3, 350e3));
    b.process(&x, CENTER, rate);
    assert_eq!(b.view().channels[0].state, ChannelState::OutOfSpan);
    b.set_dc_shift(0.0);
    b.process(&x, CENTER, rate);
    assert_eq!(b.view().channels[0].state, ChannelState::Running);
    // a shift below 0 takes the bottom edge
    assert_eq!(usable_span(rate, -100e3), (-350e3, 450e3));
}

#[test]
fn the_identifier_finds_nothing_on_the_wrapped_edge() {
    let rate = 250e3;
    let n = 250_000;
    // one tone at +100 kHz: on the wrapped edge when the shift is 40 kHz
    let mut seed = 12345u64;
    let mut rnd = move || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 40) as f32 / (1u64 << 24) as f32 - 0.5
    };
    let blk: Vec<Complex32> = (0..n)
        .map(|i| {
            let a = std::f64::consts::TAU * 100e3 * i as f64 / rate;
            Complex32::new(a.cos() as f32, a.sin() as f32) * 0.3
                + Complex32::new(rnd(), rnd()) * 0.003
        })
        .collect();
    let mut found = Vec::new();
    for shift in [0.0, 40e3] {
        let cap = Capture::new();
        let mut tap = cap.tap();
        cap.start(Job::All { max_n: 8 }, 1.0);
        let t = Tuning {
            mode: ModeId("fm"),
            center: CENTER,
            offset: 0.0,
            source_rate: rate,
            channel_rate: 48e3,
            dc_shift: shift,
        };
        tap.event(
            &TapEvent::Iq {
                samples: &blk,
                tuning: &t,
            },
            &mut TapCtx::default(),
        );
        let t0 = std::time::Instant::now();
        let r = loop {
            if let CaptureState::Done(r) = cap.state() {
                break r;
            }
            assert!(t0.elapsed() < Duration::from_secs(30), "no result");
            std::thread::sleep(Duration::from_millis(10));
        };
        found.push(
            r.found
                .iter()
                .map(|(reg, _)| (reg.lo_hz, reg.hi_hz))
                .collect::<Vec<_>>(),
        );
    }
    let on_tone = |r: &(f64, f64)| r.0 <= 100e3 && r.1 >= 100e3;
    assert!(
        found[0].iter().any(on_tone),
        "the tone is found without a shift: {:?}",
        found[0]
    );
    assert!(
        found[1].iter().all(|r| r.1 <= 85e3),
        "nothing on the wrapped edge: {:?}",
        found[1]
    );
}
