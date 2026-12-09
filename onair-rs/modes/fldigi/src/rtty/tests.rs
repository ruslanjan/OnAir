// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::testutil::{Opt, abuse, run};

fn count(text: &str) -> usize {
    text.matches("THE QUICK BROWN FOX").count()
}

#[test]
fn clean_and_noise() {
    // one loop is about 9 s at 45.45 baud
    let mut g = RttyGen::default();
    let mut rx = RttyReceiver::new();
    let r = run(
        &mut g,
        &mut rx,
        &Opt {
            seconds: 20.0,
            ..Opt::default()
        },
    );
    assert!(r.text.contains(TEST_TEXT.trim_end()), "{:?}", r.text);
    let decs: Vec<_> = r.out.iter().flat_map(|o| o.decodes.iter()).collect();
    assert!(decs.iter().any(|d| d.summary == TEST_TEXT.trim_end()));
    // 0 dB in 3 kHz (a 170 Hz pair needs much less)
    let mut g = RttyGen::default();
    let mut rx = RttyReceiver::new();
    let r = run(
        &mut g,
        &mut rx,
        &Opt {
            seconds: 20.0,
            snr_db: Some(-3.0),
            ..Opt::default()
        },
    );
    assert!(count(&r.text) >= 1, "{:?}", r.text);
}

#[test]
fn offsets_and_other_settings() {
    // tuning error 75 Hz, clock 200 ppm, 75 baud 850 Hz reversed
    let mut g = RttyGen::new(2, 4, true, 1000.0, TEST_TEXT);
    let mut rx = RttyReceiver::new();
    rx.set_param("baud", "75").unwrap();
    rx.set_param("shift", "850").unwrap();
    rx.set_param("reverse", "true").unwrap();
    let r = run(
        &mut g,
        &mut rx,
        &Opt {
            seconds: 17.0,
            cfo_hz: 75.0,
            ppm: 200.0,
            snr_db: Some(10.0),
            ..Opt::default()
        },
    );
    assert!(count(&r.text) >= 2, "{:?}", r.text);
}

#[test]
fn block_sizes() {
    let mut texts = Vec::new();
    for b in [1, 37, 4096] {
        let mut g = RttyGen::default();
        let mut rx = RttyReceiver::new();
        let r = run(
            &mut g,
            &mut rx,
            &Opt {
                seconds: 12.0,
                block: b,
                ..Opt::default()
            },
        );
        texts.push(r.text);
    }
    assert!(!texts[0].is_empty());
    assert_eq!(texts[0], texts[1]);
    assert_eq!(texts[0], texts[2]);
}

#[test]
fn bad_input() {
    abuse(&mut RttyReceiver::new());
    // noise alone prints (almost) nothing
    let mut rx = RttyReceiver::new();
    struct Silence;
    impl Generator for Silence {
        fn mode(&self) -> ModeId {
            ID
        }
        fn generate(&mut self, out: &mut [Complex32]) {
            out.iter_mut().for_each(|v| *v = Complex32::default());
        }
    }
    let r = run(
        &mut Silence,
        &mut rx,
        &Opt {
            seconds: 20.0,
            snr_db: Some(0.0),
            ..Opt::default()
        },
    );
    assert!(r.text.len() < 10, "{:?}", r.text);
}
