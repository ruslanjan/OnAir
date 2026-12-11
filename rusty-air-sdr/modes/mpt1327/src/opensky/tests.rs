// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::signal::{FskGen, RATE, Shape};
use super::*;
use crate::testutil::run;
use rusty_air_sdr_core::{Complex32, RxOutput};

fn measure(shape: Shape, snr: f64, cfo: f64, ppm: f64, block: usize) -> (rx::Measure, usize) {
    let mut g = FskGen::new(ID, shape, snr, cfo, ppm);
    let mut r = rx::OpenSkyRx::new();
    let d = run(&mut g, &mut r, RATE, 3.0, block);
    (r.last().cloned().expect("no measurement"), d.len())
}

#[test]
fn opensky_shape_is_recognised() {
    for (snr, cfo, ppm) in [(30.0, 0.0, 0.0), (16.0, 900.0, 0.0), (16.0, -700.0, 100.0)] {
        let (m, n) = measure(Shape::opensky(), snr, cfo, ppm, 4096);
        assert!(m.looks_like_opensky, "{snr} {cfo} {ppm}: {m:?}");
        assert!((m.burst_period_ms - 30.0).abs() <= 1.0, "{m:?}");
        assert_eq!(n, 1, "one decode for a steady verdict");
    }
}

#[test]
fn other_shapes_are_not_opensky() {
    let c = |baud, levels, dev_hz| Shape {
        baud,
        levels,
        dev_hz,
        slot_ms: 0.0,
        slots: 0,
        active: 0,
    };
    for s in [
        c(4800.0, 4, 1944.0),
        c(9600.0, 2, 2500.0),
        c(3600.0, 2, 1200.0),
    ] {
        let (m, _) = measure(s, 25.0, 0.0, 0.0, 4096);
        assert!(!m.looks_like_opensky, "{s:?}: {m:?}");
        assert!(m.burst_period_ms == 0.0);
    }
    // P25-like: its rate is measured
    let (m, _) = measure(c(4800.0, 4, 1944.0), 25.0, 0.0, 0.0, 4096);
    assert!((m.baud - 4800.0).abs() < 100.0, "{m:?}");
}

#[test]
fn block_sizes_agree() {
    let a = measure(Shape::opensky(), 20.0, 300.0, 0.0, 1).0;
    let b = measure(Shape::opensky(), 20.0, 300.0, 0.0, 37).0;
    let c = measure(Shape::opensky(), 20.0, 300.0, 0.0, 4096).0;
    assert_eq!(a, b);
    assert_eq!(a, c);
}

#[test]
fn junk_does_not_panic() {
    let mut r = rx::OpenSkyRx::new();
    let mut out = RxOutput::default();
    r.process(&[], &mut out);
    let mut rng = crate::common::Rng::new(13);
    let v: Vec<Complex32> = (0..(RATE * 3.0) as usize)
        .map(|_| Complex32::new(rng.gauss() * 0.05, rng.gauss() * 0.05))
        .collect();
    r.process(&v, &mut out);
    assert!(r.last().is_none_or(|m| !m.looks_like_opensky));
    r.process(&[Complex32::new(f32::NAN, f32::INFINITY); 500], &mut out);
    r.process(&[Complex32::new(1e30, -1e30); 500], &mut out);
    r.process(&vec![Complex32::new(0.0, 0.0); 1 << 18], &mut out);
    let _ = r.status();
}
