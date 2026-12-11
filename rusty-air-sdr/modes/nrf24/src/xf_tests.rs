// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! TBS Crossfire identification tests (after tests/rclink/test_rclink_crossfire.cpp and
//! tests/crossfire/test_crossfire_engine.cpp). The signal is built only from the public facts (see crossfire.rs): it is
//! not a recording. SNR is the burst power over the noise in 170 kHz, the width of a burst.

use crate::crossfire::*;
use rusty_air_sdr_core::{Complex32, Decode, Generator, Receiver, RxOutput};
use rusty_air_sdr_mode_halow::util::Rng;

const FS: f64 = RATE;

fn samples(c: XfConfig, sec: f64) -> Vec<Complex32> {
    let mut g = XfGen::new(c);
    let mut x = vec![Complex32::default(); (sec * FS) as usize];
    for ch in x.chunks_mut(100_000) {
        g.generate(ch);
    }
    x
}

fn run_x(x: &[Complex32], centre: f64, block: usize) -> (CrossfireReceiver, Vec<Decode>) {
    let mut rx = CrossfireReceiver::new(FS);
    if centre > 0.0 {
        rx.set_tuning(centre, 0.0);
    }
    let mut out = RxOutput::default();
    let mut d = Vec::new();
    for c in x.chunks(block) {
        out.clear();
        rx.process(c, &mut out);
        d.append(&mut out.decodes);
    }
    out.clear();
    rx.flush(&mut out);
    d.append(&mut out.decodes);
    (rx, d)
}

/// Identifications of `c` heard at `c.centre` over 0.7 s.
fn trial(c: XfConfig, known_centre: bool) -> (u64, Option<XfLink>, Vec<Decode>) {
    let centre = c.centre;
    let x = samples(c, 0.7);
    let (rx, d) = run_x(&x, if known_centre { centre } else { 0.0 }, 8192);
    (rx.identifications(), rx.link().map(|l| l.0), d)
}

#[test]
fn tracker_on_exact_bursts() {
    let mut tr = Tracker::default();
    let mut g = Rng::new(1);
    for k in 0..60 {
        tr.add(XfBurst {
            t: 0.01 + k as f64 * PERIOD_SEC * 1.0001,
            freq_hz: 915e6 + (g.next_u32() % 20) as f64 * 260e3 + 15e3,
            dur_sec: 2.5e-3,
            bw_hz: 170e3,
            dev_hz: 40e3,
            snr_db: 20.0,
        });
    }
    let l = tr.evaluate();
    assert!(
        l.ok && (l.rate_hz - 150.0 / 1.0001).abs() < 0.2 && l.channels >= 4,
        "{l:?}"
    );
    let bad = XfBurst {
        bw_hz: 500e3,
        dur_sec: 2e-3,
        dev_hz: 40e3,
        ..Default::default()
    };
    assert!(!Tracker::plausible(&bad));
}

#[test]
fn loopback_plans() {
    let mut cases = Vec::new();
    cases.push(("915 paired", XfConfig::new(915.035e6, FS), 915));
    let mut c = XfConfig::new(915.035e6, FS);
    c.plan.shared = true;
    c.plan.chans = 100;
    cases.push(("915 race (100 shared)", c, 915));
    let mut c = XfConfig::new(873.035e6, FS);
    c.plan.f0 = 860.165e6;
    cases.push(("868 paired", c, 868));
    let mut c = XfConfig::new(865.8e6, FS);
    c.plan.f0 = 863.093e6;
    c.plan.grid = GRID_CE_HZ;
    c.plan.shared = true;
    cases.push(("868 CE (112 kHz grid)", c, 868));
    let mut c = XfConfig::new(921.5e6, FS);
    c.plan.f0 = 915.165e6;
    c.plan.shared = true;
    cases.push(("915 AU", c, 915));
    for (name, c, band) in cases {
        let grid = c.plan.grid;
        let (n, l, d) = trial(c, true);
        assert!(n >= 1, "{name}: not identified");
        let l = l.unwrap();
        assert_eq!(l.band, band, "{name}");
        assert_eq!(l.grid_hz, grid, "{name}");
        assert!((l.rate_hz - 150.0).abs() < 0.5, "{name}: {l:?}");
        assert!((l.dev_hz - DEV_HZ).abs() < 8e3, "{name}: {l:?}");
        assert_eq!(d.len(), 1, "{name}: one decode per link");
        assert!(
            d[0].summary.starts_with("TBS Crossfire, 150 Hz"),
            "{}",
            d[0].summary
        );
        if !c_shared(name) {
            assert!(l.paired, "{name}: {l:?}");
        }
    }
}

fn c_shared(name: &str) -> bool {
    name.contains("shared") || name.contains("CE") || name.contains("AU")
}

#[test]
fn impairments() {
    // carrier offsets (incl. the 15 kHz between units), the capture off the band middle, clock error, noise.
    // SNR in the burst width: 30 dB, 24 dB, 24 dB, 20 dB
    for (cfo, shift, ppm, snr) in [
        (15e3, 0.0, 0.0, 30.0),
        (-15e3, 2.0e6, 100.0, 24.0),
        (30e3, -2.5e6, -100.0, 24.0),
        (0.0, 0.0, 0.0, 20.0),
    ] {
        let mut c = XfConfig::new(915.035e6 + shift, FS);
        c.cfo = cfo;
        c.clock_ppm = ppm;
        c.snr_db = snr;
        c.seed = 7;
        let (n, _, _) = trial(c, true);
        assert!(
            n >= 1,
            "cfo {cfo} shift {shift} ppm {ppm} snr {snr}: not identified"
        );
    }
    // the centre unknown (a recording): identified, band left open
    let (n, l, _) = trial(XfConfig::new(915.035e6, FS), false);
    assert!(n >= 1 && l.unwrap().band == 0);
}

#[test]
fn noise_threshold() {
    // measured over 3 seeds: identified 3/3 from 12 dB in the burst width, 1/3 at 10 dB, 0/3 at 8 dB (the C++ test
    // asked for 15 dB or better)
    for (snr, want) in [(12.0, true), (3.0, false)] {
        let mut c = XfConfig::new(915.035e6, FS);
        c.snr_db = snr;
        c.seed = 21;
        let (n, _, _) = trial(c, true);
        assert_eq!(n >= 1, want, "{snr} dB: {n}");
    }
}

#[test]
fn never_named() {
    let base = || XfConfig::new(915.035e6, FS);
    let mut neg = Vec::new();
    let mut c = base();
    c.hop = false;
    neg.push(("fixed channel, 150 Hz, same FSK", c));
    let mut c = base();
    c.period_sec = 0.009;
    neg.push(("hopper on the grid, 9 ms", c));
    let mut c = base();
    c.period_sec = 0.020;
    neg.push(("hopper on the grid, 50 Hz (every third 150 Hz slot)", c));
    let mut c = base();
    c.off_grid = true;
    neg.push(("150 Hz hopper off the grid", c));
    for (amp, snr) in [(0.4f32, 30.0), (2.0, 10.0)] {
        let mut c = base();
        c.random_times = true;
        c.amp = amp;
        c.snr_db = snr;
        neg.push(("random-time hopper on the grid", c));
    }
    let mut c = base();
    c.rate_bd = 250e3;
    c.dev_hz = 125e3;
    neg.push(("wider FSK on the same pattern", c));
    for (name, c) in neg {
        let (n, _, d) = trial(c, true);
        assert_eq!(
            n,
            0,
            "{name} was named Crossfire: {:?}",
            d.first().map(|d| &d.summary)
        );
    }
    for seed in 0..3 {
        let mut x = vec![Complex32::default(); (0.7 * FS) as usize];
        Rng::new(100 + seed).add_noise(&mut x, 0.02 * (1 + seed) as f64);
        let (rx, d) = run_x(&x, 915.035e6, 8192);
        assert!(d.is_empty() && rx.identifications() == 0);
    }
}

#[test]
fn block_sizes() {
    let mut c = XfConfig::new(915.035e6, FS);
    c.snr_db = 25.0;
    let x = samples(c, 0.7);
    let mut all = Vec::new();
    for b in [1usize, 37, 4096] {
        let (rx, d) = run_x(&x, 915.035e6, b);
        assert_eq!(d.len(), 1, "block {b}");
        all.push((d[0].summary.clone(), rx.identifications()));
    }
    assert_eq!(all[0], all[1]);
    assert_eq!(all[0], all[2]);
}

#[test]
fn bad_input_and_generator() {
    let mut rx = CrossfireReceiver::new(FS);
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut rng = Rng::new(5);
    let mut x: Vec<Complex32> = (0..1_000_000)
        .map(|_| Complex32::new(rng.gauss() as f32, rng.gauss() as f32))
        .collect();
    rx.process(&x, &mut out);
    for (i, v) in x.iter_mut().enumerate() {
        *v = match i % 4 {
            0 => Complex32::new(f32::NAN, 0.0),
            1 => Complex32::new(f32::INFINITY, f32::NEG_INFINITY),
            2 => Complex32::new(1e30, -1e30),
            _ => Complex32::new(1e10, 0.0),
        };
    }
    rx.process(&x, &mut out);
    rx.set_tuning(f64::NAN, 0.0);
    let _ = rx.status();
    rx.reset();
    rx.process(&x[..100], &mut out);
    assert!(out.decodes.is_empty());
    // the registry's generator, the tuning given as the registry would (915 MHz)
    let mut g = crate::crossfire_generator();
    let mut y = vec![Complex32::default(); (0.7 * FS) as usize];
    g.generate(&mut y);
    let (rx, d) = run_x(&y, 915.0e6, 65536);
    assert_eq!(d.len(), 1, "{:?}", rx.status());
    assert!(rx.status().locked);
}
