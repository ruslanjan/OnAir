// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The test signal through the monitor (as C++ tests/globalstar/test_globalstar_rx.cpp): a steady channel at
//! several Doppler offsets and SNRs, a radio clock error, noise alone, a pass (the Doppler track follows the
//! sweep) and bursts on a second channel (one decode per burst).

use crate::rx::{DEFAULT_DIAL_HZ, GlobalstarRx};
use crate::synth::{GenConfig, GlobalstarGen, Scenario, pass_doppler};
use crate::util::NoiseSource;
use rusty_air_sdr_core::{Complex32, Generator, Receiver, RxOutput};

const RATE: f64 = 6e6;

fn run(
    cfg: GenConfig,
    secs: f64,
    rx_ppm: f64,
    block: usize,
) -> (GlobalstarRx, GlobalstarGen, Vec<String>) {
    let mut g = GlobalstarGen::new(RATE, cfg);
    let mut r = GlobalstarRx::new(RATE * (1.0 + rx_ppm * 1e-6));
    r.set_tuning(DEFAULT_DIAL_HZ, 0.0);
    let mut buf = vec![Complex32::default(); block];
    let mut out = RxOutput::default();
    let mut dec = Vec::new();
    let total = (secs * RATE) as usize;
    let mut done = 0;
    while done < total {
        g.generate(&mut buf);
        out.clear();
        r.process(&buf, &mut out);
        dec.extend(out.decodes.iter().map(|d| d.summary.clone()));
        done += block;
    }
    (r, g, dec)
}

fn steady(snr: f64, cfo: f64) -> GenConfig {
    GenConfig {
        scenario: Scenario::Steady,
        snr_db: snr,
        cfo_hz: cfo,
        ..GenConfig::default()
    }
}

#[test]
fn steady_channel_doppler_and_snr() {
    for snr in [8.0, 15.0, 25.0] {
        for cfo in [-30000.0, -9000.0, 0.0, 14000.0, 30000.0] {
            let (r, g, _) = run(steady(snr, cfo), 2.5, 0.0, 65536);
            let ch = g.channel_a();
            let others = (0..13).filter(|&c| c != ch && r.channel_active(c)).count();
            assert!(r.channel_active(ch), "snr {snr} cfo {cfo}: not active");
            assert!(
                (r.channel_doppler(ch) - cfo).abs() < 3500.0,
                "snr {snr} cfo {cfo}: Doppler {}",
                r.channel_doppler(ch)
            );
            assert!(
                (r.channel_snr(ch) - snr).abs() < 3.0,
                "snr {snr} cfo {cfo}: SNR {}",
                r.channel_snr(ch)
            );
            assert_eq!(others, 0);
            assert!(r.status().locked);
        }
    }
}

#[test]
fn clock_error() {
    for ppm in [-100.0, 100.0] {
        let (r, g, _) = run(steady(15.0, 10000.0), 1.5, ppm, 65536);
        let ch = g.channel_a();
        assert!(
            r.channel_active(ch) && (r.channel_doppler(ch) - 10000.0).abs() < 4000.0,
            "{ppm} ppm: {}",
            r.channel_doppler(ch)
        );
    }
}

#[test]
fn noise_alone_is_quiet() {
    let mut r = GlobalstarRx::new(RATE);
    let mut ns = NoiseSource::new(3);
    let mut buf = vec![Complex32::default(); 65536];
    let mut out = RxOutput::default();
    for _ in 0..(4.0 * RATE / 65536.0) as usize {
        buf.iter_mut().for_each(|v| *v = Complex32::default());
        ns.add(&mut buf, 0.1);
        r.process(&buf, &mut out);
    }
    let (r2, _, d2) = run(
        GenConfig {
            scenario: Scenario::Silence,
            snr_db: 12.0,
            ..GenConfig::default()
        },
        4.0,
        0.0,
        65536,
    );
    for r in [&r, &r2] {
        assert!((0..13).all(|c| !r.channel_active(c) && r.channel_occupancy(c) < 1e-9));
        assert_eq!(r.events().count(), 0);
        assert_eq!(r.track().count(), 0);
        assert!(!r.status().locked);
    }
    assert!(out.decodes.is_empty() && d2.is_empty());
}

#[test]
fn pass_track_follows_the_sweep() {
    let cfg = GenConfig {
        scenario: Scenario::Pass,
        snr_db: 14.0,
        time_scale: 10.0,
        ..GenConfig::default()
    };
    let (r, g, _) = run(cfg, 4.0, 0.0, 65536);
    let ch = g.channel_a();
    let (mut n, mut worst, mut sq) = (0, 0.0f64, 0.0);
    for p in r.track().filter(|p| p.chan == ch) {
        let want = pass_doppler((p.time_sec - 0.125) * 10.0);
        let e = (p.hz as f64 - want).abs();
        worst = worst.max(e);
        sq += e * e;
        n += 1;
    }
    let rms = (sq / n.max(1) as f64).sqrt();
    assert!(n >= 12, "{n} points");
    assert!(rms < 2500.0 && worst < 5000.0, "rms {rms} worst {worst}");
}

#[test]
fn bursts_are_events() {
    let cfg = GenConfig {
        scenario: Scenario::Pass,
        snr_db: 14.0,
        ..GenConfig::default()
    };
    let (r, g, dec) = run(cfg, 7.0, 0.0, 65536);
    let ch = g.channel_a();
    let b: Vec<_> = r.events().filter(|e| e.chan != ch).collect();
    let mean = b.iter().map(|e| e.duration_sec).sum::<f64>() / b.len().max(1) as f64;
    assert!((6..=9).contains(&b.len()), "{} burst events", b.len());
    assert!((mean - 0.3).abs() < 0.08, "duration {mean}");
    assert!(r.channel_occupancy(ch) > 0.05);
    assert_eq!(dec.len(), r.events().count());
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let cfg = GenConfig {
        scenario: Scenario::Pass,
        snr_db: 14.0,
        ..GenConfig::default()
    };
    let (_, _, a) = run(cfg, 2.5, 0.0, 4096);
    assert!(!a.is_empty());
    for bs in [1, 37] {
        let (_, _, b) = run(cfg, 2.5, 0.0, bs);
        assert_eq!(a, b, "block {bs}");
    }
}

#[test]
fn mode_rate_signal_is_seen() {
    let mut g = GlobalstarGen::new(crate::RATE, GenConfig::default());
    let mut r = GlobalstarRx::new(crate::RATE);
    r.set_tuning(DEFAULT_DIAL_HZ, 0.0);
    let mut buf = vec![Complex32::default(); 100_000];
    let mut out = RxOutput::default();
    for _ in 0..40 {
        g.generate(&mut buf);
        r.process(&buf, &mut out);
    }
    assert!((0..13).filter(|&c| r.channel_in_view(c)).count() >= 6);
    assert!(r.channel_active(g.channel_a()));
    assert!(out.tables.iter().any(|t| t.rows.len() == 13));
    assert!(out.images.iter().all(|i| i.is_valid()));
}

#[test]
fn bad_input_does_not_panic() {
    for rate in [RATE, 0.0, f64::NAN, 1e3, -5.0] {
        let mut r = GlobalstarRx::new(rate);
        let mut out = RxOutput::default();
        r.process(&[], &mut out);
        let mut junk = vec![Complex32::new(f32::NAN, f32::INFINITY); 50_000];
        junk[7] = Complex32::new(1e30, -1e30);
        r.process(&junk, &mut out);
        let mut rng = crate::util::Rng::new(5);
        let rnd: Vec<_> = (0..200_000)
            .map(|_| Complex32::new(rng.gauss() as f32 * 1e6, rng.gauss() as f32))
            .collect();
        r.process(&rnd, &mut out);
        r.set_tuning(f64::NAN, 1e30);
        r.reset();
        let _ = r.status();
        assert!(r.set_param("local_floor_cap", "x").is_err());
        assert!(r.set_param("local_floor_cap", "false").is_ok());
    }
    let mut g = GlobalstarGen::new(
        f64::NAN,
        GenConfig {
            snr_db: f64::NAN,
            ..GenConfig::default()
        },
    );
    let mut b = vec![Complex32::default(); 10];
    g.generate(&mut b);
}
