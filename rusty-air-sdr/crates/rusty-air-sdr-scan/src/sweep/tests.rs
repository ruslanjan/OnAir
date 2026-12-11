// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use rusty_air_sdr_core::ModeId;
use std::sync::atomic::{AtomicU64, Ordering};

/// Deterministic exponential noise in dB around `floor`.
fn noise_db(n: usize, floor: f32, seed: &mut u64) -> Vec<f32> {
    (0..n)
        .map(|_| {
            *seed = seed
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            let u = ((*seed >> 11) as f64 / (1u64 << 53) as f64).max(1e-12);
            floor + (10.0 * (-u.ln()).log10()) as f32
        })
        .collect()
}

#[test]
fn floor_of_noise_with_signals() {
    let mut seed = 1;
    let mut db = noise_db(4000, -90.0, &mut seed);
    for v in db.iter_mut().take(300) {
        *v = -40.0;
    }
    let f = noise_floor_db(&db, 50.0, 1);
    assert!((f + 90.0).abs() < 0.5, "{f}");
    assert_eq!(noise_floor_db(&[], 50.0, 1), -150.0);
    assert_eq!(noise_floor_db(&[f32::NAN], 50.0, 1), -150.0);
}

#[test]
fn signals_and_log() {
    let mut s = Sweep {
        start_hz: 100e6,
        bin_hz: 1e3,
        db: vec![-90.0; 1000],
        floor_db: vec![-90.0; 1000],
        time_s: 10.0,
        ..Sweep::default()
    };
    s.db[100] = -60.0;
    s.db[101] = -63.0;
    s.db[99] = -63.0;
    for v in &mut s.db[500..520] {
        *v = -70.0;
    }
    s.signals = find_signals(&s, 8.0);
    assert_eq!(s.signals.len(), 2);
    assert!((s.signals[0].freq_hz - 100.1e6).abs() < 1.0);
    assert!((s.signals[1].freq_hz - 100.5095e6).abs() < 1.0);
    assert_eq!(s.signals[1].bw_hz, 20e3);
    let mut log = SignalLog::default();
    assert_eq!(log.update(&s).len(), 2);
    s.time_s = 20.0;
    assert!(log.update(&s).is_empty());
    assert_eq!(log.records()[0].count, 2);
    assert_eq!(log.records()[0].last_seen, 20.0);
}

#[test]
fn flatten_matches_seams() {
    let mut db = vec![-90.0f32; 300];
    for v in &mut db[100..200] {
        *v = -84.0;
    }
    let g = flatten_hop_gains(&db, 100, 10);
    assert!((g[1] - g[0] + 6.0).abs() < 1e-4);
    assert!((g.iter().sum::<f32>()).abs() < 1e-3);
}

#[test]
fn csv_round_trip_and_compare() {
    let mut seed = 7;
    let mut s = Sweep {
        start_hz: 100e6 + 500.0,
        bin_hz: 1e3,
        time_s: 1_764_497_700.0,
        bins_per_hop: 100,
        averages: 4,
        db: noise_db(300, -90.0, &mut seed),
        ..Sweep::default()
    };
    s.db[150] = -50.0;
    let text = to_csv(std::slice::from_ref(&s));
    assert!(text.starts_with("2025-11-30, 10:15:00, 100000000, 100100000, 1000.00, 4, "));
    assert_eq!(text.lines().count(), 3);
    let back = from_csv(&(text.clone() + &text)).unwrap();
    assert_eq!(back.len(), 2);
    assert_eq!(back[0].bins(), 300);
    assert!((back[0].start_hz - s.start_hz).abs() < 1e-6);
    assert_eq!(back[0].time_s, s.time_s);
    assert!(
        back[0]
            .signals
            .iter()
            .any(|d| (d.freq_hz - 100.1505e6).abs() < 600.0)
    );
    let mut b = back[1].clone();
    b.db[10] += 20.0;
    let d = compare_sweeps(&back[0], &b);
    assert!((d.max_rise_db - 20.0).abs() < 0.02);
    assert!((d.max_rise_hz - back[0].freq_of(10)).abs() < 1e-6);
    assert!(from_csv("x\n").is_err());
    assert_eq!(panorama_columns(&s, 3)[1], -50.0);
}

#[test]
fn plan() {
    let c = SweepConfig {
        start_hz: 100e6,
        stop_hz: 110e6,
        bin_hz: 10e3,
        crop_frac: 0.15,
        ..SweepConfig::default()
    };
    let p = plan_hops(&c, 2.4e6).unwrap();
    assert_eq!(p.bins_per_hop, 168);
    assert_eq!(p.total_bins, 1001);
    assert_eq!(p.centers.len(), 6);
    assert!(plan_hops(&c, 0.0).is_none());
    let bad = SweepConfig { stop_hz: 1.0, ..c };
    assert!(bad.problem().is_some());
    let pc = panorama_config(100e6, 10e6);
    assert_eq!(pc.bin_hz, 10e3);
}

#[test]
fn tap_sweeps_a_fake_engine() {
    let time = Arc::new(AtomicU64::new(0f64.to_bits()));
    let t2 = time.clone();
    let (mut tap, h) =
        SweepTap::with_clock(Arc::new(move || f64::from_bits(t2.load(Ordering::Relaxed))));
    let rate = 2.048e6;
    let mut tuning = Tuning {
        mode: ModeId("fm"),
        center: 433e6,
        offset: 1000.0,
        source_rate: rate,
        channel_rate: 48e3,
        dc_shift: 0.0,
    };
    let run = |tap: &mut SweepTap, tuning: &mut Tuning, ev: Option<&[f32]>| {
        let mut out = Vec::new();
        match ev {
            Some(db) => tap.step(&TapEvent::Spectrum { db, tuning }, &mut out),
            None => tap.step(&TapEvent::Tuned(tuning), &mut out),
        }
        let mut changed = false;
        for c in out {
            match c {
                Command::SetCenter(f) => {
                    changed |= tuning.center != f;
                    tuning.center = f;
                }
                Command::SetOffset(o) => tuning.offset = o,
                _ => {}
            }
        }
        if changed {
            let mut o2 = Vec::new();
            tap.step(&TapEvent::Tuned(tuning), &mut o2);
            assert!(o2.is_empty());
        }
    };
    run(&mut tap, &mut tuning, None);
    h.send(SweepCmd::Start(SweepConfig {
        start_hz: 100e6,
        stop_hz: 106e6,
        bin_hz: 4e3,
        ..SweepConfig::default()
    }));
    let mut seed = 3;
    let carrier = 103.3e6;
    for _ in 0..2000 {
        let t = f64::from_bits(time.load(Ordering::Relaxed)) + 0.02;
        time.store(t.to_bits(), Ordering::Relaxed);
        let mut db = noise_db(2048, -95.0, &mut seed);
        let k = ((carrier - (tuning.center - rate / 2.0)) / (rate / 2048.0)).round();
        if (0.0..2048.0).contains(&k) {
            db[k as usize] = -40.0;
        }
        run(&mut tap, &mut tuning, Some(&db));
        if !h.status().running {
            break;
        }
    }
    let st = h.status();
    assert!(!st.running);
    assert_eq!(st.sweeps, 1);
    let s = st.last.unwrap();
    assert_eq!(s.hops, 5);
    assert!(
        (s.floor_overall_db + 95.0).abs() < 1.0,
        "{}",
        s.floor_overall_db
    );
    assert_eq!(s.signals.len(), 1, "{:?}", s.signals);
    assert!((s.signals[0].freq_hz - carrier).abs() < 2e3);
    // tuned back
    assert_eq!(tuning.center, 433e6);
    assert_eq!(tuning.offset, 1000.0);
    let ev = h.take_events(10);
    assert!(matches!(ev[0], SweepEvent::Done(_)));
    assert!(matches!(ev[1], SweepEvent::NewSignal(_)));
}
