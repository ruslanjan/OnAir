// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::testutil::*;

const FS: f64 = 1_000_000.0;

#[test]
fn bursts_and_a_repeating_sensor() {
    let mut rx = receiver_at(FS);
    rx.set_tuning(433.92e6, 0.0);
    let srcs = [
        // a key fob: 5 ms narrow bursts every 0.25 s at +100 kHz
        Src {
            offset: 101_562.5,
            bw: 0.0,
            len: 0.005,
            period: 0.25,
            jitter: 0.0,
            start: 0.1,
            snr: 25.0,
        },
        // a wide data burst at random times, 60 kHz wide, 2 ms long
        Src {
            offset: -250_000.0,
            bw: 60_000.0,
            len: 0.002,
            period: 0.3,
            jitter: 0.6,
            start: 0.13,
            snr: 22.0,
        },
    ];
    let mut g = burst_gen(FS, &srcs, 1);
    let o = run_gen(rx.as_mut(), g.as_mut(), (FS * 2.6) as usize, 8192);
    let ev = events(&o);
    let fob: Vec<&String> = ev
        .iter()
        .filter(|e| e.starts_with("Burst 434.02"))
        .collect();
    let wide: Vec<&String> = ev
        .iter()
        .filter(|e| e.starts_with("Burst 433.67"))
        .collect();
    let rep: Vec<&String> = ev.iter().filter(|e| e.starts_with("Repeating")).collect();
    assert_eq!(fob.len(), 10, "{ev:?}");
    assert!(
        fob.iter()
            .all(|e| e.contains("narrow") && e.contains("length 4.") || e.contains("length 5.")),
        "{fob:?}"
    );
    assert!(
        wide.len() >= 7 && wide.iter().all(|e| e.contains("wide")),
        "{ev:?}"
    );
    assert_eq!(rep.len(), 1, "{ev:?}");
    assert!(
        rep[0].starts_with("Repeating 434.02") && rep[0].contains("every 0.250 s"),
        "{rep:?}"
    );
    assert_eq!(fob.len() + wide.len() + rep.len(), ev.len(), "{ev:?}");
}

#[test]
fn carrier_and_noise_are_not_bursts() {
    let mut g = burst_gen(
        FS,
        &[Src {
            offset: 50_000.0,
            bw: 0.0,
            len: 100.0,
            period: 1000.0,
            jitter: 0.0,
            start: 0.0,
            snr: 30.0,
        }],
        2,
    );
    let o = run_gen(
        receiver_at(FS).as_mut(),
        g.as_mut(),
        (FS * 4.0) as usize,
        8192,
    );
    assert!(o.text.is_empty(), "{:?}", o.text);
    let mut g = burst_gen(FS, &[], 3);
    let o = run_gen(
        receiver_at(FS).as_mut(),
        g.as_mut(),
        (FS * 2.0) as usize,
        8192,
    );
    assert!(o.text.is_empty(), "{:?}", o.text);
}

#[test]
fn blocks_and_robust() {
    let fs = 250_000.0;
    let mut g = burst_gen(
        fs,
        &[Src {
            offset: 31_250.0,
            bw: 0.0,
            len: 0.01,
            period: 0.2,
            jitter: 0.0,
            start: 0.05,
            snr: 25.0,
        }],
        4,
    );
    let x = gen_samples(g.as_mut(), (fs * 1.6) as usize);
    let a = run(receiver_at(fs).as_mut(), &x, 1);
    let b = run(receiver_at(fs).as_mut(), &x, 37);
    let c = run(receiver_at(fs).as_mut(), &x, 4096);
    assert!(a.text.len() >= 8);
    assert_eq!(events(&a), events(&b));
    assert_eq!(events(&a), events(&c));
    robustness(receiver(), RATE);
}
