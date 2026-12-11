// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Robust Packet: the generator through the receiver.

use super::*;
use crate::testutil::{abuse, feed, samples};

fn field<'a>(d: &'a Decode, k: &str) -> &'a str {
    d.fields
        .iter()
        .find(|(a, _)| a == k)
        .map_or("", |(_, v)| v.as_str())
}

/// Fraction of the demodulated steps that match what was sent (best alignment, a rotation per carrier allowed).
fn match_rate(g: &RprGen, d: &Decode, order: u8) -> f64 {
    let t: f64 = field(d, "time_s").parse().unwrap();
    let b = ((t + 0.3) / g.period_sec()).floor() as u64;
    let sent = g.steps(b);
    let got: Vec<Vec<u8>> = field(d, "symbols")
        .split(' ')
        .map(|r| r.bytes().map(|c| c - b'0').collect())
        .collect();
    let mut best = 0.0f64;
    for sh in -4i64..=6 {
        let (mut ok, mut n) = (0usize, 0usize);
        for k in 0..CARRIERS {
            let mut hist = [0usize; 4];
            let mut cnt = 0;
            for (m, &q) in got[k].iter().enumerate() {
                let i = m as i64 + sh;
                if i < 0 || i as usize >= sent[k].len() {
                    continue;
                }
                hist[((q + order - sent[k][i as usize]) % order) as usize] += 1;
                cnt += 1;
            }
            ok += hist.iter().max().unwrap();
            n += cnt;
        }
        if n > 0 {
            best = best.max(ok as f64 / n as f64);
        }
    }
    best
}

fn run_case(level: u32, snr: f64, cfo: f64, ppm: f64, secs: f64) -> (Vec<Decode>, RprGen) {
    let cfg = RprGenCfg {
        level,
        snr_db: Some(snr),
        cfo_hz: cfo,
        clock_ppm: ppm,
        ..RprGenCfg::default()
    };
    let mut g = RprGen::new(ID, cfg.clone());
    let x = samples(&mut g, (secs * RATE) as usize);
    let mut rx = RprReceiver::new();
    let r = feed(&mut rx, &x, 4096);
    (r.decodes, RprGen::new(ID, cfg))
}

fn check(level: u32, snr: f64, cfo: f64, ppm: f64, min_match: f64) {
    let what = format!("level {level} {snr} dB {cfo:+} Hz {ppm:+} ppm");
    // 3.06 s per burst + gap; 20 s: bursts at 0, 3.06, ... the analysis every 4 s sees the complete ones
    let (d, g) = run_case(level, snr, cfo, ppm, 20.0);
    assert!(d.len() >= 5, "{what}: {} bursts", d.len());
    let mut times = Vec::new();
    for x in &d {
        assert_eq!(field(x, "speed_level"), level.to_string(), "{what}");
        let c: f64 = field(x, "centre_hz").parse().unwrap();
        assert!((c - 1500.0 - cfo).abs() < 6.0, "{what}: centre {c}");
        let m = match_rate(&g, x, if level == 1 { 2 } else { 4 });
        assert!(m >= min_match, "{what}: {m:.3} of the symbols match");
        let t: f64 = field(x, "time_s").parse().unwrap();
        let b = ((t + 0.3) / g.period_sec()).floor() as i64;
        assert!(!times.contains(&b), "{what}: burst {b} twice");
        times.push(b);
    }
}

#[test]
fn bursts_with_noise_and_offsets() {
    // SNR in 3 kHz during the bursts
    check(2, 10.0, 0.0, 0.0, 0.99);
    check(2, 6.0, 25.0, 80.0, 0.95);
    check(1, 3.0, -30.0, -80.0, 0.97);
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let cfg = RprGenCfg {
        snr_db: Some(12.0),
        cfo_hz: 10.0,
        ..RprGenCfg::default()
    };
    let x = samples(&mut RprGen::new(ID, cfg), (13.0 * RATE) as usize);
    let mut want = None;
    for b in [1usize, 37, 4096] {
        let mut rx = RprReceiver::new();
        let l: Vec<String> = feed(&mut rx, &x, b)
            .decodes
            .iter()
            .map(|d| format!("{} {:?}", d.summary, d.fields))
            .collect();
        assert!(l.len() >= 3, "block {b}: {l:?}");
        match &want {
            None => want = Some(l),
            Some(w) => assert_eq!(w, &l, "block {b}"),
        }
    }
}

#[test]
fn noise_and_garbage_do_not_panic() {
    abuse(&mut RprReceiver::new(), RATE);
    let mut rng = rusty_air_sdr_mode_hfutil::common::Rng::new(4);
    let noise: Vec<Complex32> = (0..(RATE * 12.0) as usize)
        .map(|_| Complex32::new(rng.gauss() as f32, rng.gauss() as f32))
        .collect();
    assert!(
        feed(&mut RprReceiver::new(), &noise, 4096)
            .decodes
            .is_empty()
    );
}
