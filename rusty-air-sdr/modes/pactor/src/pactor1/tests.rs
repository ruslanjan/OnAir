// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! PACTOR-I: the generator through the receiver.

use super::*;
use crate::testutil::{abuse, feed, lines, samples};

fn signal(fec: bool, snr: f64, cfo: f64, ppm: f64, secs: f64) -> Vec<Complex32> {
    let opt = LoopOpt {
        snr_db: Some(snr),
        cfo_hz: cfo,
        ppm,
        ..default_opt()
    };
    samples(&mut Pactor1Gen::new(fec, &opt), (secs * RATE) as usize)
}

fn has(l: &[String], s: &str) -> bool {
    l.iter().any(|x| x.contains(s))
}

fn check_arq(l: &[String], what: &str) {
    for want in [
        "connect: calling LY1XYZ",
        "LY2ABC de LY1XYZ",
        "tea set at sea",
        "ASCII at 200 baud 73",
        "a tea set",
        "QRT",
    ] {
        assert!(has(l, want), "{what}: no '{want}' in {l:?}");
    }
}

#[test]
fn arq_script_with_noise_and_offsets() {
    // SNR in 3 kHz
    for &(snr, cfo, ppm) in &[(6.0, 0.0, 0.0), (3.0, 40.0, 100.0), (3.0, -60.0, -100.0)] {
        let x = signal(false, snr, cfo, ppm, 13.0);
        let mut rx = Pactor1Receiver::new();
        let r = feed(&mut rx, &x, 4096);
        let l = lines(&r.decodes);
        check_arq(&l, &format!("{snr} dB {cfo:+} Hz {ppm:+} ppm"));
        // one decode per new packet: the repeated "tea set at sea" is shown once
        assert_eq!(
            l.iter().filter(|s| s.contains("tea set at sea")).count(),
            1,
            "{l:?}"
        );
    }
}

#[test]
fn fec_broadcast() {
    let x = signal(true, 10.0, 25.0, 0.0, 22.0);
    let mut rx = Pactor1Receiver::new();
    let r = feed(&mut rx, &x, 4096);
    let all: String = lines(&r.decodes).join("|");
    for want in ["CQ CQ DE LY2ABC LY2A", "BC PSE K", "eat te"] {
        assert!(all.contains(want), "no '{want}' in {all}");
    }
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let x = signal(false, 15.0, 10.0, 0.0, 12.0);
    let mut want = None;
    for b in [1usize, 37, 4096] {
        let mut rx = Pactor1Receiver::new();
        let l = lines(&feed(&mut rx, &x, b).decodes);
        check_arq(&l, &format!("block {b}"));
        match &want {
            None => want = Some(l),
            Some(w) => assert_eq!(w, &l, "block {b}"),
        }
    }
}

#[test]
fn noise_and_garbage_do_not_panic() {
    let mut rx = Pactor1Receiver::new();
    abuse(&mut rx, RATE);
    let mut rx = Pactor1Receiver::new();
    let mut rng = rusty_air_sdr_mode_hfutil::common::Rng::new(5);
    let noise: Vec<Complex32> = (0..(RATE * 10.0) as usize)
        .map(|_| Complex32::new(rng.gauss() as f32, rng.gauss() as f32))
        .collect();
    let r = feed(&mut rx, &noise, 4096);
    assert!(r.decodes.is_empty(), "{:?}", lines(&r.decodes));
}
