// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! KAWS tests: the generator through the receiver. SNR is in 2.4 kHz (the KAWS convention), noise from a deterministic PRNG.

use super::dsp::RATE;
use super::rx::KawsRx;
use super::signal::{self, KawsGen};
use crate::testutil::*;
use rusty_air_sdr_core::{Complex32, Generator};

fn signal(profile: usize, seconds: f64) -> Vec<Complex32> {
    let mut g = KawsGen::with_profile(profile);
    let mut x = vec![Complex32::new(0.0, 0.0); (seconds * RATE) as usize];
    g.generate(&mut x);
    // a few seconds of silence after the last burst
    x.extend(std::iter::repeat_n(
        Complex32::new(0.0, 0.0),
        (6.0 * RATE) as usize,
    ));
    x
}

fn decode(x: &[Complex32], block: usize) -> Vec<String> {
    let mut rx = KawsRx::new();
    summaries(&run(&mut rx, x, block))
}

const CHAT: &str = "ONAIR > CQ: ONAIR KAWS TEST SIGNAL: CHAT FROM THE REAL TRANSMITTER.";

#[test]
fn p3_clean_all_messages() {
    let mut x = signal(3, 61.0);
    let ps = burst_power(&x);
    add_noise(&mut x, ps, 20.0, 2400.0, RATE, 1);
    let d = decode(&x, 4096);
    assert!(d.contains(&CHAT.to_string()), "{d:?}");
    assert!(
        d.iter().any(|s| s.starts_with("beacon ONAIR KO24RM")),
        "{d:?}"
    );
    assert!(
        d.iter()
            .any(|s| s.contains("54.68") && s.contains("KAWS TEST")),
        "{d:?}"
    );
    assert_eq!(d.len(), 3, "{d:?}");
}

#[test]
fn p3_noise_offset_clock() {
    let mut x = signal(3, 20.0);
    let ps = burst_power(&x);
    shift(&mut x, 40.0, RATE);
    let mut x = clock(&x, 10.0);
    add_noise(&mut x, ps, -11.0, 2400.0, RATE, 7);
    let d = decode(&x, 4096);
    assert!(d.contains(&CHAT.to_string()), "{d:?}");
}

#[test]
fn p5_blocks_give_same_decodes() {
    let mut x = signal(5, 9.0);
    let ps = burst_power(&x);
    add_noise(&mut x, ps, -3.0, 2400.0, RATE, 3);
    let a = decode(&x, 4096);
    assert!(a.contains(&CHAT.to_string()), "{a:?}");
    assert_eq!(a, decode(&x, 37));
    assert_eq!(a, decode(&x, 1));
}

#[test]
fn garbage_input() {
    garbage(&mut KawsRx::new(), RATE);
    let _ = signal::message(0);
}

/// The slow profiles: P0 (ten lattice units, 3 repetitions) and P1 (two units) at their weak-signal SNRs, P4 and P2 in between.
#[test]
fn slow_profiles_weak() {
    for (p, snr) in [(4, -8.0), (2, -15.0), (1, -20.0)] {
        let len: usize = signal::bursts(p, 0, &signal::message(0), 0.5)
            .iter()
            .map(|b| b.len())
            .sum();
        let mut x = signal(p, len as f64 / RATE);
        let ps = burst_power(&x);
        shift(&mut x, -25.0, RATE);
        add_noise(&mut x, ps, snr, 2400.0, RATE, 11 + p as u64);
        let t = std::time::Instant::now();
        let d = decode(&x, 4096);
        eprintln!("P{p} {snr} dB: {d:?} {:?}", t.elapsed());
        assert!(d.iter().any(|s| s.starts_with("ONAIR > CQ")), "P{p}: {d:?}");
    }
}

/// P0 carries one block per burst: the short beacon (one block) at -26 dB.
#[test]
fn p0_beacon_weak() {
    let mut x = signal::bursts(0, 1, &signal::message(1), 0.5).concat();
    x.extend(std::iter::repeat_n(
        Complex32::new(0.0, 0.0),
        (6.0 * RATE) as usize,
    ));
    let ps = burst_power(&x);
    shift(&mut x, 30.0, RATE);
    add_noise(&mut x, ps, -23.0, 2400.0, RATE, 21);
    let t = std::time::Instant::now();
    let d = decode(&x, 4096);
    eprintln!("P0: {d:?} {:?}", t.elapsed());
    assert!(
        d.iter().any(|s| s.starts_with("beacon ONAIR KO24RM")),
        "{d:?}"
    );
}
