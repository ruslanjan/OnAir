// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! KAPP tests: the generator through the receiver. SNR is Es/N0 (signal power over the noise in the 80 kHz symbol bandwidth).

use super::frame::{RATE, SYM_RATE};
use super::rx::KappRx;
use super::signal::{KappGen, TEXTS, message_signal};
use crate::testutil::*;
use num_complex::Complex32;
use rusty_air_sdr_core::Generator;

fn gen_signal(profile: usize, seconds: f64) -> Vec<Complex32> {
    let mut g = KappGen::with_profile(profile);
    let mut x = vec![Complex32::new(0.0, 0.0); (seconds * RATE) as usize];
    g.generate(&mut x);
    x
}

fn decode(x: &[Complex32], block: usize) -> Vec<String> {
    summaries(&run(&mut KappRx::new(), x, block))
}

fn expect(i: usize) -> String {
    format!("ONAIR: {}", TEXTS[i])
}

#[test]
fn p2_all_messages_offset_noise() {
    let mut x = gen_signal(2, 1.4);
    let ps = burst_power(&x);
    shift(&mut x, 2500.0, RATE);
    add_noise(&mut x, ps, 3.0, SYM_RATE, RATE, 5);
    let d = decode(&x, 4096);
    for i in 0..3 {
        assert!(d.contains(&expect(i)), "{d:?}");
    }
    assert_eq!(d.len(), 3, "{d:?}");
}

#[test]
fn p2_clock_offset_and_blocks() {
    let mut x = gen_signal(2, 0.5);
    let ps = burst_power(&x);
    shift(&mut x, -800.0, RATE);
    let mut x = clock(&x, 40.0);
    add_noise(&mut x, ps, 6.0, SYM_RATE, RATE, 9);
    let a = decode(&x, 4096);
    assert!(a.contains(&expect(0)), "{a:?}");
    assert_eq!(a, decode(&x, 37));
    assert_eq!(a, decode(&x, 1));
}

/// Every profile with a long message (many blocks per burst), each at Es/N0 = its threshold + 4 dB.
#[test]
fn all_profiles() {
    let msg: Vec<u8> = (0..3000u32).map(|i| (i * 7 + 3) as u8).collect();
    for p in 0..9 {
        let need = super::frame::PROFILES[p].need_esn0_db as f64;
        let mut seq = 0;
        let mut x = vec![Complex32::new(0.0, 0.0); 2000];
        x.extend(message_signal("LY2EN", p, &msg, &mut seq));
        let ps = burst_power(&x);
        add_noise(&mut x, ps, need + 4.0, SYM_RATE, RATE, 30 + p as u64);
        let d = run(&mut KappRx::new(), &x, 8192);
        assert_eq!(d.len(), 1, "P{p}: {:?}", summaries(&d));
        assert!(
            d[0].fields.iter().any(|(k, v)| k == "bytes" && v == "3000"),
            "P{p}"
        );
    }
}

#[test]
fn garbage_input() {
    garbage(&mut KappRx::new(), RATE);
}

#[test]
#[ignore]
fn speed_and_threshold() {
    let mut x = vec![Complex32::new(0.0, 0.0); (2.0 * RATE) as usize];
    add_noise(&mut x, 1.0, 0.0, SYM_RATE, RATE, 1);
    let t = std::time::Instant::now();
    decode(&x, 4096);
    eprintln!("2 s of noise: {:?}", t.elapsed());
    for p in [0usize, 2, 4, 8] {
        for snr in [
            -3.0, -1.0, 0.0, 1.0, 2.0, 3.0, 5.0, 8.0, 11.0, 14.0, 20.0, 24.0, 27.0, 29.0, 31.0,
        ] {
            let mut ok = 0;
            for s in 0..5 {
                let mut x = gen_signal(p, 0.25);
                let ps = burst_power(&x);
                add_noise(&mut x, ps, snr, SYM_RATE, RATE, 100 + s);
                ok += decode(&x, 4096).len();
            }
            eprintln!("P{p} {snr} dB: {ok}/5");
            if ok == 5 {
                break;
            }
        }
    }
}
