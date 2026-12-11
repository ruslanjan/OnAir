// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Fleet Broadcast: the simulated test signal through the receiver (port of `tests/fbr/test_fbr_rx.cpp`).

use super::rx::FbrRx;
use super::tx::{FbrGen, SYNC_PERIOD, Scenario, test_bit};
use rusty_air_sdr_core::{Complex32, Decode, Generator, Receiver, RxOutput};

const RATE: f64 = 76_800.0;

fn run(g: &mut FbrGen, secs: f64, invert: bool, block: usize) -> (FbrRx, Vec<Decode>, Vec<String>) {
    let mut rx = FbrRx::new(g.rate);
    rx.set_tuning(250.45e6, 0.0);
    if invert {
        rx.set_param("invert", "true").expect("invert");
    }
    let total = (secs * g.rate) as usize;
    let mut buf = vec![Complex32::new(0.0, 0.0); block];
    let mut out = RxOutput::default();
    let mut dec = Vec::new();
    let mut frames = Vec::new();
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        out.clear();
        rx.process(&buf[..n], &mut out);
        dec.append(&mut out.decodes);
        if let Some(t) = out.tables.iter().rev().find(|t| t.key == "frames") {
            frames = t.rows.iter().map(|r| r[0].clone()).collect();
        }
        done += n;
    }
    (rx, dec, frames)
}

fn mixed() -> String {
    format!("[Sriir{}]", "e".repeat(11))
}

fn expect_mixed(name: &str, rx: &FbrRx, offset: f64) {
    assert!(rx.framed(), "{name}: not framed, {}", rx.status().text);
    assert_eq!(rx.status_line(), mixed(), "{name}");
    assert_eq!(rx.sync_period(), SYNC_PERIOD, "{name}");
    assert!(
        (rx.offset_hz() - offset).abs() < 20.0,
        "{name}: carrier {} want {offset}",
        rx.offset_hz()
    );
}

#[test]
fn clean_channels_and_frames() {
    let mut g = FbrGen::new(RATE, 20.0, Scenario::Mixed);
    let (rx, dec, frames) = run(&mut g, 14.0, false, 16384);
    expect_mixed("clean", &rx, 1500.0);
    let ch = rx.channels();
    assert_eq!(ch[2].hex, "ffffffffffffffff");
    assert_eq!(ch[3].hex, "0000000000000000");
    assert!(ch[1].cls == 'r' && ch[1].activity > 0.95);
    assert!(ch[0].cls == 'S' && ch[0].period == 31);
    assert!(rx.clock_ppm().abs() < 30.0, "{}", rx.clock_ppm());
    assert_eq!(frames.len(), 24);
    let words: Vec<u32> = frames
        .iter()
        .map(|f| u32::from_str_radix(f, 16).expect("hex"))
        .collect();
    let pn_ok = (0..31u64).any(|rot| {
        words
            .iter()
            .enumerate()
            .all(|(f, w)| (w >> 15) & 1 == u32::from(test_bit(Scenario::Mixed, 0, rot + f as u64)))
    });
    assert!(pn_ok, "channel 0 does not follow the sync sequence");
    for (f, w) in words.iter().enumerate() {
        assert!((w >> 13) & 1 == 1 && (w >> 12) & 1 == 0);
        if f > 0 {
            assert_ne!((w >> 14) & 1, (words[f - 1] >> 14) & 1);
        }
    }
    assert!(dec.iter().any(|d| d.summary.contains("framed")));
    assert_eq!(dec.len(), 2, "{dec:?}");
}

#[test]
fn carrier_offsets_and_clock_errors() {
    for o in [-4000.0, -2500.0, 0.0, 3000.0, 4000.0] {
        let mut g = FbrGen::new(RATE, 20.0, Scenario::Mixed);
        g.offset_hz = o;
        let (rx, _, _) = run(&mut g, 14.0, false, 16384);
        expect_mixed(&format!("offset {o}"), &rx, o);
    }
    for p in [-100.0, 100.0] {
        let mut g = FbrGen::new(RATE, 20.0, Scenario::Mixed);
        g.clock_ppm = p;
        let (rx, _, _) = run(&mut g, 16.0, false, 16384);
        expect_mixed(&format!("clock {p}"), &rx, 1500.0);
        assert!(
            (rx.clock_ppm() - p).abs() < 60.0,
            "clock {p}: {}",
            rx.clock_ppm()
        );
    }
}

#[test]
fn doppler_drift_noise_and_fading() {
    let mut g = FbrGen::new(RATE, 20.0, Scenario::Mixed);
    g.doppler_hz_per_s = 20.0;
    let (rx, _, _) = run(&mut g, 14.0, false, 16384);
    assert!(rx.framed() && rx.status_line() == mixed());
    assert!(
        (rx.offset_hz() - (1500.0 + 20.0 * 14.0)).abs() < 60.0,
        "{}",
        rx.offset_hz()
    );
    for snr in [10.0, 8.0] {
        let mut g = FbrGen::new(RATE, snr, Scenario::Mixed);
        let (rx, _, _) = run(&mut g, 16.0, false, 16384);
        assert!(
            rx.framed() && rx.status_line() == mixed(),
            "snr {snr}: {}",
            rx.status().text
        );
    }
    let mut g = FbrGen::new(RATE, 15.0, Scenario::Mixed);
    g.fade_depth_db = 12.0;
    let (rx, _, _) = run(&mut g, 16.0, false, 16384);
    assert!(
        rx.framed() && rx.status_line() == mixed(),
        "fading: {}",
        rx.status().text
    );
    // another input rate
    let mut g = FbrGen::new(250e3, 20.0, Scenario::Mixed);
    let (rx, _, _) = run(&mut g, 14.0, false, 16384);
    expect_mixed("250 kHz", &rx, 1500.0);
}

#[test]
fn never_claims_a_frame_without_one() {
    let mut g = FbrGen::new(RATE, 20.0, Scenario::SyncIdle);
    let (rx, _, _) = run(&mut g, 14.0, false, 16384);
    let s = rx.status_line();
    assert!(
        rx.framed()
            && s.len() == 18
            && &s[1..2] == "S"
            && &s[3..4] == "i"
            && rx.sync_period() == 31,
        "{s}"
    );

    for sc in [Scenario::NoiseOnly, Scenario::Carrier] {
        let mut g = FbrGen::new(RATE, 20.0, sc);
        let (rx, d, _) = run(&mut g, 20.0, false, 16384);
        assert!(
            !rx.framed() && rx.state < 2 && d.is_empty(),
            "{sc:?}: {}",
            rx.status().text
        );
    }
    let mut g = FbrGen::new(RATE, 20.0, Scenario::Random);
    let (rx, _, _) = run(&mut g, 14.0, false, 16384);
    let e = rx.channels().iter().filter(|c| c.cls == 'e').count();
    assert!(
        !rx.framed() && rx.state == 2 && e >= 14 && !rx.status_line().contains('S'),
        "{}",
        rx.status_line()
    );
}

#[test]
fn polarity_switch() {
    let mut g = FbrGen::new(RATE, 20.0, Scenario::Mixed);
    g.invert = true;
    let (rx, _, _) = run(&mut g, 14.0, false, 16384);
    assert!(
        rx.framed()
            && rx.channels()[2].hex == "0000000000000000"
            && rx.channels()[3].hex == "ffffffffffffffff"
    );
    let mut g = FbrGen::new(RATE, 20.0, Scenario::Mixed);
    g.invert = true;
    let (rx, _, _) = run(&mut g, 14.0, true, 16384);
    assert!(rx.framed() && rx.channels()[2].hex == "ffffffffffffffff");
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let mut all = Vec::new();
    for block in [1usize, 37, 4096] {
        let mut g = FbrGen::new(RATE, 15.0, Scenario::Mixed);
        let (_, d, f) = run(&mut g, 8.0, false, block);
        all.push((d.into_iter().map(|d| d.summary).collect::<Vec<_>>(), f));
    }
    assert!(!all[0].0.is_empty());
    assert_eq!(all[0], all[1]);
    assert_eq!(all[0], all[2]);
}

#[test]
fn bad_input_never_panics() {
    let mut rx = FbrRx::new(RATE);
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut r = crate::common::Rng::new(1);
    let x: Vec<Complex32> = (0..400_000)
        .map(|i| match i % 9 {
            0 => Complex32::new(f32::NAN, f32::INFINITY),
            1 => Complex32::new(3e38, 3e38),
            _ => r.cgauss(1.0),
        })
        .collect();
    rx.process(&x, &mut out);
    assert!(rx.set_param("invert", "maybe").is_err());
    rx.reset();
    rx.process(&x[..1000], &mut out);
    let _ = FbrRx::new(0.0);
}
