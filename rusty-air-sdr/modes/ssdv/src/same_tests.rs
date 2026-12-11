// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! SAME: the test signal through the receiver (as C++ tests/same/test_same_rx.cpp).

use crate::same::{SameRx, vote};
use crate::same_gen::{GenConfig, GenMessage, SameGen, TEST_TORNADO, TEST_WEEKLY};
use rusty_air_sdr_core::{Complex32, Generator, Receiver, RxOutput};

fn run_with(mut cfg: GenConfig, extra: f64, block: usize, canada: bool) -> (SameRx, Vec<String>) {
    cfg.looped = false;
    let mut g = SameGen::new(cfg);
    let mut r = SameRx::new();
    if canada {
        r.set_param("country", "Canada").unwrap();
    }
    let total = ((g.cycle_sec() + extra) * crate::same::RATE) as usize;
    let mut buf = vec![Complex32::default(); block];
    let mut out = RxOutput::default();
    let mut dec = Vec::new();
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        out.clear();
        r.process(&buf[..n], &mut out);
        dec.extend(out.decodes.iter().map(|d| d.summary.clone()));
        done += n;
    }
    (r, dec)
}

fn run(cfg: GenConfig) -> SameRx {
    run_with(cfg, 3.0, 65536, false).0
}

fn two(snr: f64, cfo: f64, seed: u64) -> GenConfig {
    let mut a = GenMessage::new(TEST_TORNADO);
    a.tone_sec = 2.0;
    let mut b = GenMessage::new(TEST_WEEKLY);
    b.lead_sec = 0.8;
    GenConfig {
        snr_db: snr,
        cfo_hz: cfo,
        messages: vec![a, b],
        seed,
        ..GenConfig::default()
    }
}

fn check_two(name: &str, r: &SameRx, min_agree: usize) {
    let v: Vec<_> = r.alerts().collect();
    assert_eq!(
        v.len(),
        4,
        "{name}: {:?}",
        v.iter().map(|a| &a.raw).collect::<Vec<_>>()
    );
    assert!(
        v[0].valid && !v[0].eom && v[0].raw == TEST_TORNADO,
        "{name}: {} ({})",
        v[0].raw,
        v[0].err
    );
    let m = &v[0].msg;
    assert!(
        m.event == "TOR" && m.locs.len() == 3 && m.locs[1].pca == 3 && m.callsign == "KHGX/NWS",
        "{name}"
    );
    assert!(m.locs[0].text.contains("Texas"), "{}", m.locs[0].text);
    assert!(
        v[0].agreeing >= min_agree && v[0].bursts >= 2,
        "{name}: {}/{}",
        v[0].agreeing,
        v[0].bursts
    );
    assert!(
        v[0].tone_sec > 1.5 && v[0].tone_sec < 2.6,
        "{name}: tone {}",
        v[0].tone_sec
    );
    assert!(v[1].valid && v[1].eom, "{name}");
    assert!(
        v[2].valid && v[2].raw == TEST_WEEKLY && v[2].msg.event == "RWT",
        "{name}: {}",
        v[2].raw
    );
    assert!(v[3].valid && v[3].eom, "{name}");
    assert_eq!(r.tones(), 1, "{name}");
}

#[test]
fn clean_and_offsets() {
    check_two("clean", &run(two(30.0, 0.0, 1)), 3);
    check_two("+4 kHz", &run(two(25.0, 4000.0, 2)), 3);
    check_two("-3 kHz 14 dB", &run(two(14.0, -3000.0, 3)), 2);
    check_two("10 dB +500 Hz", &run(two(10.0, 500.0, 4)), 2);
}

#[test]
fn weak_signals() {
    for (snr, cfo) in [(3.0, 0.0), (3.0, 3000.0), (3.0, -5000.0)] {
        let r = run(two(snr, cfo, 9));
        let v: Vec<_> = r.alerts().collect();
        assert!(
            v.len() == 4
                && v[0].valid
                && v[0].raw == TEST_TORNADO
                && v[2].valid
                && v[2].raw == TEST_WEEKLY,
            "{snr} dB {cfo} Hz: {:?}",
            v.iter().map(|a| &a.raw).collect::<Vec<_>>()
        );
    }
}

#[test]
fn clock_rate_offset() {
    // the transmitter's clock 200 ppm off: the generator runs at a slightly different rate
    let mut c = two(20.0, 0.0, 5);
    c.rate = crate::same::RATE * (1.0 + 200e-6);
    check_two("200 ppm", &run(c), 2);
}

#[test]
fn corrupted_and_missing_repeats() {
    let mut c = two(30.0, 0.0, 6);
    c.messages[0].corrupt_burst = Some(1);
    c.messages[0].corrupt_bits = 6;
    c.messages[1].corrupt_burst = Some(0);
    c.messages[1].corrupt_bits = 3;
    let r = run(c);
    check_two("corrupted", &r, 2);
    let mut c = two(30.0, 0.0, 7);
    c.messages[0].drop_burst = Some(0);
    c.messages[1].drop_burst = Some(2);
    let r = run(c);
    check_two("missing", &r, 2);
    let v: Vec<_> = r.alerts().collect();
    assert!(v[0].bursts == 2 && v[2].bursts == 2);
    // two repeats, one damaged
    let mut a = GenMessage::new(TEST_TORNADO);
    a.drop_burst = Some(2);
    a.corrupt_burst = Some(0);
    a.corrupt_bits = 2;
    a.send_eom = false;
    let r = run(GenConfig {
        messages: vec![a],
        ..GenConfig::default()
    });
    let v: Vec<_> = r.alerts().collect();
    assert!(
        v.len() == 1 && v[0].valid && v[0].raw == TEST_TORNADO,
        "{:?}",
        v.iter().map(|a| &a.raw).collect::<Vec<_>>()
    );
}

#[test]
fn many_locations_and_canada() {
    let mut text = String::from("ZCZC-CIV-CEM");
    for i in 0..31 {
        text += &format!(
            "-{}{:02}{:03}",
            i % 10,
            if i < 20 { 24 + i } else { 13 },
            100 + i
        );
    }
    text += "+0200-2051200-ABCDEFGH-";
    let mut a = GenMessage::new(&text);
    a.send_eom = false;
    let cfg = GenConfig {
        snr_db: 25.0,
        messages: vec![a],
        ..GenConfig::default()
    };
    let r = run(cfg.clone());
    let v: Vec<_> = r.alerts().collect();
    assert!(
        v.len() == 1 && v[0].valid && v[0].msg.locs.len() == 31,
        "{}",
        v.first().map_or("", |a| &a.err)
    );
    assert!(v[0].msg.purge_min == 120 && v[0].msg.issue_day == 205);
    assert!((0..31).all(|i| v[0].msg.locs[i].pca == (i % 10) as i32));
    let (rc, _) = run_with(cfg, 3.0, 65536, true);
    let v: Vec<_> = rc.alerts().collect();
    assert!(
        v.len() == 1 && v[0].msg.locs[0].state_name == "Quebec",
        "{}",
        v[0].msg.locs[0].state_name
    );
}

#[test]
fn noise_and_tone_alone() {
    let r = run_with(
        GenConfig {
            noise_only: true,
            snr_db: 8.0,
            ..GenConfig::default()
        },
        6.0,
        65536,
        false,
    )
    .0;
    assert!(r.alerts().count() == 0 && r.tones() == 0);
    let mut a = GenMessage::new("");
    a.repeats = 0;
    a.tone_sec = 3.0;
    a.send_eom = false;
    let (r, d) = run_with(
        GenConfig {
            snr_db: 25.0,
            messages: vec![a],
            ..GenConfig::default()
        },
        3.0,
        65536,
        false,
    );
    assert!(r.alerts().count() == 0 && r.tones() == 1, "{d:?}");
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let (_, a) = run_with(two(20.0, 1000.0, 8), 3.0, 4096, false);
    assert_eq!(a.len(), 5, "{a:?}");
    for bs in [1, 37] {
        let (_, b) = run_with(two(20.0, 1000.0, 8), 3.0, bs, false);
        assert_eq!(a, b, "block {bs}");
    }
}

#[test]
fn vote_rules() {
    let a = b"ZCZC-AB".to_vec();
    let mut b = a.clone();
    b[5] ^= 0x10;
    let (v, fixed, agree) = vote(&[a.clone(), b.clone(), a.clone()]);
    assert_eq!((v, fixed, agree), (a.clone(), 1, 2));
    assert!(vote(std::slice::from_ref(&a)).0.is_empty());
    assert!(vote(&[]).0.is_empty());
}

#[test]
fn bad_input_does_not_panic() {
    let mut r = SameRx::new();
    let mut out = RxOutput::default();
    r.process(&[], &mut out);
    let mut junk = vec![Complex32::new(f32::NAN, f32::INFINITY); 50_000];
    junk[3] = Complex32::new(1e30, 0.0);
    r.process(&junk, &mut out);
    let mut rng = crate::util::Rng::new(1);
    let rnd: Vec<_> = (0..200_000)
        .map(|_| Complex32::new(rng.gauss() as f32, rng.gauss() as f32 * 1e3))
        .collect();
    r.process(&rnd, &mut out);
    assert!(r.set_param("country", "Mars").is_err());
    r.reset();
    let _ = r.status();
    let mut g = SameGen::new(GenConfig {
        rate: f64::NAN,
        snr_db: f64::NAN,
        messages: vec![],
        ..GenConfig::default()
    });
    let mut b = vec![Complex32::default(); 100];
    g.generate(&mut b);
}
