// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Every protocol's test scene through its mode's receiver, with noise, carrier offsets and clock errors (after
//! tests/rclink/test_rclink_rx.cpp and test_rclink_39.cpp). SNR is per sample over the whole capture, burst power to noise.

use super::testsig::*;
use super::*;
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Decode, Receiver, RxOutput};

/// SNR over the capture of a burst of amplitude `amp` in noise of `sigma` per component.
fn snr_db(amp: f64, sigma: f64) -> f64 {
    10.0 * (amp * amp / (2.0 * sigma * sigma)).log10()
}

/// The scene `reps` times plus a quiet tail, noise, a clock error, fed in blocks of `block`.
fn run(
    id: ModeId,
    cfo: f64,
    sigma: f64,
    ppm: f64,
    reps: usize,
    block: usize,
    centre: f64,
) -> Vec<Decode> {
    let (p, fs) = proto_of(id);
    let one = scene(p, fs, cfo);
    let mut x: Vec<Complex32> = Vec::with_capacity(one.len() * reps + (0.03 * fs) as usize);
    for _ in 0..reps {
        x.extend_from_slice(&one);
    }
    x.resize(x.len() + (0.03 * fs) as usize, Complex32::default());
    if ppm != 0.0 {
        let r = 1.0 + ppm * 1e-6;
        x = (0..((x.len() as f64 - 2.0) / r) as usize)
            .map(|i| {
                let t = i as f64 * r;
                let k = t as usize;
                let f = (t - k as f64) as f32;
                x[k] * (1.0 - f) + x[k + 1] * f
            })
            .collect();
    }
    Rng::new(11).add_noise(&mut x, 2.0 * sigma * sigma);
    let mut rx = receiver(id);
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
    d
}

fn field<'a>(d: &'a Decode, k: &str) -> &'a str {
    d.fields
        .iter()
        .find(|f| f.0 == k)
        .map(|f| f.1.as_str())
        .unwrap_or("")
}

fn count(d: &[Decode], kind: &str, id: &str) -> usize {
    d.iter()
        .filter(|x| field(x, "type") == kind && field(x, "id") == id)
        .count()
}

fn show(d: &[Decode]) -> Vec<&str> {
    d.iter().map(|x| x.summary.as_str()).collect()
}

#[test]
fn sik_mavlink_at_10_db_with_offsets() {
    // three SiK packets (one Golay coded) on hop channels 0.3 MHz apart, all moved by -30 kHz; 64 kbit/s found without the setting
    let sigma = 0.09;
    assert!((snr_db(0.4, sigma) - 9.9).abs() < 0.1);
    let d = run(SIK_ID, -30e3, sigma, 20.0, 2, 4096, 0.0);
    assert_eq!(
        count(&d, "GLOBAL_POSITION_INT", "net 25, sys 1 / 1"),
        6,
        "{:#?}",
        show(&d)
    );
    assert_eq!(d.len(), 6, "{:#?}", show(&d));
    let p = d[0].position.unwrap_or_default();
    assert!(
        (p.0 - 54.6872).abs() < 1e-5 && (p.1 - 25.2797).abs() < 1e-5,
        "{p:?}"
    );
}

#[test]
fn frsky_d8_d16_at_7_db_with_offsets() {
    let sigma = 0.13;
    let d = run(FRSKY_ID, 25e3, sigma, -30.0, 2, 4096, 0.0);
    assert_eq!(count(&d, "D8 channels", "4321"), 2, "{:#?}", show(&d));
    assert_eq!(count(&d, "D16 frame", "BEEF"), 2, "{:#?}", show(&d));
    assert_eq!(d.len(), 4, "{:#?}", show(&d));
}

#[test]
fn flysky_afhds_and_2a_at_4_db_with_offsets() {
    let sigma = 0.18;
    assert!((snr_db(0.4, sigma) - 3.9).abs() < 0.1);
    let d = run(FLYSKY_ID, -40e3, sigma, 30.0, 2, 4096, 0.0);
    assert_eq!(
        d.iter()
            .filter(|x| field(x, "type") == "AFHDS channels")
            .count(),
        2,
        "{:#?}",
        show(&d)
    );
    assert_eq!(
        d.iter()
            .filter(|x| field(x, "type") == "AFHDS 2A channels")
            .count(),
        2,
        "{:#?}",
        show(&d)
    );
    assert_eq!(d.len(), 4, "{:#?}", show(&d));
}

#[test]
fn sfhss_at_1_db_with_offsets() {
    for cfo in [-300e3, 300e3] {
        let d = run(SFHSS_ID, cfo, 0.25, 50.0, 2, 4096, 0.0);
        assert_eq!(
            count(&d, "S-FHSS channels", "BC11"),
            4,
            "{cfo}: {:#?}",
            show(&d)
        );
        assert_eq!(d.len(), 4, "{:#?}", show(&d));
    }
}

#[test]
fn dsm_at_7_db_with_100_ppm() {
    // the C++ cases: -2 MHz with no clock error, +1.5 MHz with 100 ppm
    for (off, ppm) in [(0.0, 0.0), (3.5e6, 100.0)] {
        let d = run(DSM_ID, off, 0.13, ppm, 1, 4096, DSM_CENTRE);
        assert_eq!(
            count(&d, "DSMX channels", "5679"),
            2,
            "{off}: {:#?}",
            show(&d)
        );
        assert_eq!(
            count(&d, "DSM2 channels", "F0E1"),
            1,
            "{off}: {:#?}",
            show(&d)
        );
        assert_eq!(d.len(), 3, "{:#?}", show(&d));
        for x in &d {
            if field(x, "id") == "5679" {
                assert!(
                    field(x, "detail").starts_with("ch2 342 ch6 1024 ch3 1706"),
                    "{}",
                    x.summary
                );
            }
        }
    }
}

#[test]
fn reticulum_announce_at_minus_4_db_with_offset() {
    // SF8 / 125 kHz, every SF and bandwidth searched; 900 Hz carrier offset
    let sigma = 0.35;
    assert!((snr_db(0.3, sigma) - -4.3).abs() < 0.1);
    let d = run(RETICULUM_ID, 900.0, sigma, 0.0, 1, 4096, 0.0);
    assert_eq!(
        d.iter().filter(|x| field(x, "type") == "ANNOUNCE").count(),
        1,
        "{:#?}",
        show(&d)
    );
    assert_eq!(d.len(), 1, "{:#?}", show(&d));
}

#[test]
fn block_sizes_agree() {
    for id in [SIK_ID, SFHSS_ID] {
        let a: Vec<String> = run(id, 0.0, 0.03, 0.0, 1, 4096, 0.0)
            .into_iter()
            .map(|d| d.summary)
            .collect();
        assert!(!a.is_empty());
        for b in [1, 37] {
            let c: Vec<String> = run(id, 0.0, 0.03, 0.0, 1, b, 0.0)
                .into_iter()
                .map(|d| d.summary)
                .collect();
            assert_eq!(a, c, "{id:?} block {b}");
        }
    }
}

#[test]
fn noise_gives_nothing() {
    for id in [SIK_ID, FRSKY_ID, FLYSKY_ID, SFHSS_ID, DSM_ID, RETICULUM_ID] {
        let (_, fs) = proto_of(id);
        let mut x = vec![Complex32::default(); (0.1 * fs) as usize];
        Rng::new(13).add_noise(&mut x, 2.0 * 0.05 * 0.05);
        let mut rx = receiver(id);
        rx.set_tuning(2440e6, 0.0);
        let mut out = RxOutput::default();
        rx.process(&x, &mut out);
        assert!(out.decodes.is_empty(), "{id:?}: {:#?}", show(&out.decodes));
    }
}

#[test]
fn bad_input_does_not_panic() {
    for id in [SIK_ID, FRSKY_ID, FLYSKY_ID, SFHSS_ID, DSM_ID, RETICULUM_ID] {
        let mut rx = receiver(id);
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        let mut r = Rng::new(3);
        let x: Vec<Complex32> = (0..50_000)
            .map(|i| match i % 997 {
                0 => Complex32::new(f32::NAN, 1.0),
                1 => Complex32::new(f32::INFINITY, 0.0),
                2 => Complex32::new(1e30, -1e30),
                _ => Complex32::new(r.gauss() as f32, r.gauss() as f32),
            })
            .collect();
        rx.process(&x, &mut out);
        for p in rx.params() {
            let _ = rx.set_param(&p.key, "nonsense");
        }
        let _ = rx.status();
    }
}
