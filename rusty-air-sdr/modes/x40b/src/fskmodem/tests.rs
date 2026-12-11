// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::common::testutil::*;

fn payload(seed: u64, n: usize) -> Vec<u8> {
    let mut r = Rng::new(seed);
    (0..n).map(|_| 32 + (r.next_u64() % 90) as u8).collect()
}
fn msgs(o: &rusty_air_sdr_core::RxOutput) -> Vec<(String, Vec<u8>, String)> {
    o.decodes
        .iter()
        .map(|d| {
            let f = |k: &str| {
                d.fields
                    .iter()
                    .find(|x| x.0 == k)
                    .map(|x| x.1.clone())
                    .unwrap_or_default()
            };
            let h = f("bytes_hex");
            let b = (0..h.len() / 2)
                .map(|i| u8::from_str_radix(&h[2 * i..2 * i + 2], 16).unwrap())
                .collect();
            (f("id"), b, f("text"))
        })
        .collect()
}
fn burst(
    s: usize,
    data: &[u8],
    dial: f64,
    lower: bool,
    ppm: f64,
    stops: usize,
    gap: usize,
    snr: f64,
    seed: u64,
) -> Vec<C32> {
    let st = STANDARDS[s];
    let mut x = modem_burst(
        st.1, st.2, st.3, data, RATE, 1.0, 1.0, 0.4, dial, lower, ppm, stops, gap,
    );
    add_noise(&mut x, sigma_for(snr, RATE), seed);
    x
}

#[test]
fn every_standard_sideband_dial() {
    let data = payload(7, 24);
    for s in 0..6 {
        for (lower, dial) in [(false, 0.0), (true, 28.0), (false, -30.0), (true, 0.0)] {
            let stops = if (s + lower as usize) % 2 == 1 { 2 } else { 1 };
            let ppm = if dial > 0.0 {
                10_000.0
            } else if dial < 0.0 {
                -10_000.0
            } else {
                0.0
            };
            let x = burst(
                s,
                &data,
                dial,
                lower,
                ppm,
                stops,
                (dial != 0.0) as usize,
                25.0,
                3 + s as u64,
            );
            let m = msgs(&run(receiver().as_mut(), &x, 4096));
            assert_eq!(m.len(), 1, "{} {lower} {dial}", STANDARDS[s].0);
            assert_eq!(m[0].0, STANDARDS[s].0);
            assert_eq!(m[0].1, data, "{} {lower} {dial}", STANDARDS[s].0);
            assert!(m[0].2.contains(if lower {
                "lower sideband"
            } else {
                "upper sideband"
            }));
        }
    }
}

#[test]
fn noise_and_false() {
    let data = payload(7, 24);
    // Bell 103 answer at 6 dB and Bell 202 at 14 dB in 3 kHz
    for (s, snr) in [(1, 6.0), (5, 14.0)] {
        for seed in 1..=3 {
            let m = msgs(&run(
                receiver().as_mut(),
                &burst(s, &data, 0.0, false, 0.0, 1, 0, snr, seed),
                4096,
            ));
            assert_eq!(m.len(), 1, "{s} {snr}");
            let ok = m[0].1.iter().zip(&data).filter(|(a, b)| a == b).count();
            assert!(ok >= data.len() - 1, "{s} {snr}: {ok}");
        }
    }
    let mut z = vec![C32::default(); (RATE * 60.0) as usize];
    add_noise(&mut z, 0.07, 4);
    assert!(run(receiver().as_mut(), &z, 4096).decodes.is_empty());
    let mut fm = FmMod::default();
    let tone: Vec<C32> = (0..(RATE * 6.0) as usize)
        .map(|_| fm.step(1500.0, RATE) * 0.5)
        .collect();
    assert!(run(receiver().as_mut(), &tone, 4096).decodes.is_empty());
    // a 600 baud burst on the V.21 tones is not read as 300 baud
    let st = STANDARDS[2];
    let x = modem_burst(
        st.1, st.2, 600.0, &data, RATE, 1.0, 1.0, 0.4, 0.0, false, 0.0, 1, 0,
    );
    for m in msgs(&run(receiver().as_mut(), &x, 4096)) {
        assert!(m.1.iter().zip(&data).filter(|(a, b)| a == b).count() < 8);
    }
}

#[test]
fn custom_and_blocks() {
    let d = payload(31, 24);
    let x = modem_burst(
        1500.0, 1900.0, 600.0, &d, RATE, 1.0, 1.0, 0.4, 0.0, false, 0.0, 1, 0,
    );
    let mut rx = receiver();
    rx.set_param("standard", "custom").unwrap();
    rx.set_param("custom_baud", "600").unwrap();
    rx.set_param("custom_shift", "400").unwrap();
    assert!(rx.set_param("custom_baud", "nan").is_err());
    let m = msgs(&run(rx.as_mut(), &x, 4096));
    assert_eq!(m.len(), 1);
    assert!(m[0].0.starts_with("Custom"));
    assert_eq!(m[0].1, d);
    let mut g = generator();
    let x = gen_samples(g.as_mut(), (RATE * 4.0) as usize);
    let a = run(receiver().as_mut(), &x, 1);
    let b = run(receiver().as_mut(), &x, 37);
    let c = run(receiver().as_mut(), &x, 4096);
    let s = |o: &rusty_air_sdr_core::RxOutput| {
        o.decodes
            .iter()
            .map(|d| d.summary.clone())
            .collect::<Vec<_>>()
    };
    assert!(!a.decodes.is_empty());
    assert_eq!(s(&a), s(&b));
    assert_eq!(s(&a), s(&c));
    assert_eq!(msgs(&a)[0].1, b"CHU RustyAirSDR test 0123456789");
    robustness(receiver(), RATE);
}
