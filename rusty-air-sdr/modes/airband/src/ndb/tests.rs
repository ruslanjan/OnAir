// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn run(rx: &mut NdbRx, g: &mut NdbGen, secs: f64, block: usize) -> Vec<Decode> {
    let mut out = RxOutput::default();
    let mut v = Vec::new();
    let mut buf = vec![C32::default(); block];
    let mut done = 0usize;
    while done < (secs * RATE) as usize {
        g.generate(&mut buf);
        out.clear();
        rx.process(&buf, &mut out);
        v.append(&mut out.decodes);
        done += block;
    }
    v
}

fn case(tone: f64, snr: f64, cfo: f64, wpm: f64, long_dash: f64) {
    let mut g = NdbGen::new(NdbGenConfig {
        tone_hz: tone,
        snr_db: snr,
        cfo_hz: cfo,
        wpm,
        ident: "KTN".into(),
        long_dash,
        ..NdbGenConfig::default()
    });
    let mut rx = NdbRx::new();
    let d = run(&mut rx, &mut g, 40.0, 4096);
    assert_eq!(
        rx.ident, "KTN",
        "tone {tone} snr {snr} cfo {cfo}: {:?} {:?}",
        rx.words, d
    );
    assert!(d.iter().any(|x| x.summary.contains("KTN")));
}

#[test]
fn tones_and_keyed_carrier() {
    case(400.0, 10.0, 0.0, 7.0, 0.0);
    case(1020.0, 15.0, 0.0, 7.0, 0.0);
    case(0.0, 15.0, 0.0, 7.0, 0.0);
}

#[test]
fn offsets_speed_and_long_dash() {
    case(400.0, 15.0, 1200.0, 7.0, 0.0);
    case(1020.0, 20.0, -80.0, 10.0, 2.0);
    case(0.0, 20.0, 600.0, 5.0, 0.0);
}

#[test]
fn block_sizes_agree() {
    let mut res = Vec::new();
    for b in [1usize, 37, 4096] {
        let mut g = test_gen();
        let mut rx = NdbRx::new();
        let d = run(&mut rx, &mut g, 25.0, b);
        res.push(d.iter().map(|x| x.summary.clone()).collect::<Vec<_>>());
    }
    assert!(!res[0].is_empty());
    assert_eq!(res[0], res[1]);
    assert_eq!(res[0], res[2]);
}

#[test]
fn bad_input() {
    let mut rx = NdbRx::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    rx.process(&vec![C32::new(f32::NAN, f32::INFINITY); 20000], &mut out);
    let mut n = Noise::new(5);
    let v: Vec<C32> = (0..80000)
        .map(|_| C32::new(n.gauss() as f32 * 1e3, n.gauss() as f32))
        .collect();
    rx.process(&v, &mut out);
    assert!(rx.ident.is_empty());
    let _ = rx.status();
}
