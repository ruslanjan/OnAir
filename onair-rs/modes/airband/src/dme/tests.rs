// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn run(rx: &mut DmeRx, g: &mut DmeGen, secs: f64, block: usize) -> Vec<Decode> {
    let mut out = RxOutput::default();
    let mut v = Vec::new();
    let mut buf = vec![C32::default(); block];
    let total = (secs * RATE) as usize;
    let mut done = 0;
    while done < total {
        g.generate(&mut buf);
        out.clear();
        rx.process(&buf, &mut out);
        v.append(&mut out.decodes);
        done += block;
    }
    v
}

#[test]
fn channel_plan() {
    assert_eq!(channel_from_reply_mhz(1104.0), Some((17, false)));
    assert_eq!(channel_from_reply_mhz(962.0), Some((1, false)));
    assert_eq!(channel_from_reply_mhz(1088.0), Some((1, true)));
    assert_eq!(channel_from_reply_mhz(1213.0), Some((126, false)));
    assert_eq!(channel_from_reply_mhz(961.0), None);
    assert_eq!(channel_from_reply_mhz(1050.5), None);
    let mut seen = std::collections::HashSet::new();
    for f in 962..=1213 {
        seen.insert(channel_from_reply_mhz(f as f64).unwrap());
    }
    assert_eq!(seen.len(), 252);
}

fn ident_case(id: &str, sp: f64, dot: f64, rate: f64, snr: f64, cfo: f64, ppm: f64) {
    let mut g = DmeGen::new(DmeGenConfig {
        ident: id.into(),
        spacing_us: sp,
        dot,
        reply_pps: rate,
        snr_db: snr,
        cfo_hz: cfo,
        clock_ppm: ppm,
        ident_period: 10.0,
        ..DmeGenConfig::default()
    });
    let mut rx = DmeRx::new(RATE);
    let secs = g.c.ident_start + g.word_len + 6.0 * dot + 0.3;
    let d = run(&mut rx, &mut g, secs, 4096);
    assert!(
        d.iter()
            .any(|x| x.fields.iter().any(|f| f.0 == "ident" && f.1 == id)),
        "{id} sp {sp} snr {snr}: {:?} words {:?}",
        d.iter().map(|x| &x.summary).collect::<Vec<_>>(),
        rx.words
    );
    assert_eq!(rx.channel_y(), Some(sp > 20.0), "channel");
    assert!(
        rx.pair_rate() > 0.5 * rate.min(1350.0),
        "rate {}",
        rx.pair_rate()
    );
    if sp > 33.0 {
        assert!(rx.pair_counts()[2] > rx.pair_counts()[1]);
    }
}

#[test]
fn idents_x_y() {
    ident_case("MUC", 12.0, 0.10, 2700.0, 15.0, 0.0, 0.0);
    ident_case("ORD", 30.0, 0.12, 1400.0, 15.0, 0.0, 0.0);
    ident_case("SYD", 36.0, 0.10, 800.0, 15.0, 0.0, 0.0);
}

#[test]
fn ident_low_snr_offsets() {
    ident_case("DLH", 12.0, 0.14, 2700.0, 8.0, 20_000.0, 0.0);
    ident_case("KLM", 30.0, 0.10, 2000.0, 10.0, -15_000.0, 30.0);
}

#[test]
fn tacan_bearing() {
    for (b, y) in [(12.0, false), (187.0, true), (268.5, false)] {
        let mut g = DmeGen::new(DmeGenConfig {
            tacan: Some(b),
            spacing_us: if y { 30.0 } else { 12.0 },
            snr_db: 20.0,
            ..DmeGenConfig::default()
        });
        let mut rx = DmeRx::new(RATE);
        run(&mut rx, &mut g, 3.0, 4096);
        let t = rx.tacan();
        assert!(t.valid, "bearing {b}: no TACAN");
        assert!(
            ang_diff(t.radial, b).abs() < 2.0,
            "bearing {b}: {}",
            t.radial
        );
    }
    // a plain DME has none
    let mut g = test_gen();
    let mut rx = DmeRx::new(RATE);
    run(&mut rx, &mut g, 2.0, 4096);
    assert!(!rx.tacan().valid);
}

#[test]
fn block_sizes_agree() {
    let mut res = Vec::new();
    for b in [1usize, 37, 4096] {
        let mut g = DmeGen::new(DmeGenConfig {
            ident_period: 1.5,
            ident: "TE".into(),
            ..DmeGenConfig::default()
        });
        let mut rx = DmeRx::new(RATE);
        let d = run(&mut rx, &mut g, 2.5, b);
        res.push(d.iter().map(|x| x.summary.clone()).collect::<Vec<_>>());
    }
    assert!(!res[0].is_empty());
    assert_eq!(res[0], res[1]);
    assert_eq!(res[0], res[2]);
}

#[test]
fn steady_train_and_noise_no_ident() {
    let mut g = DmeGen::new(DmeGenConfig {
        ident: "".into(),
        ..DmeGenConfig::default()
    });
    let mut rx = DmeRx::new(RATE);
    assert!(run(&mut rx, &mut g, 1.5, 4096).is_empty());
    let mut rx = DmeRx::new(RATE);
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    rx.process(&vec![C32::new(f32::NAN, f32::INFINITY); 5000], &mut out);
    let mut n = Noise::new(3);
    let v: Vec<C32> = (0..2_400_000)
        .map(|_| C32::new(n.gauss() as f32, n.gauss() as f32))
        .collect();
    rx.process(&v, &mut out);
    assert!(out.decodes.is_empty());
    assert!(rx.pair_rate() < 100.0, "noise pairs {}", rx.pair_rate());
    let _ = rx.status();
}
