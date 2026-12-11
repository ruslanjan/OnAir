// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! PACTOR-II / III / IV: the generator through the analysis and the receiver.

use crate::common::testutil::abuse;
use crate::pactor::{self, PactorGen, PactorGenCfg, PactorReceiver};
use crate::pactor_dsp::{self, Analysis};
use rusty_air_sdr_core::{Complex32, Generator, Receiver, RxOutput};

/// 8 kHz real audio from the generator (the real part of the analytic signal, as the C++ audio tests).
fn audio8k(variant: i32, level: i32, snr: f64, cfo: f64, ppm: f64, secs: f64) -> Vec<f32> {
    let mut c = PactorGenCfg::new(variant).with_level(level);
    c.rate = 8000.0;
    c.snr_db = Some(snr);
    c.cfo_hz = cfo;
    c.clock_ppm = ppm;
    let mut g = PactorGen::new(c);
    let mut v = vec![Complex32::default(); (secs * 8000.0) as usize];
    g.generate(&mut v);
    v.iter().map(|z| z.re).collect()
}

fn carriers_of(variant: i32, level: i32) -> usize {
    match variant {
        2 => 2,
        3 => pactor::pactor3_carriers(level).len(),
        _ => 1,
    }
}

/// What a correct analysis of the test signal shows.
fn good(a: &Analysis, variant: i32, level: i32, cfo: f64) -> bool {
    if !a.found || a.variant != variant || a.n_carriers != carriers_of(variant, level) {
        return false;
    }
    let want_centre = match variant {
        2 => 885.0,
        3 => 480.0 + 120.0 * 8.5,
        _ => 1500.0,
    } + cfo;
    if (a.centre_hz - want_centre).abs() > 15.0 {
        return false;
    }
    if variant == 4 {
        return a.constellation == 4;
    }
    a.frame.found
        && a.frame.period == 362
        && a.frame.sync_len >= 10
        && a.car.iter().all(|c| c.order == 4)
}

const OFFSETS: [(f64, f64); 3] = [(0.0, 0.0), (35.0, 60.0), (-35.0, -60.0)];

#[test]
fn analysis_with_noise_and_offsets() {
    // (variant, PACTOR-III level, SNR dB in 3 kHz)
    for &(v, lv, snr) in &[
        (2, 3, 6.0),
        (3, 3, 6.0),
        (3, 1, 3.0),
        (3, 6, 9.0),
        (4, 3, 12.0),
    ] {
        for &(cfo, ppm) in &OFFSETS {
            let x = audio8k(v, lv, snr, cfo, ppm, 20.0);
            let mut a = pactor_dsp::analyse(&x, 0);
            if !a.found && v == 3 {
                a = pactor_dsp::analyse(&x, 3); // as the PACTOR-III receiver
            }
            assert!(
                good(&a, v, lv, cfo),
                "v{v} level {lv} {snr} dB {cfo:+} Hz {ppm:+} ppm: found {} variant {} n {} centre {:.1} frame {} {} sync {} con {}",
                a.found,
                a.variant,
                a.n_carriers,
                a.centre_hz,
                a.frame.found,
                a.frame.period,
                a.frame.sync_len,
                a.constellation
            );
        }
    }
}

#[test]
fn pactor3_levels() {
    for lv in [2, 5, 6] {
        let a = pactor_dsp::analyse(&audio8k(3, lv, 15.0, 20.0, 30.0, 20.0), 3);
        assert!(
            good(&a, 3, lv, 20.0),
            "level {lv}: n {} level {}",
            a.n_carriers,
            a.level
        );
        assert_eq!(a.level, lv);
    }
}

#[test]
fn noise_is_not_pactor() {
    let mut r = crate::common::Rng::new(77);
    let x: Vec<f32> = (0..(20 * 8000)).map(|_| 0.05 * r.gauss() as f32).collect();
    assert!(!pactor_dsp::analyse(&x, 0).found);
    assert!(!pactor_dsp::analyse(&[], 0).found);
    assert!(!pactor_dsp::analyse(&[f32::NAN; 40000], 0).found);
}

fn feed(
    rx: &mut PactorReceiver,
    g: &mut PactorGen,
    secs: f64,
    block: usize,
) -> Vec<rusty_air_sdr_core::Decode> {
    let mut buf = vec![Complex32::default(); block];
    let mut left = (secs * pactor::RATE) as usize;
    let mut decs = Vec::new();
    while left > 0 {
        let n = left.min(block);
        g.generate(&mut buf[..n]);
        let mut out = RxOutput::default();
        rx.process(&buf[..n], &mut out);
        decs.extend(out.decodes);
        left -= n;
    }
    decs
}

#[test]
fn receivers_identify_their_signal() {
    for (v, snr) in [(2, 6.0), (3, 9.0), (4, 12.0)] {
        let mut c = PactorGenCfg::new(v);
        c.snr_db = Some(snr);
        c.cfo_hz = 25.0;
        c.clock_ppm = -40.0;
        let mut g = PactorGen::new(c);
        let mut rx = PactorReceiver::new(v);
        let d = feed(&mut rx, &mut g, 25.0, 4096);
        assert_eq!(
            d.len(),
            1,
            "v{v}: {:?}",
            d.iter().map(|d| &d.summary).collect::<Vec<_>>()
        );
        assert!(
            d[0].summary.starts_with(pactor::name(v)),
            "{}",
            d[0].summary
        );
        let st = rx.status();
        assert!(st.locked, "{}", st.text);
        if v != 4 {
            assert!(st.text.contains("frame 3.62 s"), "{}", st.text);
        }
    }
}

#[test]
fn block_sizes_give_the_same_result() {
    let mut res = Vec::new();
    for block in [1usize, 37, 4096] {
        let mut c = PactorGenCfg::new(2);
        c.snr_db = Some(10.0);
        let mut g = PactorGen::new(c);
        let mut rx = PactorReceiver::new(2);
        let d = feed(&mut rx, &mut g, 9.0, block);
        let a = rx.last().cloned().unwrap_or_default();
        res.push((
            d.iter().map(|d| d.summary.clone()).collect::<Vec<_>>(),
            a.car.iter().map(|c| c.sym.clone()).collect::<Vec<_>>(),
        ));
    }
    assert_eq!(res[0].0.len(), 1);
    assert_eq!(res[0], res[1]);
    assert_eq!(res[0], res[2]);
}

#[test]
fn bad_input() {
    let mut rx = PactorReceiver::new(3);
    abuse(&mut rx, pactor::RATE);
    rx.reset();
    let mut out = RxOutput::default();
    rx.process(
        &[Complex32::new(f32::NAN, f32::INFINITY); 200_000],
        &mut out,
    );
    assert!(out.decodes.is_empty());
}

#[test]
#[ignore]
fn thresholds() {
    for (v, lv) in [(2, 3), (3, 3), (3, 1), (3, 6), (4, 3)] {
        for snr in [-3.0, 0.0, 3.0, 6.0, 9.0, 12.0, 15.0] {
            let ok = OFFSETS
                .iter()
                .filter(|&&(cfo, ppm)| {
                    let x = audio8k(v, lv, snr, cfo, ppm, 20.0);
                    let mut a = pactor_dsp::analyse(&x, 0);
                    if !a.found && v == 3 {
                        a = pactor_dsp::analyse(&x, 3);
                    }
                    good(&a, v, lv, cfo)
                })
                .count();
            eprintln!("v{v} level {lv} {snr:+} dB: {ok}/3");
        }
    }
}
