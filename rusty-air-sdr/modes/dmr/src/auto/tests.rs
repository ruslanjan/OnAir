// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Auto-detection tests: the crate's own signals (decoded too) and synthetic NXDN, dPMR, Fusion and D-STAR frame streams.

use super::detect::{
    DPMR_FRAME, DPMR_FS1, DPMR_FS2, DSTAR_PERIOD, DSTAR_SYNC, NXDN_FRAME, NXDN_FSW, Sys,
    dpmr_levels, ysf_levels,
};
use super::{AutoGen, AutoReceiver, RATE};
use crate::common::{Rng, add_noise};
use rusty_air_sdr_core::{Complex32, Decode, Generator, Receiver, RxOutput};

fn feed(rx: &mut AutoReceiver, x: &[Complex32], block: usize) -> Vec<Decode> {
    let mut out = RxOutput::default();
    let mut dec = Vec::new();
    for c in x.chunks(block.max(1)) {
        out.clear();
        Receiver::process(rx, c, &mut out);
        dec.append(&mut out.decodes);
    }
    dec
}

/// Noise variance for `snr_db` in a 12.5 kHz channel at 72 kHz, signal amplitude `amp`.
fn var(amp: f32, snr_db: f32) -> f32 {
    amp * amp / 10f32.powf(snr_db / 10.0) * (RATE as f32 / 12_500.0)
}

/// Phase-continuous FSK at 72 kHz: one frequency per symbol (`level * unit_hz`), the steps smoothed over a quarter symbol.
fn fsk(levels: &[i8], baud: f64, unit_hz: f64, offset_hz: f64) -> Vec<Complex32> {
    let sps = RATE / baud;
    let n = (levels.len() as f64 * sps) as usize;
    let raw: Vec<f64> = (0..n)
        .map(|i| f64::from(levels[((i as f64 / sps) as usize).min(levels.len() - 1)]) * unit_hz)
        .collect();
    let w = ((sps / 4.0).round() as usize).max(1);
    let mut acc = 0.0;
    let mut ph = 0.0f64;
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        acc += raw[i];
        if i >= w {
            acc -= raw[i - w];
        }
        let f = acc / w.min(i + 1) as f64 + offset_hz;
        ph = (ph + 2.0 * std::f64::consts::PI * f / RATE) % (2.0 * std::f64::consts::PI);
        out.push(Complex32::new(0.5 * ph.cos() as f32, 0.5 * ph.sin() as f32));
    }
    out
}

fn random_levels(rng: &mut Rng, n: usize, out: &mut Vec<i8>) {
    for _ in 0..n {
        out.push([-3, -1, 1, 3][(rng.next_u64() % 4) as usize]);
    }
}

fn nxdn(seconds: f64, baud: f64, rng: &mut Rng) -> Vec<i8> {
    let mut v = Vec::new();
    while (v.len() as f64) < seconds * baud {
        v.extend_from_slice(&NXDN_FSW);
        random_levels(rng, NXDN_FRAME - NXDN_FSW.len(), &mut v);
    }
    v
}

fn dpmr(seconds: f64, rng: &mut Rng) -> Vec<i8> {
    let mut v = Vec::new();
    while (v.len() as f64) < seconds * 2400.0 {
        v.extend(dpmr_levels(DPMR_FS1, 24));
        random_levels(rng, 156 - 24, &mut v);
        for f in 0..4 * 4 {
            if f % 2 == 0 {
                v.extend(dpmr_levels(DPMR_FS2, 12));
            } else {
                random_levels(rng, 12, &mut v);
            }
            random_levels(rng, DPMR_FRAME - 12, &mut v);
        }
    }
    v
}

fn ysf(seconds: f64, rng: &mut Rng) -> Vec<i8> {
    let mut v = Vec::new();
    while (v.len() as f64) < seconds * 4800.0 {
        v.extend(ysf_levels());
        random_levels(rng, 480 - 20, &mut v);
    }
    v
}

fn dstar(seconds: f64, rng: &mut Rng) -> Vec<i8> {
    let mut v = Vec::new();
    while (v.len() as f64) < seconds * 4800.0 {
        for _ in 0..72 {
            v.push(if rng.bit() != 0 { 1 } else { -1 });
        }
        v.extend(DSTAR_SYNC.iter().map(|&b| if b != 0 { 1i8 } else { -1 }));
        for _ in 0..DSTAR_PERIOD - 96 {
            v.push(if rng.bit() != 0 { 1 } else { -1 });
        }
    }
    v
}

fn detect(x: &mut [Complex32], snr_db: f32, seed: u64) -> (Vec<Decode>, AutoReceiver) {
    let mut rng = Rng::new(seed);
    add_noise(&mut rng, x, var(0.5, snr_db));
    let mut rx = AutoReceiver::new();
    let d = feed(&mut rx, x, 4096);
    (d, rx)
}

fn detected(d: &[Decode]) -> Vec<String> {
    d.iter()
        .filter(|x| x.summary.contains(" detected ("))
        .map(|x| x.summary.clone())
        .collect()
}

fn expect_only(d: &[Decode], sys: Sys) {
    let det = detected(d);
    assert!(
        !det.is_empty(),
        "{sys:?}: nothing detected; {:?}",
        d.iter().map(|x| &x.summary).collect::<Vec<_>>()
    );
    for s in &det {
        assert!(
            s.starts_with(&format!("{} detected", sys.name())),
            "{det:#?}"
        );
    }
}

#[test]
fn synthetic_systems() {
    let mut rng = Rng::new(21);
    let cases: Vec<(Sys, Vec<Complex32>)> = vec![
        (
            Sys::Nxdn96,
            fsk(&nxdn(4.0, 4800.0, &mut rng), 4800.0, 800.0, 300.0),
        ),
        (
            Sys::Nxdn48,
            fsk(&nxdn(4.0, 2400.0, &mut rng), 2400.0, 400.0, -200.0),
        ),
        (Sys::Dpmr, fsk(&dpmr(4.0, &mut rng), 2400.0, 350.0, 150.0)),
        (Sys::Ysf, fsk(&ysf(4.0, &mut rng), 4800.0, 600.0, -400.0)),
        (
            Sys::Dstar,
            fsk(&dstar(4.0, &mut rng), 4800.0, 1200.0, 250.0),
        ),
    ];
    for (k, (sys, mut x)) in cases.into_iter().enumerate() {
        let (d, rx) = detect(&mut x, 8.0, 100 + k as u64);
        if detected(&d).is_empty() {
            eprintln!("{sys:?}: {:?}", rx.finding());
        }
        expect_only(&d, sys);
        assert!(
            !d.iter().any(|x| !x.summary.contains(" detected (")),
            "{sys:?}: {:?}",
            d.iter().map(|x| &x.summary).collect::<Vec<_>>()
        );
        assert!(rx.finding().is_some_and(|f| f.sys == Some(sys)), "{sys:?}");
    }
}

#[test]
fn inverted_nxdn() {
    let mut rng = Rng::new(5);
    let lv: Vec<i8> = nxdn(4.0, 4800.0, &mut rng).iter().map(|v| -v).collect();
    let mut x = fsk(&lv, 4800.0, 800.0, 0.0);
    let (d, rx) = detect(&mut x, 15.0, 9);
    expect_only(&d, Sys::Nxdn96);
    assert!(rx.finding().is_some_and(|f| f.inverted));
}

fn run_gen(block: usize, snr_db: f32) -> Vec<Decode> {
    let mut g = AutoGen::new(8.0);
    let mut x = vec![Complex32::default(); (24.0 * RATE) as usize];
    g.generate(&mut x);
    let mut rng = Rng::new(77);
    add_noise(&mut rng, &mut x, var(0.5, snr_db));
    let mut rx = AutoReceiver::new();
    feed(&mut rx, &x, block)
}

#[test]
fn own_systems_detected_and_decoded() {
    let d = run_gen(4096, 15.0);
    let det = detected(&d);
    let names: Vec<&str> = det
        .iter()
        .map(|s| s.split(" detected").next().unwrap_or(""))
        .collect();
    assert_eq!(names, vec!["DMR", "P25 phase 1", "TETRA"], "{det:#?}");
    let has = |s: &str| d.iter().any(|x| x.summary.contains(s));
    assert!(
        has("DMR: Slot 1: group call"),
        "{:#?}",
        d.iter().map(|x| &x.summary).collect::<Vec<_>>()
    );
    assert!(has("P25: NET_STS_BCST"));
    assert!(has("TETRA: TETRA cell MCC 901 MNC 16"));
}

#[test]
fn block_sizes_same() {
    let key = |d: Vec<Decode>| d.into_iter().map(|x| x.summary).collect::<Vec<_>>();
    let a = key(run_gen(4096, 20.0));
    assert!(!a.is_empty());
    assert_eq!(a, key(run_gen(37, 20.0)));
    assert_eq!(a, key(run_gen(1, 20.0)));
}

#[test]
fn noise_only_nothing() {
    let mut rng = Rng::new(3);
    let mut x = vec![Complex32::default(); (5.0 * RATE) as usize];
    add_noise(&mut rng, &mut x, 0.1);
    let mut rx = AutoReceiver::new();
    let d = feed(&mut rx, &x, 4096);
    assert!(
        d.is_empty(),
        "{:?}",
        d.iter().map(|x| &x.summary).collect::<Vec<_>>()
    );
}

#[test]
fn bad_input() {
    let mut rx = AutoReceiver::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let w: Vec<Complex32> = (0..400_000)
        .map(|i| match i % 7 {
            0 => Complex32::new(f32::NAN, 0.0),
            1 => Complex32::new(f32::INFINITY, -1.0),
            2 => Complex32::new(1e30, 1e30),
            3 => Complex32::new(1.0, 0.0),
            _ => Complex32::new(0.0, 0.0),
        })
        .collect();
    rx.process(&w, &mut out);
    let _ = rx.status();
}

#[test]
fn clock_and_frequency_offset() {
    let mut rng = Rng::new(8);
    let mut x = fsk(&ysf(4.0, &mut rng), 4800.0 * (1.0 + 150e-6), 600.0, 1200.0);
    let (d, _) = detect(&mut x, 12.0, 4);
    expect_only(&d, Sys::Ysf);
    let mut x = fsk(
        &dpmr(4.0, &mut rng),
        2400.0 * (1.0 - 150e-6),
        350.0,
        -1000.0,
    );
    let (d, _) = detect(&mut x, 12.0, 5);
    expect_only(&d, Sys::Dpmr);
}

/// A P25 control channel (TSBK frames back to back) at 72 kHz.
fn p25_control(seconds: f64, offset_hz: f64) -> Vec<Complex32> {
    use crate::p25::{GenOptions, P25Gen};
    let mut g = P25Gen::control_channel(GenOptions {
        offset_hz,
        ..GenOptions::default()
    });
    let mut x48 = vec![Complex32::default(); (48_000.0 * seconds) as usize];
    g.generate(&mut x48);
    let mut up = rusty_air_sdr_dsp::Resampler::new(48_000.0, RATE);
    let mut x = Vec::new();
    up.process(&x48, &mut x);
    x
}

/// F30: a pure P25 TSBK stream is P25 only, never D-STAR.
#[test]
fn p25_control_channel_is_p25_only() {
    for (k, &(off, snr)) in [(0.0, 15.0), (1500.0, 10.0), (-3000.0, 12.0), (0.0, 3.0)]
        .iter()
        .enumerate()
    {
        let mut x = p25_control(20.0, off);
        let (d, rx) = detect(&mut x, snr, 40 + k as u64);
        expect_only(&d, Sys::P25);
        assert!(rx.status().locked, "{off} {snr}: {:?}", rx.status());
    }
}

/// F30: a four-level stream whose frames repeat (as a control channel) and that holds the signs of the D-STAR sync
/// once per frame is no D-STAR signal: the sync must be found in a two-level signal.
#[test]
fn repeated_four_level_frames_are_not_dstar() {
    let mut rng = Rng::new(12);
    // 288 symbols: a P25 TSDU of two TSBKs; seven of them make one D-STAR frame period
    let mut frame = Vec::new();
    random_levels(&mut rng, 288, &mut frame);
    for (j, &b) in DSTAR_SYNC.iter().enumerate() {
        // the sign of the D-STAR sync, the size of a four-level symbol
        let a = if j % 3 == 0 { 1 } else { 3 };
        frame[100 + j] = if b != 0 { a } else { -a };
    }
    let mut lv = Vec::new();
    while lv.len() < 4800 * 8 {
        lv.extend_from_slice(&frame);
    }
    let mut x = fsk(&lv, 4800.0, 600.0, 0.0);
    let (d, _) = detect(&mut x, 20.0, 13);
    let det = detected(&d);
    assert!(!det.iter().any(|s| s.starts_with("D-STAR")), "{det:#?}");
}

/// F22: the decoders' frames lock the status before the first finding (and when the finding is unsure): locked, the
/// decoder's SNR and state.
#[test]
fn status_follows_the_decoder() {
    let mut x = p25_control(1.75, 0.0);
    let mut rng = Rng::new(2);
    add_noise(&mut rng, &mut x, var(0.5, 20.0));
    let mut rx = AutoReceiver::new();
    let d = feed(&mut rx, &x, 4096);
    assert!(rx.finding().is_none());
    assert!(
        d.iter().any(|x| x.summary.starts_with("P25: ")),
        "no P25 decodes"
    );
    let s = rx.status();
    assert!(s.locked, "{s:?}");
    assert!(s.snr_db.is_some_and(|v| v > 10.0), "{s:?}");
    assert!(s.text.contains("P25 phase 1"), "{s:?}");
    assert_eq!(s.decodes, d.len() as u64);
}
