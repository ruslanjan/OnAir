// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Generator through receiver.

use super::signal::{GenCfg, START, SondeGen, test_serial};
use super::{Kind, RATE};
use rusty_air_sdr_core::{Complex32, Decode, Generator, Receiver, RxOutput};

fn run(cfg: GenCfg, secs: f64, block: usize, tune: f64) -> (Vec<Decode>, RxOutput) {
    let mut g = SondeGen::new(cfg);
    let mut rx = super::rx::SondeRx::new();
    rx.set_tuning(tune, 0.0);
    let n = (secs * RATE) as usize;
    let mut buf = vec![Complex32::new(0.0, 0.0); n];
    g.generate(&mut buf);
    let mut all = Vec::new();
    let mut last = RxOutput::default();
    for c in buf.chunks(block) {
        let mut out = RxOutput::default();
        rx.process(c, &mut out);
        all.append(&mut out.decodes);
        if !out.tables.is_empty() {
            last.tables = out.tables;
        }
    }
    (all, last)
}

fn check(kind: Kind, d: &[Decode], min: usize) {
    let ser = test_serial(kind);
    let good: Vec<_> = d
        .iter()
        .filter(|x| {
            x.fields
                .iter()
                .any(|(k, v)| k == "serial" && (ser.is_empty() || v == ser))
        })
        .collect();
    assert!(
        good.len() >= min,
        "{kind:?}: {} decodes {:?}",
        good.len(),
        d.first()
    );
    let last = good.last().unwrap();
    if kind != Kind::Rs92 {
        let (lat, lon) = last.position.expect("position");
        assert!(
            (lat - START.0).abs() < 0.01 && (lon - START.1).abs() < 0.05,
            "{kind:?} {lat} {lon}"
        );
    }
}

#[test]
fn every_type_clean() {
    for (k, secs, min) in [
        (Kind::Rs41, 6.0, 4),
        (Kind::Dfm, 8.0, 3),
        (Kind::M10, 5.0, 3),
        (Kind::M20, 5.0, 3),
        (Kind::Rs92, 5.0, 3),
        (Kind::Imet, 5.0, 3),
        (Kind::Imet54, 5.0, 3),
        (Kind::Mrz, 20.0, 5),
        (Kind::Meisei, 9.0, 3),
        (Kind::Gth, 5.0, 3),
    ] {
        let (d, _) = run(GenCfg::new(k), secs, 4096, 403e6);
        check(k, &d, min);
    }
    let (d, _) = run(GenCfg::new(Kind::Lms6), 4.0, 4096, 1680e6);
    check(Kind::Lms6, &d, 3);
}

fn count(kind: Kind, d: &[Decode]) -> usize {
    let ser = test_serial(kind);
    d.iter()
        .filter(|x| x.fields.iter().any(|(k, v)| k == "serial" && v == ser))
        .count()
}

#[test]
fn noise_offsets_and_clock() {
    // (type, SNR in 10 kHz, seconds, minimum decodes)
    for (k, snr, secs, min) in [
        (Kind::Rs41, 12.0, 8.0, 5),
        (Kind::Dfm, 12.0, 10.0, 3),
        (Kind::M10, 15.0, 8.0, 5),
    ] {
        let mut c = GenCfg::new(k);
        c.snr_db = Some(snr);
        c.seed = 7;
        let (d, _) = run(c.clone(), secs, 4096, 403e6);
        assert!(count(k, &d) >= min, "{k:?} at {snr} dB: {}", count(k, &d));
        // carrier 25 kHz off the tuned frequency, and a sonde clock 300 ppm fast
        c.offset_hz = 25_000.0;
        c.clock_ppm = 300.0;
        let (d, _) = run(c, secs, 4096, 403e6);
        assert!(count(k, &d) >= min, "{k:?} offset: {}", count(k, &d));
    }
}

#[test]
fn rs41_sensitivity_and_table() {
    let mut c = GenCfg::new(Kind::Rs41);
    c.snr_db = Some(8.0);
    c.seed = 3;
    let (d, out) = run(c, 10.0, 4096, 403e6);
    assert!(count(Kind::Rs41, &d) >= 6, "{}", count(Kind::Rs41, &d));
    let t = out.tables.last().expect("table");
    assert_eq!(t.key, "sondes");
    assert_eq!(t.rows[0][0], "N4750123");
    let asc: f64 = t.rows[0][6].parse().unwrap();
    assert!((asc - START.3).abs() < 0.2, "{asc}");
    // temperature and humidity after the calibration frames
    let last = d.last().unwrap();
    assert!(last.fields.iter().any(|(k, _)| k == "temp_c"), "{last:?}");
}

#[test]
fn mrz_empty_t_through_the_radio() {
    let mut c = GenCfg::new(Kind::Mrz);
    c.mrz_empty_t = true;
    let (d, _) = run(c, 22.0, 4096, 403e6);
    let with_t = d
        .iter()
        .filter(|x| x.fields.iter().any(|(k, _)| k == "temp_c"))
        .count();
    assert!(with_t >= 1, "{d:?}");
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let mut c = GenCfg::new(Kind::M10);
    c.snr_db = Some(25.0);
    let summaries = |b| {
        let (d, _) = run(c.clone(), 3.0, b, 403e6);
        d.iter().map(|x| x.summary.clone()).collect::<Vec<_>>()
    };
    let a = summaries(4096);
    assert!(a.len() >= 2);
    assert_eq!(a, summaries(37));
    assert_eq!(a, summaries(1));
}

#[test]
fn junk_input_does_not_panic() {
    let mut rx = super::rx::SondeRx::new();
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut n = crate::util::Noise::new(5);
    let mut v: Vec<Complex32> = (0..200_000)
        .map(|_| Complex32::new(n.gauss() as f32 * 1e3, n.gauss() as f32))
        .collect();
    for i in (0..v.len()).step_by(97) {
        v[i] = Complex32::new(f32::NAN, f32::INFINITY);
    }
    rx.process(&v, &mut out);
    rx.set_tuning(1680e6, 0.0);
    rx.process(&v, &mut out);
    for (k, val) in [
        ("type", "RS41"),
        ("type", "bad"),
        ("tones", "false"),
        ("x", "1"),
    ] {
        let _ = rx.set_param(k, val);
    }
    rx.process(&v, &mut out);
    rx.reset();
    let _ = rx.status();
}
