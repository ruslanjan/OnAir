// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn run(rate: f64, snr: f64, blk: usize, secs: f64) -> (SpecxReceiver, RxOutput) {
    let mut g = SpecxGen::new(rate, snr);
    let mut rx = SpecxReceiver::with_rate(rate);
    rx.set_tuning(433.92e6, 0.0);
    let mut x = vec![Complex32::default(); (rate * secs) as usize];
    g.generate(&mut x);
    let mut out = RxOutput::default();
    let mut last = RxOutput::default();
    for c in x.chunks(blk) {
        out.clear();
        rx.process(c, &mut out);
        if !out.tables.is_empty() {
            std::mem::swap(&mut out, &mut last);
        }
    }
    (rx, last)
}

/// QPSK at fs / 16 and a CW carrier at 20 dB SNR: both found and measured.
#[test]
fn finds_and_measures_the_test_signals() {
    let rate = 1e6;
    let (rx, out) = run(rate, 20.0, 4096, 0.6);
    let r = rx.result().expect("published");
    assert_eq!(r.signals.len(), 2, "{:?}", r.signals);
    let q = &r.signals[0];
    let rs = rate / SYM_DIV as f64;
    assert!(
        (q.centre_hz - QPSK_OFFSET * rate).abs() < 0.01 * rs,
        "centre {}",
        q.centre_hz
    );
    assert!((q.bw3_hz - rs).abs() < 0.05 * rs, "bw3 {}", q.bw3_hz);
    assert!(q.flat_top, "flat top");
    assert!((q.sym_rate_best - rs).abs() < 0.05 * rs);
    assert!(
        (q.obw_hz - rs * crate::measure::tests::rc_obw(0.35)).abs() < 0.05 * rs,
        "obw {}",
        q.obw_hz
    );
    // the carrier's power is -20 dBFS (amplitude 0.1)
    assert!((q.power_db + 20.0).abs() < 1.0, "power {}", q.power_db);
    let c = &r.signals[1];
    assert!((c.peak_hz - CW_OFFSET * rate).abs() < 2.0 * rate / 4096.0);
    assert!(
        (c.peak_db - 20.0 * 0.03f64.log10()).abs() < 1.0,
        "cw {}",
        c.peak_db
    );
    assert!(!c.flat_top);
    assert!(
        r.occupancy > 0.05 && r.occupancy < 0.2,
        "occ {}",
        r.occupancy
    );
    assert_eq!(out.tables.len(), 2);
    assert!(out.images.iter().all(|i| i.is_valid()));
    assert_eq!(out.tables[0].rows.len(), 2);
    assert!(
        out.tables[0].rows[0][1].contains("433.7"),
        "{:?}",
        out.tables[0].rows[0]
    );
    assert!(rx.status().locked);
}

#[test]
fn noise_only_has_no_signals() {
    let mut rx = SpecxReceiver::with_rate(1e6);
    let mut rng = Rng::new(9);
    let x: Vec<Complex32> = (0..300_000).map(|_| rng.cnoise(1e-3)).collect();
    let mut out = RxOutput::default();
    rx.process(&x, &mut out);
    let r = rx.result().unwrap();
    assert!(r.signals.is_empty(), "{:?}", r.signals);
    // per bin: the power times the window's noise bandwidth (2.0 bins for Blackman-Harris) over N
    assert!(
        (r.floor_db - db(1e-3 * 2.0 / 4096.0)).abs() < 1.0,
        "floor {}",
        r.floor_db
    );
}

#[test]
fn block_sizes_agree() {
    let a = run(1e6, 20.0, 4096, 0.25)
        .0
        .result()
        .unwrap()
        .signals
        .clone();
    for blk in [1, 37] {
        let b = run(1e6, 20.0, blk, 0.25)
            .0
            .result()
            .unwrap()
            .signals
            .clone();
        assert_eq!(a.len(), b.len());
        for (x, y) in a.iter().zip(&b) {
            assert!(
                (x.centre_hz - y.centre_hz).abs() < 1.0 && (x.power_db - y.power_db).abs() < 0.2
            );
        }
    }
}

#[test]
fn settings_and_bad_input() {
    let mut rx = SpecxReceiver::with_rate(1e6);
    assert!(rx.set_param("fft", "1000").is_err());
    assert!(rx.set_param("fft", "1024").is_ok());
    assert!(rx.set_param("avg", "NaN").is_err());
    assert!(rx.set_param("region_lo", "-300000").is_ok());
    assert!(rx.set_param("region_hi", "-100000").is_ok());
    let mut out = RxOutput::default();
    let mut x = vec![Complex32::new(f32::NAN, f32::INFINITY); 5000];
    x[3] = Complex32::new(1e30, -1e30);
    rx.process(&x, &mut out);
    rx.process(&[], &mut out);
    let mut rng = Rng::new(1);
    let y: Vec<Complex32> = (0..300_000)
        .map(|_| Complex32::new(rng.gauss() as f32 * 1e20, rng.uniform() as f32))
        .collect();
    rx.process(&y, &mut out);
    let _ = rx.status();
    let (rx, _) = run(1e6, 20.0, 4096, 0.3);
    let mut rx = rx;
    rx.set_param("region_lo", "-300000").unwrap();
    rx.set_param("region_hi", "-100000").unwrap();
    let mut g = SpecxGen::new(1e6, 20.0);
    let mut x = vec![Complex32::default(); 300_000];
    g.generate(&mut x);
    rx.process(&x, &mut out);
    let m = rx.result().unwrap().region.clone().expect("region");
    assert!((m.power_db + 20.0).abs() < 1.0, "{}", m.power_db);
}
