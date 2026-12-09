// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn noise(n: usize, amp: f32, seed: u64) -> Vec<Complex32> {
    let mut s = seed | 1;
    let mut r = || {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        (s >> 40) as f32 / (1u64 << 24) as f32 - 0.5
    };
    (0..n).map(|_| Complex32::new(r(), r()) * amp).collect()
}

/// FM-like carriers: a tone of `dev` Hz deviation at `f0`.
fn add_fm(x: &mut [Complex32], fs: f64, f0: f64, amp: f32, start: usize, end: usize) {
    let mut ph = 0.0f64;
    for (i, v) in x.iter_mut().enumerate().take(end).skip(start) {
        let m = (std::f64::consts::TAU * 1000.0 * i as f64 / fs).sin() * 2500.0;
        ph += std::f64::consts::TAU * (f0 + m) / fs;
        *v += Complex32::new(ph.cos() as f32, ph.sin() as f32) * amp;
    }
}

#[test]
fn finds_carriers_on_the_raster() {
    let fs = 250e3;
    let n = (fs * 2.0) as usize;
    let mut x = noise(n, 0.01, 1);
    add_fm(&mut x, fs, 25e3, 0.2, 0, n);
    add_fm(&mut x, fs, -50e3, 0.1, 0, n);
    add_fm(&mut x, fs, 75e3 + 1200.0, 0.1, 0, n); // off the raster by 1.2 kHz
    let mut f = CarrierFinder::new(fs, CarrierCfg::default());
    for b in x.chunks(10_000) {
        f.feed(b);
    }
    let c = f.carriers();
    assert_eq!(c.len(), 3, "{c:?}");
    assert!((c[0].cell_hz + 50e3).abs() < 1.0);
    assert!((c[1].cell_hz - 25e3).abs() < 1.0);
    assert!((c[2].cell_hz - 75e3).abs() < 1.0);
    assert!((c[2].hz - 76.2e3).abs() < 1500.0, "{}", c[2].hz);
    assert!(
        c.iter()
            .all(|k| k.active && k.snr_db > 15.0 && k.width_hz > 3e3)
    );
    // ids are 1..3 and stay
    let ids: Vec<u32> = c.iter().map(|k| k.id).collect();
    for b in x.chunks(10_000).take(20) {
        f.feed(b);
    }
    let ids2: Vec<u32> = f.carriers().iter().map(|k| k.id).collect();
    assert_eq!(ids, ids2);
    assert!(f.noise_db() < -20.0);
}

#[test]
fn hold_debounce_and_cap() {
    let fs = 200e3;
    let n = (fs * 1.0) as usize;
    let cfg = CarrierCfg {
        hold_sec: 0.5,
        max_carriers: 1,
        ..CarrierCfg::default()
    };
    let mut f = CarrierFinder::new(fs, cfg);
    // a short burst (0.1 s) is not reported
    let mut x = noise(n, 0.01, 2);
    add_fm(&mut x, fs, 25e3, 0.2, 0, n / 10);
    f.feed(&x);
    assert!(f.carriers().is_empty());
    // a long one is; a weaker second one is cut by the cap
    let mut x = noise(n, 0.01, 3);
    add_fm(&mut x, fs, 25e3, 0.2, 0, n);
    add_fm(&mut x, fs, -25e3, 0.05, 0, n);
    f.feed(&x);
    assert_eq!(f.carriers().len(), 1);
    assert!((f.carriers()[0].cell_hz - 25e3).abs() < 1.0);
    let id = f.carriers()[0].id;
    // it stops: held for 0.5 s, then removed
    let x = noise(n, 0.01, 4);
    f.feed(&x[..n / 5]);
    assert_eq!(f.carriers().len(), 1);
    assert!(!f.carriers()[0].active);
    f.feed(&x[n / 5..]);
    assert!(f.carriers().is_empty());
    assert!(f.take_removed().contains(&id));
    assert!(f.take_removed().is_empty());
}

#[test]
fn shift_keeps_ids_and_drops_what_left() {
    let fs = 250e3;
    let n = (fs * 1.0) as usize;
    let mut x = noise(n, 0.01, 5);
    add_fm(&mut x, fs, 25e3, 0.2, 0, n);
    add_fm(&mut x, fs, 100e3, 0.2, 0, n);
    let mut f = CarrierFinder::new(fs, CarrierCfg::default());
    f.feed(&x);
    assert_eq!(f.carriers().len(), 2);
    let id = f.carriers()[0].id;
    // the radio moves 50 kHz down: 100 kHz goes to 150 kHz (out of the span)
    f.shift(-50e3);
    assert_eq!(f.carriers().len(), 1);
    assert_eq!(f.carriers()[0].id, id);
    assert!((f.carriers()[0].cell_hz - 75e3).abs() < 1.0);
    assert_eq!(f.take_removed().len(), 1);
}

#[test]
fn tones_and_bad_input() {
    let fs = 250e3;
    let n = (fs * 1.0) as usize;
    let mut x = noise(n, 0.01, 6);
    for (i, v) in x.iter_mut().enumerate() {
        let p = std::f64::consts::TAU * 50e3 * i as f64 / fs;
        *v += Complex32::new(p.cos() as f32, p.sin() as f32) * 0.2;
    }
    let mut f = CarrierFinder::new(
        fs,
        CarrierCfg {
            reject_tones: true,
            ..CarrierCfg::default()
        },
    );
    f.feed(&x);
    assert!(f.carriers().is_empty(), "{:?}", f.carriers());
    x[100] = Complex32::new(f32::NAN, f32::INFINITY);
    let mut f = CarrierFinder::new(fs, CarrierCfg::default());
    f.feed(&x);
    assert_eq!(f.carriers().len(), 1);
    let mut z = CarrierFinder::new(f64::NAN, CarrierCfg::default());
    z.feed(&x);
    assert!(z.carriers().is_empty());
}
