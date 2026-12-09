// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn tone(n: usize, f: f64, rate: f64, a: f32) -> Vec<Complex32> {
    (0..n)
        .map(|i| {
            let p = 2.0 * PI * f * i as f64 / rate;
            Complex32::new(p.cos() as f32 * a, p.sin() as f32 * a)
        })
        .collect()
}

#[test]
fn psd_power_and_centroid() {
    let x = tone(65_536, 10_000.0, 100_000.0, 0.5);
    let p = welch_psd(&x, 100_000.0, 4096, 64);
    let tot: f64 = p.pw.iter().sum();
    assert!((tot - 0.25).abs() < 0.01, "{tot}");
    assert!((centroid_hz(&p) - 10_000.0).abs() < 50.0);
    assert!(obw_hz(&p, 0.99) < 200.0);
    assert!(welch_psd(&x[..4], 1e5, 4096, 64).is_empty());
}

#[test]
fn noise_bandwidth() {
    // white noise fills the whole span
    let mut x = vec![Complex32::default(); 65_536];
    x.iter_mut().for_each(|v| *v = Complex32::new(0.1, 0.0));
    impair(&mut x, 1e5, 0.0, 0.0, 7);
    let p = welch_psd(&x, 100_000.0, 1024, 64);
    let b = obw_hz(&p, 0.99);
    assert!(b > 90_000.0, "{b}");
    assert!(obw_below_peak_hz(&p, 26.0, 0.0) > 90_000.0);
}

#[test]
fn papr_values() {
    let x = tone(10_000, 1000.0, 48_000.0, 0.5);
    let r = papr(&x);
    assert!(r.papr_db.abs() < 0.01 && (r.peak - 0.5).abs() < 1e-4);
    let mut y = x.clone();
    y[5] = Complex32::new(1.0, 0.0);
    assert!(papr(&y).papr_db > 5.9);
    assert!(papr_at_probability_db(&y, 0.001).abs() < 0.1);
    assert_eq!(papr(&[]).papr_db, 0.0);
}

#[test]
fn acpr_and_mask() {
    let rate = 200_000.0;
    let mut x = vec![Complex32::default(); 65_536];
    let mut g = Rng::new(3);
    // band-limited noise: a sum of tones inside +-4 kHz (the band is +-5 kHz)
    for k in -32..=32 {
        let f = k as f64 * 125.0;
        let ph = 2.0 * PI * g.uniform();
        for (i, v) in x.iter_mut().enumerate() {
            let a = 2.0 * PI * f * i as f64 / rate + ph;
            *v += Complex32::new(a.cos() as f32 * 0.01, a.sin() as f32 * 0.01);
        }
    }
    let p = welch_psd(&x, rate, 4096, 64);
    let a = acpr(&p, 10_000.0, 25_000.0, 0.0);
    assert!(
        a.lower_db.unwrap() < -40.0 && a.upper_db.unwrap() < -40.0,
        "{a:?}"
    );
    assert!(acpr(&p, 10_000.0, 99_000.0, 0.0).upper_db.is_none());
    let m = generic_mask(10_000.0);
    assert_eq!(m.limit_at(-3000.0), 0.0);
    assert!((m.limit_at(10_000.0) + 110.0 / 3.0).abs() < 1e-9);
    assert_eq!(m.limit_at(7_500.0), -30.0);
    assert_eq!(m.limit_at(1e6), -50.0);
    let r = check_mask(&p, &m, 10_000.0, 0.0);
    assert!(r.valid && r.pass, "{r:?}");
    // a spur breaks the mask
    let spur = tone(65_536, 30_000.0, rate, 0.05);
    let y: Vec<Complex32> = x.iter().zip(&spur).map(|(a, b)| a + b).collect();
    let r = check_mask(&welch_psd(&y, rate, 4096, 64), &m, 10_000.0, 0.0);
    assert!(
        r.valid && !r.pass && (r.at_hz - 30_000.0).abs() < 200.0,
        "{r:?}"
    );
}

#[test]
fn soft_limiter() {
    let mut x = vec![
        Complex32::new(0.5, 0.0),
        Complex32::new(2.0, 0.0),
        Complex32::new(f32::NAN, 0.0),
        Complex32::new(0.0, 0.95),
    ];
    let (pk, n) = soft_limit(&mut x);
    assert_eq!((pk, n), (2.0, 2));
    assert_eq!(x[0], Complex32::new(0.5, 0.0));
    assert!(x[1].re <= 1.0 && x[1].re > 0.99);
    assert_eq!(x[2], Complex32::default());
    assert!(x[3].im > 0.9 && x[3].im < 0.95 && x[3].re == 0.0);
    assert_eq!(level(&[]), (0.0, 0.0));
    assert!((watts_to_dbm(1.0) - 30.0).abs() < 1e-9);
}
