// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn near(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() <= tol, "{a} vs {b} +- {tol}");
}

#[allow(clippy::too_many_arguments)]
fn path(la1: f64, lo1: f64, la2: f64, lo2: f64, month: u32, utc: f64, r12: f64, f: f64) -> Path {
    Path {
        tx_lat: la1,
        tx_lon: lo1,
        rx_lat: la2,
        rx_lon: lo2,
        month,
        utc_hour: utc,
        r12,
        f_mhz: f,
        tx_power_dbw: 20.0,
        tx_gain_dbi: 2.0,
        rx_gain_dbi: 2.0,
        bandwidth_hz: 2500.0,
        required_snr_db: 10.0,
        noise_env: 1,
        ..Path::default()
    }
}

#[test]
fn ccir_maps_against_the_independent_evaluation() {
    // the C++ test values (an independent evaluation of the same coefficients)
    near(fo_f2(1, 40.0, -105.0, 19.0, 100.0), 10.4287, 0.01);
    near(m3000_f2(1, 40.0, -105.0, 19.0, 100.0), 3.1362, 0.005);
    near(fo_f2(6, 40.0, -105.0, 19.0, 100.0), 6.4825, 0.01);
    near(m3000_f2(6, 40.0, -105.0, 19.0, 100.0), 2.6768, 0.005);
    near(fo_f2(1, 51.5, -0.6, 12.0, 10.0), 5.8702, 0.01);
    near(m3000_f2(1, 51.5, -0.6, 12.0, 10.0), 3.6399, 0.005);
    near(fo_f2(6, 54.7, 25.3, 22.0, 100.0), 5.9560, 0.01);
    near(m3000_f2(6, 54.7, 25.3, 22.0, 100.0), 2.8182, 0.005);
    near(fo_f2(3, 25.2, 55.3, 8.0, 150.0), 15.5275, 0.01);
    near(fo_f2(9, -12.0, -75.3, 17.0, 100.0), 10.5368, 0.01);
    let (fo, mm) = fo_f2_day(1, 40.0, -105.0, 100.0);
    near(fo[19], fo_f2(1, 40.0, -105.0, 19.0, 100.0), 1e-6);
    near(mm[19], m3000_f2(1, 40.0, -105.0, 19.0, 100.0), 1e-6);
}

#[test]
fn physics_of_the_maps() {
    assert!(fo_f2(1, 40.0, -105.0, 19.0, 100.0) > fo_f2(1, 40.0, -105.0, 9.0, 100.0) + 4.0);
    assert!(fo_f2(1, 40.0, -105.0, 19.0, 100.0) > fo_f2(6, 40.0, -105.0, 19.0, 100.0) + 2.0);
    assert!(fo_f2(1, 40.0, -105.0, 19.0, 100.0) > fo_f2(1, 40.0, -105.0, 19.0, 10.0) + 3.0);
    assert!(modip_deg(-12.0, -76.0).abs() <= 5.0);
    let (i, f) = mag_field(50.0, 10.0, 300.0);
    assert!((62.0..=69.0).contains(&i) && (1.0..=1.5).contains(&(2.8 * f)));
    assert!((3.3..=4.2).contains(&fo_e(3, 45.0, 0.0, 12.0, 150.0)));
    assert!((0.4..=0.9).contains(&fo_e(3, 45.0, 0.0, 0.0, 150.0)));
    assert!((2.9..=3.7).contains(&fo_e(6, 45.0, 0.0, 12.0, 70.0)));
    near(sfi_from_r12(r12_from_sfi(150.0)), 150.0, 1e-6);
}

#[test]
fn muf_over_3000_km() {
    let q = predict(&path(40.0, -30.0, 40.0, 5.2, 1, 13.0, 100.0, 14.0));
    assert!(q.valid);
    assert!((2900.0..=3100.0).contains(&q.dist_km));
    let r = q.basic_muf_mhz / (q.fo_f2_mid * q.m3000_mid);
    assert!((0.94..=1.06).contains(&r), "{r}");
    assert!(q.op_muf_mhz >= q.basic_muf_mhz);
    assert!(q.owf_mhz < q.op_muf_mhz && q.hpf_mhz > q.op_muf_mhz);
    assert!(!q.modes.is_empty());
}

#[test]
fn textbook_band_behaviour() {
    let p = |m, h, r, f| predict(&path(54.69, 25.28, 51.5, -0.12, m, h, r, f));
    let day20 = p(4, 11.0, 100.0, 14.1);
    assert!(day20.snr_db > 10.0 && day20.reliability > 0.5);
    assert!(p(12, 1.0, 5.0, 28.2).reliability < 0.1);
    let nite80 = p(12, 22.0, 20.0, 3.6);
    assert!(nite80.snr_db > 10.0);
    assert!(p(6, 11.0, 100.0, 3.6).snr_db < nite80.snr_db - 10.0);
    let q7 = predict(&path(50.0, 0.0, 50.0, 14.0, 6, 11.5, 100.0, 7.1));
    assert!(q7.best_mode.is_some());
    let f1 = q7
        .modes
        .iter()
        .find(|m| m.layer == 'F' && m.hops == 1)
        .unwrap()
        .absorption_db;
    let e1 = q7
        .modes
        .iter()
        .find(|m| m.layer == 'E' && m.hops == 1)
        .unwrap()
        .absorption_db;
    assert!((8.0..=35.0).contains(&f1) && e1 > f1);
    // the skip zone
    assert!(predict(&path(50.0, 10.0, 52.7, 10.0, 1, 12.0, 60.0, 14.1)).basic_muf_mhz < 14.1);
    assert!(predict(&path(50.0, 10.0, 50.0, 38.0, 1, 12.0, 60.0, 14.1)).basic_muf_mhz > 14.1);
}

#[test]
fn long_paths() {
    let a = predict(&path(51.5, -0.12, -33.9, 151.2, 11, 8.0, 100.0, 14.1));
    assert!(a.valid && a.method == 1);
    assert!((-40.0..=60.0).contains(&a.field_dbuv));
    assert!(a.luf_long_mhz > 0.0);
    let s = predict(&path(51.5, -0.12, 40.7, -74.0, 1, 15.0, 100.0, 14.1));
    assert!(s.valid && s.method == 0 && (-10.0..=60.0).contains(&s.field_dbuv));
    let i7 = predict(&path(0.0, 0.0, 0.0, 62.9, 3, 12.0, 100.0, 21.1));
    let i8 = predict(&path(0.0, 0.0, 0.0, 63.1, 3, 12.0, 100.0, 21.1));
    assert_eq!(i8.method, 2);
    assert!((i7.field_dbuv - i8.field_dbuv).abs() < 3.0);
}

#[test]
fn the_chart() {
    let c = chart(
        path(54.69, 25.28, 40.7, -74.0, 1, 0.0, 100.0, 14.0),
        &HAM_BANDS_MHZ,
    );
    assert_eq!(c.rel.len(), 240);
    assert!(c.rel.iter().any(|r| *r > 0.5));
    let mx = c.muf.iter().cloned().fold(0.0, f64::max);
    let mn = c.muf.iter().cloned().fold(1e9, f64::min);
    assert!(mn > 1.0 && mx > 1.4 * mn);
}

#[test]
fn bad_input() {
    assert!(!predict(&path(f64::NAN, 0.0, 1.0, 1.0, 1, 12.0, 100.0, 14.0)).valid);
    assert!(!predict(&path(1.0, 1.0, 1.0, 1.0, 1, 12.0, 100.0, 14.0)).valid);
    assert!(!predict(&path(0.0, 0.0, 10.0, 10.0, 1, 12.0, 100.0, -1.0)).valid);
    // odd months and hours wrap; the antipode does not panic
    let q = predict(&path(0.0, 0.0, 0.0, 179.9, 13, 25.0, 300.0, 10.0));
    assert!(q.valid);
    let q = predict(&path(89.9, 0.0, -89.9, 0.0, 0, -3.0, 0.0, 2.0));
    assert!(q.snr_db.is_finite() || !q.valid);
}
