// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

const LAMBDA: f64 = 0.7; // about 430 MHz

fn uca5() -> Array {
    Array::uca(5, Array::uca_radius_for_spacing(5, LAMBDA, 0.5), 0.0)
}

#[test]
fn eigh_known_matrix() {
    // [[2, i], [-i, 2]]: eigenvalues 3 and 1.
    let mut m = CMat::new(2);
    *m.at_mut(0, 0) = Cd::new(2.0, 0.0);
    *m.at_mut(0, 1) = Cd::new(0.0, 1.0);
    *m.at_mut(1, 0) = Cd::new(0.0, -1.0);
    *m.at_mut(1, 1) = Cd::new(2.0, 0.0);
    let (v, vec) = eigh(&m);
    assert!((v[0] - 3.0).abs() < 1e-9 && (v[1] - 1.0).abs() < 1e-9);
    // M v = 3 v
    let mv0 = m.at(0, 0) * vec[0][0] + m.at(0, 1) * vec[0][1];
    assert!((mv0 - 3.0 * vec[0][0]).norm() < 1e-9);
}

#[test]
fn all_methods_find_one_source() {
    let arr = uca5();
    for truth in [0.0, 37.0, 123.4, 250.0, 359.0] {
        let x = simulate(&arr, LAMBDA, &[(truth, 1.0)], 0.05, 512, 9);
        let r = covariance(&x);
        for m in [
            Method::Bartlett,
            Method::Capon,
            Method::Music,
            Method::Interferometer,
        ] {
            let res = estimate(
                &r,
                &arr,
                LAMBDA,
                &Options {
                    method: m,
                    ..Default::default()
                },
            );
            assert!(
                ang_diff(res.bearing_deg, truth).abs() < 1.5,
                "{m:?} {truth} -> {}",
                res.bearing_deg
            );
            assert!(res.confidence > 0.3, "{m:?} {}", res.confidence);
        }
    }
}

#[test]
fn music_separates_two_sources_and_mdl_counts_them() {
    let arr = Array::uca(8, Array::uca_radius_for_spacing(8, LAMBDA, 0.5), 0.0);
    let x = simulate(&arr, LAMBDA, &[(40.0, 1.0), (200.0, 1.0)], 0.01, 1000, 4);
    let r = covariance(&x);
    let res = estimate(
        &r,
        &arr,
        LAMBDA,
        &Options {
            sources: 0,
            ..Default::default()
        },
    );
    assert_eq!(res.sources_used, 2);
    let mut b: Vec<f64> = res.peaks[..2].iter().map(|p| p.bearing_deg).collect();
    b.sort_by(f64::total_cmp);
    assert!(
        (b[0] - 40.0).abs() < 1.0 && (b[1] - 200.0).abs() < 1.0,
        "{b:?}"
    );
}

#[test]
fn root_music_on_a_ula() {
    // Axis north-south (orientation 0): the side counter-clockwise of
    // the axis is west, so a source at 290 deg.
    let arr = Array::ula(6, LAMBDA / 2.0, 0.0);
    let x = simulate(&arr, LAMBDA, &[(290.0, 1.0)], 0.01, 800, 2);
    let b = root_music(&covariance(&x), &arr, LAMBDA, 1);
    assert_eq!(b.len(), 1);
    assert!(ang_diff(b[0], 290.0).abs() < 0.5, "{b:?}");
    // Spatial smoothing and FB keep the answer.
    let res = estimate(
        &covariance(&x),
        &arr,
        LAMBDA,
        &Options {
            smoothing: 4,
            forward_backward: true,
            ..Default::default()
        },
    );
    let near = res
        .peaks
        .iter()
        .take(2)
        .any(|p| ang_diff(p.bearing_deg, 290.0).abs() < 2.0);
    assert!(near, "{:?}", &res.peaks[..2]);
}

#[test]
fn calibration_removes_element_gains() {
    let arr = uca5();
    let gains: Vec<Cd> = (0..5)
        .map(|i| Cd::from_polar(1.0 + 0.1 * i as f64, 0.7 * i as f64))
        .collect();
    // Noise source: same signal on all elements.
    let mut cal = simulate(
        &Array::custom(vec![[0.0, 0.0]; 5]),
        LAMBDA,
        &[(0.0, 1.0)],
        0.001,
        500,
        1,
    );
    cal.iter_mut()
        .zip(&gains)
        .for_each(|(c, g)| c.iter_mut().for_each(|v| *v *= g));
    let g = estimate_calibration(&covariance(&cal), &arr, LAMBDA, None);
    // The gains are found up to one common complex factor.
    let k = g[0] / gains[0];
    for i in 0..5 {
        assert!((g[i] / gains[i] - k).norm() < 0.02 * k.norm());
    }
    let mut x = simulate(&arr, LAMBDA, &[(77.0, 1.0)], 0.02, 500, 5);
    x.iter_mut()
        .zip(&gains)
        .for_each(|(c, gg)| c.iter_mut().for_each(|v| *v *= gg));
    let r = apply_calibration(&covariance(&x), &g);
    let res = estimate(&r, &arr, LAMBDA, &Options::default());
    assert!(
        ang_diff(res.bearing_deg, 77.0).abs() < 1.5,
        "{}",
        res.bearing_deg
    );
}

#[test]
fn beam_has_unit_gain_and_nulls() {
    let arr = uca5();
    let w = beam_weights(&arr, LAMBDA, 30.0, &[150.0]);
    let g = |b: f64| {
        steering(&arr, LAMBDA, b)
            .iter()
            .zip(&w)
            .map(|(a, w)| w.conj() * a)
            .sum::<Cd>()
            .norm()
    };
    assert!((g(30.0) - 1.0).abs() < 1e-9);
    assert!(g(150.0) < 1e-9);
    let x = simulate(&arr, LAMBDA, &[(30.0, 1.0)], 0.0, 10, 1);
    assert_eq!(beamform(&x, &w).len(), 10);
}

#[test]
fn circular_statistics() {
    assert!(
        (circ_mean(&[350.0, 10.0], None) - 0.0).abs() < 1e-9
            || (circ_mean(&[350.0, 10.0], None) - 360.0).abs() < 1e-9
    );
    assert_eq!(ang_diff(10.0, 350.0), 20.0);
    assert_eq!(wrap360(-90.0), 270.0);
    assert!(circ_std(&[5.0, 5.0, 5.0]) < 1e-3);
    let mut a = BearingAverager::new(3);
    for b in [100.0, 350.0, 10.0, 0.0] {
        a.add(b, 1.0);
    }
    assert_eq!(a.len(), 3);
    assert!(ang_diff(a.mean(), 0.0).abs() < 1e-6);
    assert_eq!(estimate_sources(&[10.0, 0.01, 0.011, 0.0099], 100), 1);
}

#[test]
fn bad_input_does_not_panic() {
    let arr = uca5();
    let r = CMat::new(5);
    let res = estimate(&r, &arr, LAMBDA, &Options::default());
    assert!(res.confidence <= 1.0);
    let mut nan = CMat::new(5);
    nan.a[3] = Cd::new(f64::NAN, 0.0);
    assert!(
        estimate(&nan, &arr, LAMBDA, &Options::default())
            .peaks
            .is_empty()
    );
    assert!(
        estimate(&CMat::new(0), &arr, LAMBDA, &Options::default())
            .peaks
            .is_empty()
    );
    assert!(root_music(&r, &arr, LAMBDA, 1).is_empty());
    assert!(covariance(&[]).n == 0);
    assert!(solve(CMat::new(3), vec![Cd::default(); 3]).is_none());
}
