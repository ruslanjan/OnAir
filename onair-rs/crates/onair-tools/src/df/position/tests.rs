// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn geodesics_known_values() {
    // Flinders Peak to Buninyong (Vincenty's test): 54 972.271 m.
    let (lat1, lon1) = (
        -(37.0 + 57.0 / 60.0 + 3.72030 / 3600.0),
        144.0 + 25.0 / 60.0 + 29.52440 / 3600.0,
    );
    let (lat2, lon2) = (
        -(37.0 + 39.0 / 60.0 + 10.15610 / 3600.0),
        143.0 + 55.0 / 60.0 + 35.38390 / 3600.0,
    );
    let (d, a1, _, ok) = geod_inverse(lat1, lon1, lat2, lon2);
    assert!(ok);
    assert!((d - 54_972.271).abs() < 0.01, "{d}");
    assert!(
        (a1 - (306.0 + 52.0 / 60.0 + 5.37 / 3600.0)).abs() < 1e-3,
        "{a1}"
    );
    let (la, lo) = geod_direct(lat1, lon1, a1, d);
    assert!((la - lat2).abs() < 1e-8 && (lo - lon2).abs() < 1e-8);
}

fn lines_to(t: (f64, f64), st: &[(f64, f64)], err: &[f64]) -> Vec<BearingLine> {
    st.iter()
        .zip(err)
        .map(|(&(la, lo), e)| BearingLine {
            lat: la,
            lon: lo,
            bearing_deg: geod_inverse(la, lo, t.0, t.1).1 + e,
            sigma_deg: 2.0,
        })
        .collect()
}

#[test]
fn three_stations_fix() {
    let t = (54.70, 25.30);
    let st = [(54.60, 25.10), (54.80, 25.10), (54.65, 25.60)];
    for m in [FixMethod::Stansfield, FixMethod::MaxLikelihood] {
        let f = fix_position(&lines_to(t, &st, &[0.0; 3]), m);
        assert!(f.ok);
        let (d, _, _, _) = geod_inverse(f.lat, f.lon, t.0, t.1);
        // Stansfield works in a flat local frame: tens of metres here.
        assert!(
            d < if m == FixMethod::Stansfield {
                100.0
            } else {
                5.0
            },
            "{m:?} {d}"
        );
        assert!(f.e95.semi_major_m > f.e95.semi_minor_m && f.cep50_m > 0.0);
    }
    // A bad line is rejected.
    let st4 = [
        (54.60, 25.10),
        (54.80, 25.10),
        (54.65, 25.60),
        (54.90, 25.40),
    ];
    let f = fix_position_robust(
        &lines_to(t, &st4, &[0.5, -0.5, 0.3, 40.0]),
        FixMethod::MaxLikelihood,
        3.0,
        6.0,
    );
    assert!(f.ok && f.inliers == 3 && !f.inlier[3], "{f:?}");
    let (d, _, _, _) = geod_inverse(f.lat, f.lon, t.0, t.1);
    assert!(d < 500.0, "{d}");
}

#[test]
fn range_prior_and_bad_input() {
    let l = BearingLine {
        lat: 50.0,
        lon: 10.0,
        bearing_deg: 90.0,
        sigma_deg: 2.0,
    };
    let f = fix_with_range_prior(&l, 20_000.0, 5_000.0);
    assert!(f.ok && f.lon > 10.2);
    assert!((f.e95.orientation_deg - 90.0).abs() < 1e-6);
    let mut bad = l;
    bad.lat = f64::NAN;
    assert!(!fix_position(&[bad, l], FixMethod::MaxLikelihood).ok);
    assert!(!fix_position(&[l, l], FixMethod::MaxLikelihood).ok); // parallel
    assert!(!fix_position_robust(&[l], FixMethod::Stansfield, 3.0, 6.0).ok);
}
