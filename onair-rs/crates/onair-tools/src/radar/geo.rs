// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Geometry of the passive radar: distances, bearings and the bistatic
//! range ellipses for a map.

use std::f64::consts::PI;

const EARTH_M: f64 = 6_371_008.8;

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct LatLon {
    pub lat: f64,
    pub lon: f64,
}

/// Spherical distance, metres.
pub fn distance_m(a: LatLon, b: LatLon) -> f64 {
    let (dl, dn) = ((b.lat - a.lat).to_radians(), (b.lon - a.lon).to_radians());
    let h = (dl / 2.0).sin().powi(2)
        + a.lat.to_radians().cos() * b.lat.to_radians().cos() * (dn / 2.0).sin().powi(2);
    2.0 * EARTH_M * h.sqrt().min(1.0).asin()
}

/// Initial bearing, degrees (0 = north).
pub fn bearing_deg(f: LatLon, t: LatLon) -> f64 {
    let dn = (t.lon - f.lon).to_radians();
    let y = dn.sin() * t.lat.to_radians().cos();
    let x = f.lat.to_radians().cos() * t.lat.to_radians().sin()
        - f.lat.to_radians().sin() * t.lat.to_radians().cos() * dn.cos();
    let b = y.atan2(x).to_degrees();
    if b < 0.0 { b + 360.0 } else { b }
}

fn wrap180(mut d: f64) -> f64 {
    while d > 180.0 {
        d -= 360.0;
    }
    while d < -180.0 {
        d += 360.0;
    }
    d
}

/// The points whose path transmitter -> point -> receiver is the baseline
/// plus `excess_m` long: an ellipse with the foci at `tx` and `rx` (on a
/// local tangent plane at the mid point, good to about 0.1 % at 100 km).
pub fn bistatic_ellipse(tx: LatLon, rx: LatLon, excess_m: f64, points: usize) -> Vec<LatLon> {
    let l = distance_m(tx, rx);
    if !(excess_m > 0.0) || !(l > 0.0) || points < 8 {
        return Vec::new();
    }
    let dlon = wrap180(rx.lon - tx.lon);
    let mid = LatLon {
        lat: (tx.lat + rx.lat) / 2.0,
        lon: tx.lon + dlon / 2.0,
    };
    let m_n = EARTH_M * PI / 180.0;
    let m_e = m_n * mid.lat.to_radians().cos();
    let (ex, ey) = (dlon * m_e, (rx.lat - tx.lat) * m_n);
    let phi = ey.atan2(ex);
    let cf = ex.hypot(ey) / 2.0;
    let a = (ex.hypot(ey) + excess_m) / 2.0;
    let b = (a * a - cf * cf).max(0.0).sqrt();
    (0..points)
        .map(|i| {
            let th = 2.0 * PI * i as f64 / points as f64;
            let (u, v) = (a * th.cos(), b * th.sin());
            let e = u * phi.cos() - v * phi.sin();
            let n = u * phi.sin() + v * phi.cos();
            LatLon {
                lat: mid.lat + n / m_n,
                lon: mid.lon + e / m_e,
            }
        })
        .collect()
}
