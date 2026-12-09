// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The building blocks of a path loss and a link budget: free space
//! (P.525), noise (P.372, simplified) and the receive chain (Friis), the
//! plane-earth and exact two-ray models, knife-edge and smooth-earth
//! diffraction (P.526), troposcatter (P.452), clutter (P.2108), rain and
//! gases, polarisation, the ground wave (Norton / Terman with the P.526
//! curvature), the solar zenith, and sphere geodesy. Port of the basic
//! functions of `core/src/prop/prop.cpp`.

use crate::itu;
use std::f64::consts::PI;

const DEG: f64 = PI / 180.0;
/// Earth radius, km.
pub const RE_KM: f64 = 6371.0;
/// The 4/3 effective earth radius, km.
pub const AE_KM: f64 = 8495.0;

/// The man-made noise environment at the receiver (P.372).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum Env {
    Quiet,
    Rural,
    #[default]
    Residential,
    City,
}

impl Env {
    pub const ALL: [Env; 4] = [Env::Quiet, Env::Rural, Env::Residential, Env::City];
    /// The index used by the P.533 noise (0 quiet rural .. 3 city).
    pub fn index(self) -> usize {
        self as usize
    }
}

/// Ground constants.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum Ground {
    Sea,
    Wet,
    #[default]
    Average,
    Dry,
}

impl Ground {
    pub const ALL: [Ground; 4] = [Ground::Sea, Ground::Wet, Ground::Average, Ground::Dry];
    /// Conductivity, S/m.
    pub fn sigma(self) -> f64 {
        match self {
            Ground::Sea => 5.0,
            Ground::Wet => 0.01,
            Ground::Average => 0.005,
            Ground::Dry => 0.001,
        }
    }
    /// Relative permittivity.
    pub fn eps(self) -> f64 {
        match self {
            Ground::Sea => 80.0,
            Ground::Wet => 30.0,
            Ground::Average => 15.0,
            Ground::Dry => 4.0,
        }
    }
}

/// Antenna polarisation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum Pol {
    #[default]
    Vertical,
    Horizontal,
    CircularRight,
    CircularLeft,
}

impl Pol {
    fn linear(self) -> bool {
        matches!(self, Pol::Vertical | Pol::Horizontal)
    }
}

/// What is round the receive antenna (P.2108 classes).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum Clutter {
    #[default]
    Open,
    Suburban,
    Urban,
    DenseUrban,
    Forest,
}

/// P.525: 32.45 + 20 log f + 20 log d.
pub fn fspl_db(f_mhz: f64, d_km: f64) -> f64 {
    32.45 + 20.0 * f_mhz.max(1e-6).log10() + 20.0 * d_km.max(1e-6).log10()
}

/// -174 dBm/Hz + 10 log B.
pub fn ktb_dbm(bandwidth_hz: f64) -> f64 {
    -174.0 + 10.0 * bandwidth_hz.max(1.0).log10()
}

/// P.372 man-made noise, dB above kTB.
pub fn man_made_fa(f_mhz: f64, env: Env) -> f64 {
    let (c, d) = match env {
        Env::City => (76.8, 27.7),
        Env::Residential => (72.5, 27.7),
        Env::Rural => (67.2, 27.7),
        Env::Quiet => (53.6, 28.6),
    };
    c - d * f_mhz.max(0.01).log10()
}

/// P.372 galactic noise; the ionosphere keeps it out below about 5 MHz
/// (faded in between 5 and 12 MHz).
pub fn galactic_fa(f_mhz: f64) -> f64 {
    let g = 52.0 - 23.0 * f_mhz.max(0.01).log10();
    let w = ((f_mhz - 5.0) / 7.0).clamp(0.0, 1.0);
    if w <= 0.0 {
        -100.0
    } else {
        g + 10.0 * w.log10()
    }
}

/// Day of the year (1..366).
fn day_of_year(y: i32, m: u32, d: u32) -> u32 {
    const CUM: [u32; 12] = [0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334];
    let leap = (y % 4 == 0 && y % 100 != 0) || y % 400 == 0;
    let mm = m.clamp(1, 12);
    CUM[(mm - 1) as usize] + d.clamp(1, 31) + u32::from(leap && mm > 2)
}

/// The cosine of the solar zenith angle.
pub fn solar_cos_zenith(lat: f64, lon: f64, y: i32, m: u32, d: u32, utc_hour: f64) -> f64 {
    let doy = f64::from(day_of_year(y, m, d));
    let decl = 23.44 * DEG * (2.0 * PI * (doy - 81.0) / 365.0).sin();
    let h = (15.0 * (utc_hour - 12.0) + lon) * DEG;
    (lat * DEG).sin() * decl.sin() + (lat * DEG).cos() * decl.cos() * h.cos()
}

/// A rough P.372 median of atmospheric (lightning) noise, dB above kTB:
/// day and night curves for summer at about 40 degrees, the latitude and
/// the season.
pub fn atmospheric_fa(
    f_mhz: f64,
    lat: f64,
    lon: f64,
    y: i32,
    m: u32,
    d: u32,
    utc_hour: f64,
) -> f64 {
    if f_mhz >= 30.0 {
        return -100.0;
    }
    let f = f_mhz.max(0.1);
    let lf = f.log10();
    let night = if f <= 10.0 {
        90.0 - 38.0 * lf
    } else {
        52.0 - 60.0 * (f / 10.0).log10()
    };
    let dayv = if f <= 10.0 {
        45.0 - 10.0 * lf
    } else {
        35.0 - 50.0 * (f / 10.0).log10()
    };
    let c = solar_cos_zenith(lat, lon, y, m, d, utc_hour);
    let t = ((c + 0.1) / 0.2).clamp(0.0, 1.0);
    let mut fa = night + (dayv - night) * t;
    fa += 10.0 - 20.0 * ((lat.abs() - 20.0) / 40.0).clamp(0.0, 1.0);
    let s = (2.0 * PI * (f64::from(m) - 7.0) / 12.0).cos() * if lat >= 0.0 { 1.0 } else { -1.0 };
    fa + 5.0 * s - 5.0
}

/// Man-made and galactic noise, power sum, dB above kTB.
pub fn external_noise_fa(f_mhz: f64, env: Env) -> f64 {
    let s = 10f64.powf(man_made_fa(f_mhz, env) / 10.0) + 10f64.powf(galactic_fa(f_mhz) / 10.0);
    (10.0 * s.log10()).max(0.0)
}

/// Friis: the noise figure of feeder + radio (with an optional preamplifier
/// at the antenna), at the antenna terminals, dB.
pub fn cascade_nf_db(feeder_db: f64, radio_nf_db: f64, preamp: Option<(f64, f64)>) -> f64 {
    let l = 10f64.powf(feeder_db.max(0.0) / 10.0);
    let fr = 10f64.powf(radio_nf_db.max(0.0) / 10.0);
    let chain = l * fr;
    match preamp {
        None => 10.0 * chain.log10(),
        Some((gain_db, nf_db)) => {
            let fp = 10f64.powf(nf_db.max(0.0) / 10.0);
            let gp = 10f64.powf(gain_db / 10.0);
            10.0 * (fp + (chain - 1.0) / gp.max(1e-3)).log10()
        }
    }
}

/// kTB (fa + f - 1), dBm.
pub fn system_noise_dbm(bandwidth_hz: f64, fa_db: f64, sys_nf_db: f64) -> f64 {
    let fa = 10f64.powf(fa_db / 10.0);
    let f = 10f64.powf(sys_nf_db.max(0.0) / 10.0);
    ktb_dbm(bandwidth_hz) + 10.0 * (fa + f - 1.0).log10()
}

/// Field strength (dBuV/m) at the receiver from the received power.
pub fn field_dbuvm(rx_dbm: f64, f_mhz: f64, rx_gain_dbi: f64) -> f64 {
    rx_dbm - rx_gain_dbi + 20.0 * f_mhz.max(1e-6).log10() + 77.2
}

/// The voltage into 50 ohms, uV.
pub fn dbm_to_uv50(dbm: f64) -> f64 {
    (10f64.powf(dbm / 10.0) * 1e-3 * 50.0).sqrt() * 1e6
}

/// Radio horizon of an antenna pair over a 4/3 earth, km.
pub fn radio_horizon_km(h1_m: f64, h2_m: f64) -> f64 {
    4.12 * (h1_m.max(0.0).sqrt() + h2_m.max(0.0).sqrt())
}

/// The two-ray asymptote: 40 log d - 20 log h1 h2.
pub fn plane_earth_loss_db(d_km: f64, h1_m: f64, h2_m: f64) -> f64 {
    40.0 * (d_km.max(1e-6) * 1000.0).log10() - 20.0 * (h1_m.max(0.5) * h2_m.max(0.5)).log10()
}

/// Exact two-ray with a reflection of -1 (nulls floored at -60 dB).
pub fn two_ray_loss_db(f_mhz: f64, d_km: f64, h1_m: f64, h2_m: f64) -> f64 {
    let d = d_km.max(1e-6) * 1000.0;
    let (h1, h2) = (h1_m.max(0.0), h2_m.max(0.0));
    let delta = (d * d + (h1 + h2).powi(2)).sqrt() - (d * d + (h1 - h2).powi(2)).sqrt();
    let k = 2.0 * PI * f_mhz / 299.792458;
    let a = (2.0 * (k * delta / 2.0).sin()).abs().max(1e-3);
    fspl_db(f_mhz, d_km) - 20.0 * a.log10()
}

/// P.526 single knife edge J(v), dB (0 below v = -0.78).
pub fn knife_edge_j(v: f64) -> f64 {
    if v.is_nan() || v <= -0.78 {
        return 0.0;
    }
    6.9 + 20.0 * (((v - 0.1).powi(2) + 1.0).sqrt() + v - 0.1).log10()
}

/// P.526 diffraction parameter of an obstacle `h_m` above the line.
pub fn fresnel_v(h_m: f64, d1_km: f64, d2_km: f64, f_mhz: f64) -> f64 {
    let lambda = 299.792458 / f_mhz;
    let (d1, d2) = (d1_km.max(1e-6) * 1000.0, d2_km.max(1e-6) * 1000.0);
    h_m * (2.0 / lambda * (1.0 / d1 + 1.0 / d2)).sqrt()
}

/// P.526 3.1.1: smooth-earth diffraction (the loss below free space), any
/// distance, effective radius `ae_km`.
pub fn smooth_earth_residue_db(
    f_mhz: f64,
    d_km: f64,
    h1_m: f64,
    h2_m: f64,
    ae_km: f64,
    g: Ground,
    pol: Pol,
) -> f64 {
    let (eps, sig) = (g.eps(), g.sigma());
    let x = 18000.0 * sig / f_mhz;
    let kh = 0.36 * (ae_km * f_mhz).powf(-1.0 / 3.0) * ((eps - 1.0).powi(2) + x * x).powf(-0.25);
    let k = if pol == Pol::Horizontal {
        kh
    } else {
        kh * (eps * eps + x * x).sqrt()
    };
    let (k2, k4) = (k * k, k * k * k * k);
    let beta = (1.0 + 1.6 * k2 + 0.67 * k4) / (1.0 + 4.5 * k2 + 1.53 * k4);
    let xx = (2.2 * beta * f_mhz.cbrt() * ae_km.powf(-2.0 / 3.0) * d_km).max(1e-6);
    let ff = if xx >= 1.6 {
        11.0 + 10.0 * xx.log10() - 17.6 * xx
    } else {
        -20.0 * xx.log10() - 5.6488 * xx.powf(1.425)
    };
    let gh = |hm: f64| {
        let b = beta * 9.6e-3 * f_mhz.powf(2.0 / 3.0) * ae_km.powf(-1.0 / 3.0) * hm.max(0.0);
        let v = if b > 2.0 {
            17.6 * (b - 1.1).sqrt() - 5.0 * (b - 1.1).log10() - 8.0
        } else {
            20.0 * (b + 0.1 * b * b * b).max(1e-9).log10()
        };
        v.max(2.0 + 20.0 * k.log10())
    };
    -(ff + gh(h1_m) + gh(h2_m))
}

/// P.526 3.2: diffraction loss over a smooth 4/3 earth, with the
/// line-of-sight interpolation (no step at the horizon).
pub fn diffraction_loss_db(
    f_mhz: f64,
    d_km: f64,
    h1_m: f64,
    h2_m: f64,
    g: Ground,
    pol: Pol,
) -> f64 {
    let (h1, h2, d) = (
        h1_m.max(0.5) / 1000.0,
        h2_m.max(0.5) / 1000.0,
        d_km.max(1e-3),
    );
    let dlos = (2.0 * AE_KM).sqrt() * (h1.sqrt() + h2.sqrt());
    if d >= dlos {
        return smooth_earth_residue_db(f_mhz, d, h1_m, h2_m, AE_KM, g, pol).max(0.0);
    }
    let c = (h1 - h2) / (h1 + h2);
    let m = d * d / (4.0 * AE_KM * (h1 + h2));
    let arg = (1.5 * c * (3.0 * m / (m + 1.0).powi(3)).sqrt()).clamp(-1.0, 1.0);
    let b = 2.0 * ((m + 1.0) / (3.0 * m)).sqrt() * (PI / 3.0 + arg.acos() / 3.0).cos();
    let d1 = d / 2.0 * (1.0 + b);
    let d2 = d - d1;
    let h_clear =
        ((h1 - d1 * d1 / (2.0 * AE_KM)) * d2 + (h2 - d2 * d2 / (2.0 * AE_KM)) * d1) / d * 1000.0;
    let lambda = 299.792458 / f_mhz;
    let hreq = 0.552 * (d1 * 1000.0 * d2 * 1000.0 * lambda / (d * 1000.0)).sqrt();
    if h_clear > hreq {
        return 0.0;
    }
    let aem = 0.5 * (d / (h1.sqrt() + h2.sqrt())).powi(2);
    let ah = smooth_earth_residue_db(f_mhz, d, h1_m, h2_m, aem, g, pol);
    if ah < 0.0 {
        return 0.0;
    }
    (1.0 - h_clear / hreq) * ah
}

/// P.452 4.3: troposcatter basic loss, 50 % of the time (smooth earth).
pub fn troposcatter_loss_db(f_mhz: f64, d_km: f64, h1_m: f64, h2_m: f64, gains_dbi: f64) -> f64 {
    let fg = f_mhz.max(30.0) / 1000.0;
    let d = d_km.max(1.0);
    let lf = 25.0 * fg.log10() - 2.5 * (fg / 2.0).log10().powi(2);
    let theta = (1000.0 * d / AE_KM
        - 1000.0
            * ((2.0 * h1_m.max(0.5) / 1000.0 / AE_KM).sqrt()
                + (2.0 * h2_m.max(0.5) / 1000.0 / AE_KM).sqrt()))
    .max(0.0);
    let lc = 0.051 * (0.055 * gains_dbi.max(0.0)).exp();
    190.1 + lf + 20.0 * d.log10() + 0.573 * theta - 0.15 * 325.0 + lc
}

/// P.2108 3.1 terminal clutter correction (0 for open ground).
pub fn clutter_loss_db(f_mhz: f64, h_m: f64, c: Clutter) -> f64 {
    if c == Clutter::Open || f_mhz < 30.0 {
        return 0.0;
    }
    let r = match c {
        Clutter::Suburban => 10.0,
        Clutter::DenseUrban => 20.0,
        _ => 15.0,
    };
    if h_m >= r {
        return 0.0;
    }
    let fg = f_mhz.clamp(30.0, 3000.0) / 1000.0;
    let hdif = r - h_m.max(0.0);
    let theta = (hdif / 27.0).atan() / DEG;
    let v = 0.342 * fg.sqrt() * (hdif * theta).sqrt();
    (knife_edge_j(v) - 6.03).max(0.0)
}

/// Rain on a terrestrial path (P.838 with an effective path length).
pub fn rain_loss_db(f_mhz: f64, d_km: f64, rain_mmh: f64) -> f64 {
    if f_mhz < 1000.0 {
        return 0.0;
    }
    let g = itu::rain_gamma_db_km(f_mhz / 1000.0, rain_mmh, 0.0, 0.0);
    if g <= 0.0 {
        return 0.0;
    }
    let d0 = 35.0 * (-0.015 * rain_mmh.min(100.0)).exp();
    g * d_km / (1.0 + d_km / d0)
}

/// Gaseous attenuation at sea level (P.676), dB/km (0 below 1 GHz).
pub fn gas_specific_db_km(f_mhz: f64) -> f64 {
    if f_mhz.is_nan() || f_mhz < 1000.0 {
        0.0
    } else {
        itu::gamma_gas_sea_level(f_mhz / 1000.0)
    }
}

/// Polarisation mismatch loss.
pub fn pol_loss_db(tx: Pol, rx: Pol) -> f64 {
    if tx == rx {
        0.0
    } else if tx.linear() != rx.linear() {
        3.0
    } else {
        20.0
    }
}

/// Norton ground-wave attenuation factor (0..1), Terman's form.
pub fn ground_wave_factor(f_mhz: f64, d_km: f64, g: Ground, pol: Pol) -> f64 {
    let lambda = 299.792458 / f_mhz;
    let x = 18000.0 * g.sigma() / f_mhz;
    let eps = g.eps();
    let mut p = PI * d_km * 1000.0 / (lambda * x);
    if pol == Pol::Horizontal {
        p /= ((eps - 1.0) / x).atan().cos();
    } else {
        p *= ((eps + 1.0) / x).atan().cos();
    }
    (2.0 + 0.3 * p) / (2.0 + p + 0.6 * p * p)
}

/// Ground-wave basic loss: flat Norton close in, the curved earth (P.526)
/// beyond.
pub fn ground_wave_loss_db(
    f_mhz: f64,
    d_km: f64,
    g: Ground,
    pol: Pol,
    h1_m: f64,
    h2_m: f64,
) -> f64 {
    let d = d_km.max(0.01);
    let flat = fspl_db(f_mhz, d) - 20.0 * ground_wave_factor(f_mhz, d, g, pol).max(1e-12).log10();
    let curved = fspl_db(f_mhz, d) + smooth_earth_residue_db(f_mhz, d, h1_m, h2_m, AE_KM, g, pol);
    flat.max(curved)
}

/// Great-circle distance on a sphere of 6371 km.
pub fn great_circle_km(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> f64 {
    let (a1, a2) = (lat1 * DEG, lat2 * DEG);
    let (dl, dp) = ((lon2 - lon1) * DEG, a2 - a1);
    let h = (dp / 2.0).sin().powi(2) + a1.cos() * a2.cos() * (dl / 2.0).sin().powi(2);
    2.0 * RE_KM * h.sqrt().min(1.0).asin()
}

/// Initial bearing, degrees 0..360.
pub fn bearing_deg(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> f64 {
    let (p1, p2, dl) = (lat1 * DEG, lat2 * DEG, (lon2 - lon1) * DEG);
    let b = (dl.sin() * p2.cos()).atan2(p1.cos() * p2.sin() - p1.sin() * p2.cos() * dl.cos()) / DEG;
    (b + 360.0) % 360.0
}

/// The point `dist_km` from a position along a bearing.
pub fn destination(lat: f64, lon: f64, bearing: f64, dist_km: f64) -> (f64, f64) {
    let (d, b, p1, l1) = (dist_km / RE_KM, bearing * DEG, lat * DEG, lon * DEG);
    let p2 = (p1.sin() * d.cos() + p1.cos() * d.sin() * b.cos())
        .clamp(-1.0, 1.0)
        .asin();
    let l2 = l1 + (b.sin() * d.sin() * p1.cos()).atan2(d.cos() - p1.sin() * p2.sin());
    (p2 / DEG, (l2 / DEG + 540.0).rem_euclid(360.0) - 180.0)
}

/// 10.7 cm solar flux to sunspot number (P.371).
pub fn sfi_to_sunspot(sfi: f64) -> f64 {
    let s = sfi.max(63.7);
    (-0.728 + (0.728f64.powi(2) + 4.0 * 0.00089 * (s - 63.7)).sqrt()) / (2.0 * 0.00089)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn free_space_and_noise() {
        assert!((fspl_db(100.0, 10.0) - 92.45).abs() < 1e-9);
        assert!((ktb_dbm(1.0) + 174.0).abs() < 1e-9);
        assert!((ktb_dbm(12500.0) + 133.03).abs() < 0.01);
        assert!(man_made_fa(1.0, Env::City) > man_made_fa(1.0, Env::Quiet));
        assert_eq!(galactic_fa(3.0), -100.0);
        assert!((galactic_fa(20.0) - (52.0 - 23.0 * 20f64.log10())).abs() < 1e-9);
        assert!((cascade_nf_db(0.0, 6.0, None) - 6.0).abs() < 1e-9);
        // a preamplifier at the antenna hides a lossy feeder
        let a = cascade_nf_db(3.0, 6.0, None);
        let b = cascade_nf_db(3.0, 6.0, Some((20.0, 1.0)));
        assert!((a - 9.0).abs() < 1e-9 && b < 1.5);
        assert!((system_noise_dbm(1.0, 0.0, 0.0) + 174.0).abs() < 1e-9);
        assert!((dbm_to_uv50(-107.0) - 1.0).abs() < 0.01);
        // a 10 m and 2 m antenna pair: about 18.9 km
        assert!((radio_horizon_km(10.0, 2.0) - 18.86).abs() < 0.05);
        let n = atmospheric_fa(2.0, 45.0, 0.0, 2026, 7, 1, 0.0);
        let d = atmospheric_fa(2.0, 45.0, 0.0, 2026, 7, 1, 12.0);
        assert!(n > d + 10.0);
        assert_eq!(atmospheric_fa(50.0, 0.0, 0.0, 2026, 1, 1, 0.0), -100.0);
    }

    #[test]
    fn ground_reflection_and_diffraction() {
        // the two-ray model is free space close in and 40 log d far out
        let far = two_ray_loss_db(100.0, 50.0, 10.0, 2.0);
        assert!((far - plane_earth_loss_db(50.0, 10.0, 2.0)).abs() < 1.0);
        assert!(knife_edge_j(-1.0) == 0.0);
        assert!((knife_edge_j(0.0) - 6.0).abs() < 0.1);
        assert!(knife_edge_j(2.0) > 15.0);
        assert!(fresnel_v(10.0, 5.0, 5.0, 100.0) > 0.0);
        // inside a clear line of sight no diffraction; beyond the horizon a lot
        assert_eq!(
            diffraction_loss_db(100.0, 1.0, 30.0, 30.0, Ground::Average, Pol::Vertical),
            0.0
        );
        let a = diffraction_loss_db(100.0, 60.0, 10.0, 2.0, Ground::Average, Pol::Vertical);
        let b = diffraction_loss_db(100.0, 100.0, 10.0, 2.0, Ground::Average, Pol::Vertical);
        assert!(a > 10.0 && b > a);
        // and it rises smoothly across the horizon
        let h = radio_horizon_km(10.0, 2.0);
        let l0 = diffraction_loss_db(100.0, h - 0.1, 10.0, 2.0, Ground::Average, Pol::Vertical);
        let l1 = diffraction_loss_db(100.0, h + 0.1, 10.0, 2.0, Ground::Average, Pol::Vertical);
        assert!((l0 - l1).abs() < 3.0, "{l0} {l1}");
        assert!(troposcatter_loss_db(1000.0, 300.0, 30.0, 30.0, 0.0) > fspl_db(1000.0, 300.0));
        assert_eq!(clutter_loss_db(100.0, 2.0, Clutter::Open), 0.0);
        assert!(clutter_loss_db(900.0, 2.0, Clutter::Urban) > 5.0);
        assert_eq!(rain_loss_db(500.0, 10.0, 50.0), 0.0);
        assert!(rain_loss_db(20_000.0, 10.0, 50.0) > 10.0);
        assert_eq!(gas_specific_db_km(100.0), 0.0);
        assert!(gas_specific_db_km(22_235.0) > gas_specific_db_km(15_000.0));
        assert_eq!(pol_loss_db(Pol::Vertical, Pol::Horizontal), 20.0);
        assert_eq!(pol_loss_db(Pol::Vertical, Pol::CircularRight), 3.0);
        assert_eq!(pol_loss_db(Pol::CircularLeft, Pol::CircularRight), 20.0);
    }

    #[test]
    fn ground_wave() {
        // medium wave over sea carries much further than over dry ground
        let sea = ground_wave_loss_db(1.0, 200.0, Ground::Sea, Pol::Vertical, 2.0, 2.0);
        let dry = ground_wave_loss_db(1.0, 200.0, Ground::Dry, Pol::Vertical, 2.0, 2.0);
        assert!(dry > sea + 10.0);
        assert!(sea >= fspl_db(1.0, 200.0));
        let f = ground_wave_factor(1.0, 10.0, Ground::Average, Pol::Vertical);
        assert!(f > 0.0 && f <= 1.0);
    }

    #[test]
    fn geodesy() {
        assert!((great_circle_km(0.0, 0.0, 0.0, 90.0) - RE_KM * PI / 2.0).abs() < 1e-6);
        assert!((bearing_deg(0.0, 0.0, 0.0, 10.0) - 90.0).abs() < 1e-9);
        let (la, lo) = destination(54.0, 25.0, 270.0, 500.0);
        assert!((great_circle_km(54.0, 25.0, la, lo) - 500.0).abs() < 1e-6);
        assert!((sfi_to_sunspot(63.7 + 0.728 * 100.0 + 0.00089 * 1e4) - 100.0).abs() < 1e-6);
        assert!((solar_cos_zenith(0.0, 0.0, 2026, 3, 21, 12.0) - 1.0).abs() < 0.01);
    }
}
