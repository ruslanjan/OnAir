// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Earth-space links. Port of `core/src/prop/sat_link.cpp`.
//!
//! * Look angles and slant range from a WGS 84 station to a satellite that
//!   is given by latitude, longitude and altitude (for example a GEO slot).
//! * Range rate and Doppler of a circular-orbit satellite at an elevation.
//! * The link budget with the atmosphere of ITU-R P.618-14 (rain for p % of
//!   the year, scintillation, the section 2.5 sum), the P.676-13 slant-path
//!   gases and the sky noise of P.618-14 section 3.

use crate::itu;
use std::f64::consts::PI;

const DEG: f64 = PI / 180.0;
const RE: f64 = 6371.0;
const A: f64 = 6378.137;
const E2: f64 = 0.006_694_379_990_14;
const MU: f64 = 398_600.441_8;

/// Look angles from a station to a satellite.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Look {
    pub range_km: f64,
    pub elev_deg: f64,
    pub az_deg: f64,
}

/// Station: geodetic latitude and longitude (degrees), height above sea
/// level (km). Satellite: geocentric latitude and longitude, altitude
/// above the 6378.137 km radius.
pub fn look(
    st_lat: f64,
    st_lon: f64,
    st_h_km: f64,
    sat_lat: f64,
    sat_lon: f64,
    sat_alt_km: f64,
) -> Look {
    let (p, l) = (st_lat * DEG, st_lon * DEG);
    let n = A / (1.0 - E2 * p.sin() * p.sin()).sqrt();
    let x = (n + st_h_km) * p.cos() * l.cos();
    let y = (n + st_h_km) * p.cos() * l.sin();
    let z = (n * (1.0 - E2) + st_h_km) * p.sin();
    let (r, sp, sl) = (A + sat_alt_km, sat_lat * DEG, sat_lon * DEG);
    let dx = r * sp.cos() * sl.cos() - x;
    let dy = r * sp.cos() * sl.sin() - y;
    let dz = r * sp.sin() - z;
    let e = -l.sin() * dx + l.cos() * dy;
    let nn = -p.sin() * l.cos() * dx - p.sin() * l.sin() * dy + p.cos() * dz;
    let u = p.cos() * l.cos() * dx + p.cos() * l.sin() * dy + p.sin() * dz;
    Look {
        range_km: (dx * dx + dy * dy + dz * dz).sqrt(),
        elev_deg: u.atan2(e.hypot(nn)) / DEG,
        az_deg: (e.atan2(nn) / DEG + 360.0) % 360.0,
    }
}

/// Speed in a circular orbit, km/s.
pub fn orbital_speed_km_s(alt_km: f64) -> f64 {
    (MU / (RE + alt_km.max(0.0))).sqrt()
}

/// Slant range on a spherical earth, station at sea level.
pub fn slant_range_km(alt_km: f64, elev_deg: f64) -> f64 {
    let (s, c) = ((elev_deg * DEG).sin(), (elev_deg * DEG).cos());
    ((RE + alt_km).powi(2) - RE * RE * c * c).sqrt() - RE * s
}

/// Line-of-sight speed (magnitude, km/s) of a circular-orbit satellite whose
/// ground track goes through the station, at an elevation. The largest
/// Doppler of a pass is at the horizon, zero overhead.
pub fn range_rate_km_s(alt_km: f64, elev_deg: f64) -> f64 {
    let gamma = PI / 2.0
        - elev_deg * DEG
        - (RE * (elev_deg * DEG).cos() / (RE + alt_km))
            .clamp(-1.0, 1.0)
            .asin();
    orbital_speed_km_s(alt_km) * RE * gamma.sin() / slant_range_km(alt_km, elev_deg).max(1e-3)
}

/// The Doppler shift of `f_mhz` at a range rate, Hz.
pub fn doppler_hz(f_mhz: f64, range_rate_km_s: f64) -> f64 {
    f_mhz * 1e6 * range_rate_km_s / 299_792.458
}

/// The input of a link budget.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct Link {
    pub f_ghz: f64,
    /// Of the transmitting end (the satellite for a downlink).
    pub eirp_dbw: f64,
    pub rx_gain_dbi: f64,
    /// Receiver (LNB) noise figure.
    pub rx_noise_figure_db: f64,
    pub rx_feeder_db: f64,
    /// Station antenna diameter (scintillation).
    pub antenna_m: f64,
    pub efficiency: f64,
    /// What the antenna sees of the warm ground, K.
    pub ground_pickup_k: f64,
    pub st_lat: f64,
    pub st_h_km: f64,
    pub elev_deg: f64,
    pub range_km: f64,
    /// Rain rate exceeded 0.01 % of an average year, mm/h.
    pub rain_r001: f64,
    /// The link must work this % of the year.
    pub availability_pct: f64,
    /// Polarisation tilt (0 horizontal, 90 vertical, 45 circular).
    pub tau_deg: f64,
    /// Surface water vapour density, g/m3.
    pub rho0: f64,
    /// Below 0: from the latitude.
    pub rain_height_km: f64,
    /// Wet refractivity for scintillation.
    pub n_wet: f64,
    pub bandwidth_hz: f64,
    pub required_snr_db: f64,
}

impl Default for Link {
    fn default() -> Self {
        Link {
            f_ghz: 11.7,
            eirp_dbw: 50.0,
            rx_gain_dbi: 35.0,
            rx_noise_figure_db: 1.0,
            rx_feeder_db: 0.0,
            antenna_m: 0.8,
            efficiency: 0.6,
            ground_pickup_k: 20.0,
            st_lat: 50.0,
            st_h_km: 0.0,
            elev_deg: 30.0,
            range_km: 38000.0,
            rain_r001: 30.0,
            availability_pct: 99.9,
            tau_deg: 45.0,
            rho0: 7.5,
            rain_height_km: -1.0,
            n_wet: 42.0,
            bandwidth_hz: 36e6,
            required_snr_db: 5.0,
        }
    }
}

/// The result of a link budget.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Budget {
    pub fspl_db: f64,
    pub gas_db: f64,
    pub rain_db: f64,
    pub scint_db: f64,
    pub atm_db: f64,
    pub total_loss_db: f64,
    pub sky_k: f64,
    pub tsys_k: f64,
    pub gt_db_k: f64,
    pub rx_dbw: f64,
    pub cn0_db_hz: f64,
    pub cn_db: f64,
    pub margin_db: f64,
    /// Without rain and scintillation.
    pub clear_sky_cn_db: f64,
}

/// Calculate a link budget.
pub fn budget(l: &Link) -> Budget {
    let f = l.f_ghz.max(0.01);
    let el = l.elev_deg.clamp(0.1, 90.0);
    let mut b = Budget {
        fspl_db: 92.45 + 20.0 * f.log10() + 20.0 * l.range_km.max(1.0).log10(),
        ..Budget::default()
    };
    if f >= 1.0 {
        b.gas_db = itu::slant_gas_db(f, l.st_h_km, el, l.rho0);
    }
    let p = (100.0 - l.availability_pct).clamp(0.001, 50.0);
    if f >= 1.0 {
        b.rain_db = itu::rain_slant_db(
            f,
            el,
            l.st_lat,
            l.st_h_km,
            l.rain_r001,
            p.min(5.0),
            l.tau_deg,
            l.rain_height_km,
        );
    }
    if f >= 4.0 && el >= 5.0 {
        b.scint_db = itu::scintillation_db(f, el, l.antenna_m, p, l.n_wet, l.efficiency);
    }
    b.atm_db = itu::total_earth_space_db(b.gas_db, b.rain_db, 0.0, b.scint_db);
    b.total_loss_db = b.fspl_db + b.atm_db;
    let noise_k = |absorb_db: f64| {
        let t = 10f64.powf(-absorb_db / 10.0);
        let sky = 275.0 * (1.0 - t) + 2.7 * t;
        let lf = 10f64.powf(l.rx_feeder_db.max(0.0) / 10.0);
        let trx = 290.0 * (10f64.powf(l.rx_noise_figure_db / 10.0) - 1.0);
        (
            sky,
            (sky + l.ground_pickup_k) / lf + 290.0 * (1.0 - 1.0 / lf) + trx,
        )
    };
    (b.sky_k, b.tsys_k) = noise_k(b.gas_db + b.rain_db);
    let g = l.rx_gain_dbi - l.rx_feeder_db;
    let bw = 10.0 * l.bandwidth_hz.max(1.0).log10();
    b.gt_db_k = g - 10.0 * b.tsys_k.log10();
    b.rx_dbw = l.eirp_dbw - b.total_loss_db + g;
    b.cn0_db_hz = l.eirp_dbw - b.total_loss_db + b.gt_db_k + 228.6;
    b.cn_db = b.cn0_db_hz - bw;
    b.margin_db = b.cn_db - l.required_snr_db;
    let (_, tc) = noise_k(b.gas_db);
    b.clear_sky_cn_db = l.eirp_dbw - b.fspl_db - b.gas_db + g - 10.0 * tc.log10() + 228.6 - bw;
    b
}

#[cfg(test)]
mod tests {
    use super::*;

    fn near(a: f64, b: f64, tol: f64) {
        assert!((a - b).abs() <= tol, "{a} vs {b} +- {tol}");
    }

    #[test]
    fn geometry() {
        let k = look(0.0, 0.0, 0.0, 0.0, 0.0, 35786.0);
        near(k.elev_deg, 90.0, 0.01);
        near(k.range_km, 35786.0, 0.5);
        let k = look(51.5, 0.0, 0.0, 0.0, 28.2, 35786.0);
        near(k.elev_deg, 25.4, 0.4);
        near(k.az_deg, 145.6, 0.6);
        near(k.range_km, 39031.0, 40.0);
        assert!(look(51.5, 0.0, 0.0, 0.0, 180.0, 35786.0).elev_deg < 0.0);
        near(orbital_speed_km_s(420.0), 7.66, 0.01);
        near(range_rate_km_s(420.0, 0.0), 7.20, 0.05);
        near(range_rate_km_s(420.0, 90.0), 0.0, 1e-3);
        near(doppler_hz(145.8, range_rate_km_s(420.0, 0.0)), 3500.0, 50.0);
        near(slant_range_km(420.0, 90.0), 420.0, 1e-6);
        near(slant_range_km(420.0, 0.0), 2351.0, 2.0);
    }

    #[test]
    fn ku_band_tv_downlink() {
        let mut l = Link {
            f_ghz: 11.7,
            eirp_dbw: 52.0,
            rx_gain_dbi: 37.6,
            rx_noise_figure_db: 1.0,
            antenna_m: 0.8,
            st_lat: 51.5,
            elev_deg: 25.4,
            range_km: 39031.0,
            bandwidth_hz: 36e6,
            rain_r001: 28.0,
            availability_pct: 99.9,
            required_snr_db: 3.0,
            ..Link::default()
        };
        let b = budget(&l);
        near(b.fspl_db, 205.64, 0.05);
        assert!(b.gas_db > 0.05 && b.gas_db < 0.4, "{}", b.gas_db);
        near(b.clear_sky_cn_db, 16.7, 1.5);
        assert!(b.rain_db > 0.5 && b.rain_db < 6.0, "{}", b.rain_db);
        assert!(b.cn_db < b.clear_sky_cn_db);
        l.availability_pct = 99.99;
        assert!(budget(&l).rain_db > b.rain_db);
    }
}
