// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Orbital elements, look angles, predicted Doppler and satellite identification from a Doppler curve.
//!
//! Port of `core/src/satmisc/sat_id.cpp` (and the parts of `core/src/geo` it uses), on the pure-Rust `sgp4` crate.
//! Elements come from text (a TLE file or a parameter): nothing is fetched from the network.

use sgp4::chrono::NaiveDate;
use sgp4::{Constants, Elements, MinutesSinceEpoch};

const C_KMS: f64 = 299_792.458;
const OMEGA_E: f64 = 7.292_115_146_706_979e-5;
/// Most satellites kept from one text.
pub const MAX_SATS: usize = 30_000;

/// One satellite with its propagator.
#[derive(Clone)]
pub struct Sat {
    pub name: String,
    pub norad: u64,
    epoch_unix: f64,
    k: Constants,
}

impl std::fmt::Debug for Sat {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Sat({} {})", self.name, self.norad)
    }
}

fn unix_of(e: &Elements) -> Option<f64> {
    let base = NaiveDate::from_ymd_opt(1970, 1, 1)?.and_hms_opt(0, 0, 0)?;
    Some((e.datetime - base).num_milliseconds() as f64 / 1000.0)
}

impl Sat {
    pub fn from_elements(e: &Elements) -> Option<Sat> {
        let k = Constants::from_elements(e).ok()?;
        let name = e
            .object_name
            .clone()
            .unwrap_or_else(|| format!("NORAD {}", e.norad_id));
        Some(Sat {
            name: name.trim().to_owned(),
            norad: e.norad_id,
            epoch_unix: unix_of(e)?,
            k,
        })
    }

    /// A satellite from mean elements (degrees, revolutions per day) at an epoch (unix seconds): for test signals.
    #[allow(clippy::too_many_arguments)]
    pub fn synthetic(
        name: &str,
        norad: u64,
        epoch_unix: f64,
        incl_deg: f64,
        raan_deg: f64,
        ecc: f64,
        argp_deg: f64,
        mean_anom_deg: f64,
        mean_motion: f64,
    ) -> Option<Sat> {
        let base = NaiveDate::from_ymd_opt(1970, 1, 1)?.and_hms_opt(0, 0, 0)?;
        let dt = base.checked_add_signed(sgp4::chrono::Duration::milliseconds(
            (epoch_unix * 1000.0) as i64,
        ))?;
        let e = Elements {
            object_name: Some(name.to_owned()),
            international_designator: None,
            norad_id: norad,
            classification: sgp4::Classification::Unclassified,
            datetime: dt,
            mean_motion_dot: 0.0,
            mean_motion_ddot: 0.0,
            drag_term: 1e-5,
            element_set_number: 999,
            inclination: incl_deg,
            right_ascension: raan_deg,
            eccentricity: ecc,
            argument_of_perigee: argp_deg,
            mean_anomaly: mean_anom_deg,
            mean_motion,
            revolution_number: 1,
            ephemeris_type: 0,
        };
        Sat::from_elements(&e)
    }

    /// TEME position (km) and velocity (km/s) at a unix time.
    fn teme(&self, unix: f64) -> Option<([f64; 3], [f64; 3])> {
        if !unix.is_finite() {
            return None;
        }
        let p = self
            .k
            .propagate(MinutesSinceEpoch((unix - self.epoch_unix) / 60.0))
            .ok()?;
        if p.position
            .iter()
            .chain(p.velocity.iter())
            .all(|v| v.is_finite())
        {
            Some((p.position, p.velocity))
        } else {
            None
        }
    }
}

/// Read every two- or three-line element set in a text; bad sets are skipped. Newest per NORAD number wins.
pub fn parse_tles(text: &str) -> Vec<Sat> {
    let lines: Vec<&str> = text.lines().map(|l| l.trim_end()).collect();
    let mut out: Vec<(f64, Sat)> = Vec::new();
    let mut index: std::collections::HashMap<u64, usize> = std::collections::HashMap::new();
    let mut i = 0;
    while i + 1 < lines.len() && out.len() < MAX_SATS {
        let (a, b) = (lines[i].trim_start(), lines[i + 1].trim_start());
        if a.starts_with("1 ") && b.starts_with("2 ") {
            let name = if i > 0 {
                let p = lines[i - 1].trim();
                let p = p.strip_prefix("0 ").unwrap_or(p);
                (!p.is_empty() && !p.starts_with("1 ") && !p.starts_with("2 "))
                    .then(|| p.to_owned())
            } else {
                None
            };
            let sat = Elements::from_tle(name, a.as_bytes(), b.as_bytes())
                .ok()
                .and_then(|e| Sat::from_elements(&e));
            if let Some(s) = sat {
                match index.get(&s.norad) {
                    Some(&k) if out[k].0 < s.epoch_unix => out[k] = (s.epoch_unix, s),
                    Some(_) => {}
                    None => {
                        index.insert(s.norad, out.len());
                        out.push((s.epoch_unix, s));
                    }
                }
            }
            i += 2;
        } else {
            i += 1;
        }
    }
    out.into_iter().map(|(_, s)| s).collect()
}

/// A place on the ground (WGS84).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Observer {
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub alt_km: f64,
}

impl Observer {
    fn ecef(&self) -> [f64; 3] {
        let a = 6378.137;
        let f = 1.0 / 298.257_223_563;
        let e2 = f * (2.0 - f);
        let (la, lo) = (self.lat_deg.to_radians(), self.lon_deg.to_radians());
        let n = a / (1.0 - e2 * la.sin() * la.sin()).sqrt();
        [
            (n + self.alt_km) * la.cos() * lo.cos(),
            (n + self.alt_km) * la.cos() * lo.sin(),
            (n * (1.0 - e2) + self.alt_km) * la.sin(),
        ]
    }
}

/// Greenwich mean sidereal time, radians, at a unix time.
pub fn gmst(unix: f64) -> f64 {
    let jd = unix / 86400.0 + 2_440_587.5;
    let t = (jd - 2_451_545.0) / 36525.0;
    let s = 67310.54841 + (876_600.0 * 3600.0 + 8_640_184.812_866) * t + 0.093_104 * t * t
        - 6.2e-6 * t * t * t;
    (s.rem_euclid(86400.0) / 240.0).to_radians()
}

/// Where a satellite is seen from an observer.
#[derive(Clone, Copy, Debug, Default)]
pub struct Look {
    pub el_deg: f64,
    pub az_deg: f64,
    pub range_km: f64,
    /// Positive while the satellite moves away.
    pub range_rate_kms: f64,
}

pub fn look_at(s: &Sat, o: &Observer, unix: f64) -> Option<Look> {
    let (r, v) = s.teme(unix)?;
    let g = gmst(unix);
    let (c, sn) = (g.cos(), g.sin());
    let re = [c * r[0] + sn * r[1], -sn * r[0] + c * r[1], r[2]];
    let vr = [c * v[0] + sn * v[1], -sn * v[0] + c * v[1], v[2]];
    let ve = [vr[0] + OMEGA_E * re[1], vr[1] - OMEGA_E * re[0], vr[2]];
    let oe = o.ecef();
    let rho = [re[0] - oe[0], re[1] - oe[1], re[2] - oe[2]];
    let range = (rho[0] * rho[0] + rho[1] * rho[1] + rho[2] * rho[2]).sqrt();
    if !(range > 0.0) {
        return None;
    }
    let (la, lo) = (o.lat_deg.to_radians(), o.lon_deg.to_radians());
    let up = [la.cos() * lo.cos(), la.cos() * lo.sin(), la.sin()];
    let east = [-lo.sin(), lo.cos(), 0.0];
    let north = [-la.sin() * lo.cos(), -la.sin() * lo.sin(), la.cos()];
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let el = (dot(rho, up) / range).clamp(-1.0, 1.0).asin().to_degrees();
    let az = dot(rho, east)
        .atan2(dot(rho, north))
        .to_degrees()
        .rem_euclid(360.0);
    Some(Look {
        el_deg: el,
        az_deg: az,
        range_km: range,
        range_rate_kms: dot(rho, ve) / range,
    })
}

/// One measured point of a carrier's track: unix time and frequency (Hz, any reference).
#[derive(Clone, Copy, Debug)]
pub struct DopplerSample {
    pub t: f64,
    pub hz: f64,
}

#[derive(Clone, Debug)]
pub struct IdOptions {
    /// The carrier's nominal frequency, Hz.
    pub ref_hz: f64,
    pub min_el_deg: f64,
    /// Fit a constant offset (transmitter and radio error unknown).
    pub fit_offset: bool,
    pub max_offset_hz: f64,
    /// A candidate fits when its rms error is under this.
    pub good_rms_hz: f64,
    pub max_results: usize,
}

impl Default for IdOptions {
    fn default() -> Self {
        IdOptions {
            ref_hz: 0.0,
            min_el_deg: 0.0,
            fit_offset: true,
            max_offset_hz: 20e3,
            good_rms_hz: 60.0,
            max_results: 10,
        }
    }
}

/// The Doppler shift (Hz) a carrier at `opt.ref_hz` shows; None when the satellite is under `opt.min_el_deg`.
pub fn predict_doppler(s: &Sat, o: &Observer, unix: f64, opt: &IdOptions) -> Option<(f64, f64)> {
    let l = look_at(s, o, unix)?;
    if l.el_deg < opt.min_el_deg {
        return None;
    }
    Some((-opt.ref_hz * l.range_rate_kms / C_KMS, l.el_deg))
}

#[derive(Clone, Debug)]
pub struct IdMatch {
    pub name: String,
    pub norad: u64,
    pub rms_hz: f64,
    pub offset_hz: f64,
    pub peak_el_deg: f64,
}

#[derive(Clone, Debug, Default)]
pub struct IdResult {
    pub ok: bool,
    pub confident: bool,
    pub ambiguous: bool,
    pub why: String,
    pub considered: usize,
    /// Rms spread of the measured curve around its mean, Hz.
    pub curve_hz: f64,
    pub ranked: Vec<IdMatch>,
}

/// The satellites whose predicted Doppler curve fits the measured track, best first.
pub fn identify(sats: &[Sat], o: &Observer, track: &[DopplerSample], opt: &IdOptions) -> IdResult {
    let mut r = IdResult::default();
    let track: Vec<DopplerSample> = track
        .iter()
        .copied()
        .filter(|s| s.t.is_finite() && s.hz.is_finite())
        .collect();
    if track.len() < 6 {
        r.why = "Too few points on the track.".into();
        return r;
    }
    if !(opt.ref_hz > 0.0) {
        r.why = "No frequency given.".into();
        return r;
    }
    // at most 48 points, evenly over the track: enough for the shape, and bounds the work over thousands of satellites
    let step = (track.len() / 48).max(1);
    let s: Vec<DopplerSample> = track.iter().step_by(step).copied().collect();
    let n = s.len() as f64;
    let mean = s.iter().map(|x| x.hz).sum::<f64>() / n;
    r.curve_hz = (s.iter().map(|x| (x.hz - mean).powi(2)).sum::<f64>() / n).sqrt();
    let mut all = Vec::new();
    let mut pred = vec![0.0; s.len()];
    'sat: for sat in sats {
        let mut peak: f64 = -90.0;
        let mut off = 0.0;
        for (i, x) in s.iter().enumerate() {
            let Some((hz, el)) = predict_doppler(sat, o, x.t, opt) else {
                continue 'sat;
            };
            pred[i] = hz;
            peak = peak.max(el);
            off += x.hz - hz;
        }
        r.considered += 1;
        let off = if opt.fit_offset { off / n } else { 0.0 };
        if off.abs() > opt.max_offset_hz {
            continue;
        }
        let e: f64 = s
            .iter()
            .zip(&pred)
            .map(|(x, p)| (x.hz - p - off).powi(2))
            .sum();
        all.push(IdMatch {
            name: sat.name.clone(),
            norad: sat.norad,
            rms_hz: (e / n).sqrt(),
            offset_hz: off,
            peak_el_deg: peak,
        });
    }
    all.sort_by(|a, b| a.rms_hz.total_cmp(&b.rms_hz));
    if all.is_empty() {
        r.why =
            "No satellite with known elements was above the horizon for the whole track.".into();
        return r;
    }
    all.truncate(opt.max_results.max(1));
    r.ranked = all;
    let best = r.ranked[0].rms_hz;
    if best > opt.good_rms_hz {
        r.why = "No candidate fits the measured curve.".into();
        return r;
    }
    if r.curve_hz < 3.0 * best.max(1.0) {
        r.why = "The track has too little Doppler to tell satellites apart.".into();
        return r;
    }
    r.ok = true;
    if r.ranked.len() < 2 {
        r.confident = true;
        return r;
    }
    let next = r.ranked[1].rms_hz;
    if next > 3.0 * best.max(3.0) {
        r.confident = true;
    } else if next < 1.5 * best.max(3.0) {
        r.ambiguous = true;
    }
    r
}
