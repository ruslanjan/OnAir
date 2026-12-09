// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl std::fmt::Debug for Satellite {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Satellite({} {})", self.name, self.norad)
    }
}

fn unix_of(e: &Elements) -> Option<f64> {
    let base = NaiveDate::from_ymd_opt(1970, 1, 1)?.and_hms_opt(0, 0, 0)?;
    Some((e.datetime - base).num_milliseconds() as f64 / 1000.0)
}

impl Satellite {
    pub fn from_elements(e: &Elements) -> Option<Satellite> {
        // WGS-72 and the AFSPC time expressions: the elements are made with
        // them, and the Vallado verification vectors match them.
        let k = Constants::from_elements_afspc_compatibility_mode(e).ok()?;
        let name = e
            .object_name
            .as_deref()
            .map(str::trim)
            .filter(|n| !n.is_empty())
            .map_or_else(|| e.norad_id.to_string(), str::to_owned);
        Some(Satellite {
            name,
            norad: e.norad_id,
            epoch_unix: unix_of(e)?,
            incl_deg: e.inclination,
            mean_motion: e.mean_motion,
            k,
        })
    }

    /// One satellite from two lines and an optional name. None when the
    /// lines are not a TLE (line numbers, checksums, numbers).
    pub fn from_tle(name: Option<&str>, l1: &str, l2: &str) -> Option<Satellite> {
        let (l1, l2) = (l1.trim(), l2.trim());
        if !tle_checksum_ok(l1) || !tle_checksum_ok(l2) {
            return None;
        }
        let e = Elements::from_tle(
            name.map(|n| n.trim().to_owned()),
            l1.as_bytes(),
            l2.as_bytes(),
        )
        .ok()?;
        Satellite::from_elements(&e)
    }

    /// TEME position (km) and velocity (km/s) at a unix time.
    pub fn teme(&self, unix: f64) -> Option<([f64; 3], [f64; 3])> {
        if !unix.is_finite() {
            return None;
        }
        let p = self
            .k
            .propagate(MinutesSinceEpoch((unix - self.epoch_unix) / 60.0))
            .ok()?;
        let r = p.position;
        let ok = r.iter().chain(p.velocity.iter()).all(|v| v.is_finite())
            && (r[0] * r[0] + r[1] * r[1] + r[2] * r[2]).sqrt() > 6378.0;
        ok.then_some((p.position, p.velocity))
    }

    /// Orbital period, minutes.
    pub fn period_min(&self) -> f64 {
        1440.0 / self.mean_motion.max(1e-6)
    }
}

/// The checksum of a TLE line (column 69): digits count, '-' counts 1.
pub fn tle_checksum_ok(l: &str) -> bool {
    let b = l.as_bytes();
    if b.len() < 69 || !b[68].is_ascii_digit() {
        return false;
    }
    let s: u32 = b[..68]
        .iter()
        .map(|&c| match c {
            b'0'..=b'9' => u32::from(c - b'0'),
            b'-' => 1,
            _ => 0,
        })
        .sum();
    s % 10 == u32::from(b[68] - b'0')
}

/// Every two- or three-line set in a text (a Celestrak file or what a user
/// pasted); bad sets are skipped; the newest epoch per NORAD number wins.
pub fn parse_tle_text(text: &str) -> Vec<Satellite> {
    let lines: Vec<&str> = text.lines().map(str::trim).collect();
    let mut out: Vec<Satellite> = Vec::new();
    let mut index = std::collections::HashMap::new();
    let mut i = 0;
    while i + 1 < lines.len() && out.len() < MAX_SATS {
        let (a, b) = (lines[i], lines[i + 1]);
        if a.starts_with("1 ") && b.starts_with("2 ") {
            let name = (i > 0)
                .then(|| lines[i - 1])
                .filter(|p| !p.is_empty() && !p.starts_with("1 ") && !p.starts_with("2 "))
                .map(|p| p.strip_prefix("0 ").unwrap_or(p));
            if let Some(s) = Satellite::from_tle(name, a, b) {
                match index.get(&s.norad) {
                    Some(&k) => {
                        let old: &mut Satellite = &mut out[k];
                        if old.epoch_unix < s.epoch_unix {
                            *old = s;
                        }
                    }
                    None => {
                        index.insert(s.norad, out.len());
                        out.push(s);
                    }
                }
            }
            i += 2;
        } else {
            i += 1;
        }
    }
    out
}

/// Greenwich mean sidereal time (radians) at a unix time.
pub fn gmst(unix: f64) -> f64 {
    let jd = unix / 86400.0 + 2_440_587.5;
    let t = (jd - 2_451_545.0) / 36525.0;
    let s = -6.2e-6 * t * t * t
        + 0.093_104 * t * t
        + (876_600.0 * 3600.0 + 8_640_184.812_866) * t
        + 67_310.548_41;
    let r = (s * DEG / 240.0) % (2.0 * PI);
    if r < 0.0 { r + 2.0 * PI } else { r }
}

fn observer_ecef(o: &Observer) -> ([f64; 3], f64, f64) {
    let e2 = WGS84_F * (2.0 - WGS84_F);
    let (la, lo) = (o.lat_deg * DEG, o.lon_deg * DEG);
    let n = WGS84_A / (1.0 - e2 * la.sin().powi(2)).sqrt();
    (
        [
            (n + o.alt_km) * la.cos() * lo.cos(),
            (n + o.alt_km) * la.cos() * lo.sin(),
            (n * (1.0 - e2) + o.alt_km) * la.sin(),
        ],
        la,
        lo,
    )
}

fn look_from_ecef(o: &Observer, re: [f64; 3], ve: [f64; 3]) -> Option<Look> {
    let (ob, la, lo) = observer_ecef(o);
    let d = [re[0] - ob[0], re[1] - ob[1], re[2] - ob[2]];
    let (sla, cla, slo, clo) = (la.sin(), la.cos(), lo.sin(), lo.cos());
    let east = -slo * d[0] + clo * d[1];
    let north = -sla * clo * d[0] - sla * slo * d[1] + cla * d[2];
    let up = cla * clo * d[0] + cla * slo * d[1] + sla * d[2];
    let rng = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    if rng.is_nan() || rng <= 1e-3 {
        return None;
    }
    let az = east.atan2(north) / DEG;
    Some(Look {
        az_deg: if az < 0.0 { az + 360.0 } else { az },
        el_deg: (up / rng).clamp(-1.0, 1.0).asin() / DEG,
        range_km: rng,
        range_rate_kms: (d[0] * ve[0] + d[1] * ve[1] + d[2] * ve[2]) / rng,
    })
}

fn ecef(s: &Satellite, unix: f64) -> Option<([f64; 3], [f64; 3])> {
    let (r, v) = s.teme(unix)?;
    let th = gmst(unix);
    let (c, sn) = (th.cos(), th.sin());
    let re = [c * r[0] + sn * r[1], -sn * r[0] + c * r[1], r[2]];
    let mut ve = [c * v[0] + sn * v[1], -sn * v[0] + c * v[1], v[2]];
    ve[0] += OMEGA_E * re[1];
    ve[1] -= OMEGA_E * re[0];
    Some((re, ve))
}

/// Look angles of a satellite at a unix time. None when the propagator
/// fails (a decayed orbit, bad elements).
pub fn look_at(s: &Satellite, o: &Observer, unix: f64) -> Option<Look> {
    let (re, ve) = ecef(s, unix)?;
    look_from_ecef(o, re, ve)
}

/// Look angles of a geostationary satellite at `sat_lon_east` degrees.
pub fn geo_look(o: &Observer, sat_lon_east: f64) -> Option<Look> {
    let r = WGS84_A + 35_786.0;
    let lo = sat_lon_east * DEG;
    let mut l = look_from_ecef(o, [r * lo.cos(), r * lo.sin(), 0.0], [0.0; 3])?;
    l.range_rate_kms = 0.0;
    Some(l)
}

/// The received frequency offset (Hz) of a downlink on `freq_hz`.
pub fn doppler_hz(freq_hz: f64, range_rate_kms: f64) -> f64 {
    -freq_hz * range_rate_kms / C_KMS
}

/// The point under the satellite: latitude, longitude (degrees, WGS-84
/// geodetic) and height (km).
pub fn sub_point(s: &Satellite, unix: f64) -> Option<(f64, f64, f64)> {
    let (re, _) = ecef(s, unix)?;
    let (x, y, z) = (re[0], re[1], re[2]);
    let e2 = WGS84_F * (2.0 - WGS84_F);
    let p = x.hypot(y);
    let mut la = z.atan2(p * (1.0 - e2));
    let mut n = WGS84_A;
    for _ in 0..5 {
        n = WGS84_A / (1.0 - e2 * la.sin().powi(2)).sqrt();
        la = (z + e2 * n * la.sin()).atan2(p);
    }
    Some((la / DEG, y.atan2(x) / DEG, p / la.cos() - n))
}

/// Ground radius (km, spherical Earth) of the area from which a satellite
/// at `alt_km` stands at least `min_el_deg` above the horizon.
pub fn footprint_radius_km(alt_km: f64, min_el_deg: f64) -> f64 {
    if alt_km.is_nan() || alt_km <= 0.0 {
        return 0.0;
    }
    let r = crate::locator::EARTH_KM;
    let e = min_el_deg * DEG;
    let c = r / (r + alt_km) * e.cos();
    (r * (c.min(1.0).acos() - e)).max(0.0)
}

/// The ground track from `past_min` before to `future_min` after `unix`,
/// one point per `step_min`; the index of the point at `unix`.
pub fn ground_track(
    s: &Satellite,
    unix: f64,
    past_min: f64,
    future_min: f64,
    step_min: f64,
) -> (Vec<(f64, f64)>, usize) {
    let mut v = Vec::new();
    let mut now = 0;
    if step_min.is_nan() || step_min <= 0.0 {
        return (v, 0);
    }
    let a = (past_min / step_min).floor() as i64;
    let b = (future_min / step_min).ceil() as i64;
    for i in (-a..=b).take(10_000) {
        if let Some((la, lo, _)) = sub_point(s, unix + i as f64 * step_min * 60.0) {
            if i <= 0 {
                now = v.len();
            }
            v.push((la, lo));
        }
    }
    (v, now)
}

impl Pass {
    pub fn duration(&self) -> f64 {
        self.los - self.aos
    }
}

/// The passes that rise above `min_el_deg` between `t0` and `t1` (unix
/// seconds); a pass under way at `t0` starts at `t0`. Edges to about a second.
pub fn find_passes(s: &Satellite, o: &Observer, t0: f64, t1: f64, min_el_deg: f64) -> Vec<Pass> {
    let mut out = Vec::new();
    if t1 <= t0 || !t0.is_finite() || !t1.is_finite() || t1 - t0 > 40.0 * 86400.0 {
        return out;
    }
    let el = |t: f64| look_at(s, o, t).map(|l| l.el_deg - min_el_deg);
    let edge = |mut lo: f64, mut hi: f64| {
        let rise_lo = el(lo).unwrap_or(-999.0) < 0.0;
        while hi - lo > 0.5 {
            let m = 0.5 * (lo + hi);
            if (el(m).unwrap_or(-999.0) < 0.0) == rise_lo {
                lo = m;
            } else {
                hi = m;
            }
        }
        0.5 * (lo + hi)
    };
    // a geostationary or slow orbit takes coarser steps; a low orbit needs ~20 s
    let fine = (s.period_min() * 60.0 / 300.0).clamp(20.0, 600.0);
    let Some(e0) = el(t0) else { return out };
    let mut prev_t = t0;
    let mut cur = Pass::default();
    let mut inside = e0 >= 0.0;
    if inside {
        cur.aos = t0;
    }
    let (mut best_t, mut best_e) = (t0, e0);
    let mut step = fine;
    let mut t = t0;
    loop {
        t = (t + step).min(t1);
        let Some(e) = el(t) else { break };
        step = if !inside && e + min_el_deg < -25.0 && s.period_min() < 225.0 {
            120.0
        } else {
            fine
        };
        if !inside && e >= 0.0 {
            inside = true;
            cur = Pass {
                aos: edge(prev_t, t),
                ..Pass::default()
            };
            best_t = t;
            best_e = e;
        }
        if inside && e > best_e {
            best_e = e;
            best_t = t;
        }
        if inside && (e < 0.0 || t >= t1) {
            cur.los = if e < 0.0 { edge(prev_t, t) } else { t };
            let (mut a, mut b) = ((best_t - fine).max(cur.aos), (best_t + fine).min(cur.los));
            let g = 0.381_966_011_250_105;
            for _ in 0..40 {
                if b - a <= 0.2 {
                    break;
                }
                let (m1, m2) = (a + g * (b - a), b - g * (b - a));
                if el(m1).unwrap_or(-999.0) < el(m2).unwrap_or(-999.0) {
                    a = m1;
                } else {
                    b = m2;
                }
            }
            cur.tca = 0.5 * (a + b);
            let lk = |t| look_at(s, o, t).unwrap_or_default();
            cur.max_el_deg = lk(cur.tca).el_deg;
            cur.aos_az_deg = lk(cur.aos).az_deg;
            cur.los_az_deg = lk(cur.los).az_deg;
            out.push(cur);
            inside = false;
        }
        prev_t = t;
        if t >= t1 || out.len() >= 1000 {
            break;
        }
    }
    out
}

/// Passes from horizon to horizon (`horizon_deg`), kept when they peak at or
/// above `min_peak_deg` (a minimum elevation is a filter on the peak).
pub fn find_passes_peak(
    s: &Satellite,
    o: &Observer,
    t0: f64,
    t1: f64,
    horizon_deg: f64,
    min_peak_deg: f64,
) -> Vec<Pass> {
    find_passes(s, o, t0, t1, horizon_deg)
        .into_iter()
        .filter(|p| p.max_el_deg >= min_peak_deg)
        .collect()
}

/// Age of the elements, days (negative when the epoch is in the future).
pub fn tle_age_days(s: &Satellite, now: f64) -> f64 {
    (now - s.epoch_unix) / 86400.0
}

/// Fresh under 3 days, ageing under 14, stale under 30, expired from 30
/// (or an epoch more than 2 days in the future).
pub fn tle_freshness(age_days: f64) -> TleFresh {
    if !(-2.0..30.0).contains(&age_days) {
        TleFresh::Expired
    } else if age_days < 3.0 {
        TleFresh::Fresh
    } else if age_days < 14.0 {
        TleFresh::Ageing
    } else {
        TleFresh::Stale
    }
}

/// Whether the elements should be fetched again (unix seconds, None never):
/// the last good fetch is `min_interval` old or more, and the last try is at
/// least `retry` ago.
pub fn tle_update_due(
    now: f64,
    last_ok: Option<f64>,
    last_try: Option<f64>,
    min_interval: f64,
    retry: f64,
) -> bool {
    if let Some(ok) = last_ok {
        let age = now - ok;
        if (0.0..min_interval).contains(&age) {
            return false;
        }
    }
    if let Some(tr) = last_try {
        let since = now - tr;
        if (0.0..retry).contains(&since) {
            return false;
        }
    }
    true
}

/// The index of the candidate whose culmination is closest to `armed`'s,
/// within `tol_sec`: new elements move a pass by seconds, not by an orbit.
pub fn match_pass(armed: &Pass, candidates: &[Pass], tol_sec: f64) -> Option<usize> {
    candidates
        .iter()
        .enumerate()
        .filter(|(_, p)| (p.tca - armed.tca).abs() < tol_sec)
        .min_by(|a, b| {
            (a.1.tca - armed.tca)
                .abs()
                .total_cmp(&(b.1.tca - armed.tca).abs())
        })
        .map(|(i, _)| i)
}

impl DopplerFollower {
    pub fn new(nominal_hz: f64, tolerance_hz: f64) -> Self {
        DopplerFollower {
            nominal_hz,
            tolerance_hz: tolerance_hz.max(0.0),
            last: None,
            retunes: 0,
        }
    }

    /// The new frequency when a retune is due, else None.
    pub fn step(&mut self, s: &Satellite, o: &Observer, unix: f64) -> Option<f64> {
        let l = look_at(s, o, unix)?;
        let f = self.nominal_hz + doppler_hz(self.nominal_hz, l.range_rate_kms);
        if self
            .last
            .is_some_and(|p| (p - f).abs() <= self.tolerance_hz)
        {
            return None;
        }
        self.last = Some(f);
        self.retunes += 1;
        Some(f)
    }
}
