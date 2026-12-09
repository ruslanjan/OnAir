// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// A time difference brought into -half week .. +half week.
pub fn wrap_week(dt: f64) -> f64 {
    if dt > WEEK_S / 2.0 {
        dt - WEEK_S
    } else if dt < -WEEK_S / 2.0 {
        dt + WEEK_S
    } else {
        dt
    }
}

/// Kepler's equation M = E - e sin E, by Newton steps.
pub(super) fn eccentric_anomaly(m: f64, e: f64) -> f64 {
    let mut ek = m;
    for _ in 0..12 {
        let d = (ek - e * ek.sin() - m) / (1.0 - e * ek.cos());
        ek -= d;
        if d.abs() < 1e-14 {
            break;
        }
    }
    ek
}

impl Ephemeris {
    /// True when the values can be used (an orbit near the GPS one).
    pub fn plausible(&self) -> bool {
        let a = self.sqrt_a * self.sqrt_a;
        self.e >= 0.0 && self.e < 0.1 && (2.0e7..3.3e7).contains(&a) && self.health == 0
    }

    /// The satellite clock offset (seconds, L1 C/A user, with the relativistic
    /// term and TGD) at GPS time `t` (seconds of week).
    pub fn clock_offset(&self, t: f64) -> f64 {
        let dt = wrap_week(t - self.toc);
        let (_, ek) = self.position_e(t);
        self.af0 + self.af1 * dt + self.af2 * dt * dt + F_REL * self.e * self.sqrt_a * ek.sin()
            - self.tgd
    }

    /// The clock drift (s/s) at GPS time `t`.
    pub fn clock_drift(&self, t: f64) -> f64 {
        self.af1 + 2.0 * self.af2 * wrap_week(t - self.toc)
    }

    /// ECEF position (m) at GPS time `t`, in the earth-fixed frame of that instant.
    pub fn position(&self, t: f64) -> [f64; 3] {
        self.position_e(t).0
    }

    /// ECEF velocity (m/s) at `t`, by a central difference.
    pub fn velocity(&self, t: f64) -> [f64; 3] {
        let a = self.position(t - 0.05);
        let b = self.position(t + 0.05);
        [
            (b[0] - a[0]) * 10.0,
            (b[1] - a[1]) * 10.0,
            (b[2] - a[2]) * 10.0,
        ]
    }

    /// The IS-GPS-200 Table 20-IV algorithm: the position and the eccentric anomaly.
    pub(super) fn position_e(&self, t: f64) -> ([f64; 3], f64) {
        let a = self.sqrt_a * self.sqrt_a;
        if a <= 0.0 {
            return ([0.0; 3], 0.0);
        }
        let n = (MU / (a * a * a)).sqrt() + self.dn;
        let tk = wrap_week(t - self.toe);
        let mk = self.m0 + n * tk;
        let ek = eccentric_anomaly(mk, self.e);
        let vk = ((1.0 - self.e * self.e).sqrt() * ek.sin()).atan2(ek.cos() - self.e);
        let phi = vk + self.omega;
        let (s2, c2) = (2.0 * phi).sin_cos();
        let uk = phi + self.cus * s2 + self.cuc * c2;
        let rk = a * (1.0 - self.e * ek.cos()) + self.crs * s2 + self.crc * c2;
        let ik = self.i0 + self.idot * tk + self.cis * s2 + self.cic * c2;
        let xp = rk * uk.cos();
        let yp = rk * uk.sin();
        let om = self.omega0 + (self.omega_dot - OMEGA_E) * tk - OMEGA_E * self.toe;
        let (so, co) = om.sin_cos();
        let (si, ci) = ik.sin_cos();
        (
            [xp * co - yp * ci * so, xp * so + yp * ci * co, yp * si],
            ek,
        )
    }
}

/// The Klobuchar L1 ionosphere delay (seconds), IS-GPS-200 Figure 20-4.
pub fn klobuchar(io: &Iono, lat_deg: f64, lon_deg: f64, az_deg: f64, el_deg: f64, tow: f64) -> f64 {
    let e = el_deg / 180.0;
    let phi_u = lat_deg / 180.0;
    let lam_u = lon_deg / 180.0;
    let a = az_deg.to_radians();
    let psi = 0.0137 / (e + 0.11) - 0.022;
    let phi_i = (phi_u + psi * a.cos()).clamp(-0.416, 0.416);
    let lam_i = lam_u + psi * a.sin() / (phi_i * GPS_PI).cos();
    let phi_m = phi_i + 0.064 * ((lam_i - 1.617) * GPS_PI).cos();
    let f = 1.0 + 16.0 * (0.53 - e).powi(3);
    let t = (4.32e4 * lam_i + tow).rem_euclid(86_400.0);
    let (mut amp, mut per, mut p) = (0.0, 0.0, 1.0);
    for i in 0..4 {
        amp += io.alpha[i] * p;
        per += io.beta[i] * p;
        p *= phi_m;
    }
    let amp = amp.max(0.0);
    let per = per.max(72_000.0);
    let x = 2.0 * GPS_PI * (t - 50_400.0) / per;
    let d = if x.abs() < 1.57 {
        f * (5e-9 + amp * (1.0 - x * x / 2.0 + x.powi(4) / 24.0))
    } else {
        f * 5e-9
    };
    if d.is_finite() { d } else { 0.0 }
}

/// The troposphere delay (metres): Saastamoinen with the standard atmosphere
/// (70 % humidity), as the C++ `troposphereDelay`.
pub fn troposphere(lat_deg: f64, h: f64, el_deg: f64) -> f64 {
    if !(-100.0..=1e4).contains(&h) || el_deg <= 0.0 || !lat_deg.is_finite() {
        return 0.0;
    }
    let h = h.max(0.0);
    let lat = lat_deg.to_radians();
    let pres = 1013.25 * (1.0 - 2.2557e-5 * h).powf(5.2568);
    let temp = 15.0 - 6.5e-3 * h + 273.16;
    let e = 6.108 * 0.7 * ((17.15 * temp - 4684.0) / (temp - 38.45)).exp();
    let cz = el_deg.to_radians().sin();
    let trph = 0.002_276_8 * pres / (1.0 - 0.00266 * (2.0 * lat).cos() - 0.00028 * h / 1e3) / cz;
    let trpw = 0.002_277 * (1255.0 / temp + 0.05) * e / cz;
    trph + trpw
}

/// Geodetic latitude, longitude (degrees) and height (m) to ECEF (m).
pub fn lla_to_ecef(lat_deg: f64, lon_deg: f64, h: f64) -> [f64; 3] {
    let (la, lo) = (lat_deg.to_radians(), lon_deg.to_radians());
    let e2 = WGS_F * (2.0 - WGS_F);
    let (sl, cl) = la.sin_cos();
    let n = WGS_A / (1.0 - e2 * sl * sl).sqrt();
    [
        (n + h) * cl * lo.cos(),
        (n + h) * cl * lo.sin(),
        (n * (1.0 - e2) + h) * sl,
    ]
}

/// ECEF (m) to geodetic latitude, longitude (degrees) and height (m).
pub fn ecef_to_lla(x: &[f64; 3]) -> (f64, f64, f64) {
    let e2 = WGS_F * (2.0 - WGS_F);
    let p = (x[0] * x[0] + x[1] * x[1]).sqrt();
    let lon = x[1].atan2(x[0]);
    let mut lat = x[2].atan2(p * (1.0 - e2));
    let mut h = 0.0;
    for _ in 0..8 {
        let sl = lat.sin();
        let n = WGS_A / (1.0 - e2 * sl * sl).sqrt();
        h = if lat.cos().abs() > 1e-9 {
            p / lat.cos() - n
        } else {
            x[2].abs() - n * (1.0 - e2)
        };
        lat = x[2].atan2(p * (1.0 - e2 * n / (n + h)));
    }
    (lat.to_degrees(), lon.to_degrees(), h)
}

/// Azimuth and elevation (degrees) of the point `s` seen from `r` (ECEF).
pub fn az_el(r: &[f64; 3], s: &[f64; 3]) -> (f64, f64) {
    let (lat, lon, _) = ecef_to_lla(r);
    let (la, lo) = (lat.to_radians(), lon.to_radians());
    let d = [s[0] - r[0], s[1] - r[1], s[2] - r[2]];
    let (sl, cl) = la.sin_cos();
    let (so, co) = lo.sin_cos();
    let e = -so * d[0] + co * d[1];
    let n = -sl * co * d[0] - sl * so * d[1] + cl * d[2];
    let u = cl * co * d[0] + cl * so * d[1] + sl * d[2];
    let az = e.atan2(n).to_degrees().rem_euclid(360.0);
    let el = u.atan2((e * e + n * n).sqrt()).to_degrees();
    (az, el)
}

pub(super) const fn mask(bits: &[u32]) -> u32 {
    let mut m = 0;
    let mut i = 0;
    while i < bits.len() {
        m |= 1 << (24 - bits[i]);
        i += 1;
    }
    m
}

/// The six parity bits (D25 in bit 5 .. D30 in bit 0) of 24 source data bits.
pub(super) fn parity_of(d: u32, d29: bool, d30: bool) -> u32 {
    let mut p = 0;
    for (m, from29) in PARITY {
        let lead = if from29 { d29 } else { d30 };
        let bit = ((d & m).count_ones() & 1) ^ u32::from(lead);
        p = (p << 1) | bit;
    }
    p
}

/// Check one received 30 bit word (bit 29 = first bit) after the previous
/// word's last two bits. Returns the 24 source data bits when the parity holds.
pub fn check_word(word: u32, d29: bool, d30: bool) -> Option<u32> {
    let mut data = (word >> 6) & 0xFF_FFFF;
    if d30 {
        data ^= 0xFF_FFFF;
    }
    (parity_of(data, d29, d30) == word & 0x3F).then_some(data)
}

impl Subframe {
    /// Subframe ID (HOW bits 20-22): 1..=5.
    pub fn id(&self) -> u8 {
        ((self.words[1] >> 2) & 7) as u8
    }

    /// The truncated TOW count of the HOW: the start of the next subframe in units of 6 s.
    pub fn tow_count(&self) -> u32 {
        self.words[1] >> 7
    }

    /// The GPS time of week of the start of this subframe, seconds.
    pub fn start_tow(&self) -> f64 {
        (f64::from(self.tow_count()) * 6.0 - 6.0).rem_euclid(WEEK_S)
    }

    /// `len` bits starting at bit `first` (1 based, the numbering of the 300
    /// transmitted bits; only data positions may be named).
    pub fn bits(&self, first: usize, len: usize) -> u32 {
        let mut v = 0u32;
        for k in 0..len {
            let p = first + k - 1;
            let (w, off) = (p / 30, p % 30);
            let b = self
                .words
                .get(w)
                .map_or(0, |x| (x >> (23 - off.min(23))) & 1);
            v = (v << 1) | b;
        }
        v
    }

    /// Signed field of `len` bits.
    pub fn sbits(&self, first: usize, len: usize) -> i64 {
        let v = i64::from(self.bits(first, len));
        if v >> (len - 1) & 1 == 1 {
            v - (1i64 << len)
        } else {
            v
        }
    }

    pub(super) fn split_u(&self, a: usize, la: usize, b: usize, lb: usize) -> u64 {
        (u64::from(self.bits(a, la)) << lb) | u64::from(self.bits(b, lb))
    }

    pub(super) fn split_s(&self, a: usize, la: usize, b: usize, lb: usize) -> i64 {
        let v = self.split_u(a, la, b, lb) as i64;
        let n = la + lb;
        if v >> (n - 1) & 1 == 1 {
            v - (1i64 << n)
        } else {
            v
        }
    }
}

/// Decode 300 received bits (0/1, true polarity) of a subframe. `d29`, `d30`
/// are the last two bits of the word before. All ten words must pass parity
/// and word 1 must start with the preamble.
pub fn decode_subframe(bits: &[u8], d29: bool, d30: bool) -> Option<Subframe> {
    if bits.len() < 300 {
        return None;
    }
    let (mut p29, mut p30) = (d29, d30);
    let mut words = [0u32; 10];
    for (w, out) in words.iter_mut().enumerate() {
        let raw = bits[30 * w..30 * w + 30]
            .iter()
            .fold(0u32, |v, &b| (v << 1) | u32::from(b & 1));
        *out = check_word(raw, p29, p30)?;
        p29 = raw & 2 != 0;
        p30 = raw & 1 != 0;
    }
    let sf = Subframe { words };
    (words[0] >> 16 == PREAMBLE && (1..=5).contains(&sf.id())).then_some(sf)
}
