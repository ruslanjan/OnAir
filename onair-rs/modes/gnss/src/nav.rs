// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GPS LNAV navigation message (IS-GPS-200 section 20.3): word parity,
//! subframes 1 to 3 (clock and ephemeris), subframe 4 page 18 (ionosphere and
//! UTC), the satellite orbit and clock, and the atmosphere models.

/// The value of pi that IS-GPS-200 fixes for the orbit computations.
#[allow(clippy::approx_constant)]
pub const GPS_PI: f64 = 3.141_592_653_589_8;
/// WGS 84 earth's gravitational constant, m^3/s^2.
pub const MU: f64 = 3.986_005e14;
/// WGS 84 earth rotation rate, rad/s.
pub const OMEGA_E: f64 = 7.292_115_146_7e-5;
/// Speed of light, m/s.
pub const C: f64 = 299_792_458.0;
/// Relativistic clock correction constant F, s/m^0.5.
pub const F_REL: f64 = -4.442_807_633e-10;
/// GPS L1 carrier, Hz.
pub const L1_HZ: f64 = 1_575.42e6;
/// C/A chip rate, chips/s.
pub const CHIP_RATE: f64 = 1.023e6;
/// Seconds in a GPS week.
pub const WEEK_S: f64 = 604_800.0;
/// The LNAV preamble (TLM word bits 1-8).
pub const PREAMBLE: u32 = 0x8B;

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

/// The clock and ephemeris of one satellite (subframes 1 to 3), in SI units
/// and radians.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Ephemeris {
    pub prn: u8,
    /// Week number as broadcast (10 bits).
    pub week10: u16,
    pub ura: u8,
    pub health: u8,
    pub iodc: u16,
    pub iode: u8,
    pub tgd: f64,
    pub toc: f64,
    pub af0: f64,
    pub af1: f64,
    pub af2: f64,
    pub crs: f64,
    pub dn: f64,
    pub m0: f64,
    pub cuc: f64,
    pub e: f64,
    pub cus: f64,
    pub sqrt_a: f64,
    pub toe: f64,
    pub cic: f64,
    pub omega0: f64,
    pub cis: f64,
    pub i0: f64,
    pub crc: f64,
    pub omega: f64,
    pub omega_dot: f64,
    pub idot: f64,
    pub fit_interval: bool,
}

/// Kepler's equation M = E - e sin E, by Newton steps.
fn eccentric_anomaly(m: f64, e: f64) -> f64 {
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
    fn position_e(&self, t: f64) -> ([f64; 3], f64) {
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

/// Klobuchar ionosphere coefficients (subframe 4 page 18).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Iono {
    pub alpha: [f64; 4],
    pub beta: [f64; 4],
}

/// GPS to UTC parameters (subframe 4 page 18).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Utc {
    pub a0: f64,
    pub a1: f64,
    pub tot: f64,
    pub wnt: u8,
    pub dt_ls: i8,
    pub wn_lsf: u8,
    pub dn: u8,
    pub dt_lsf: i8,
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

const WGS_A: f64 = 6_378_137.0;
const WGS_F: f64 = 1.0 / 298.257_223_563;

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

// ------------------------------------------------------------------ parity

/// Parity masks over d1..d24 (bit 23 = d1) for D25..D30, and whether each
/// starts from D29* (true) or D30* (false): IS-GPS-200 Table 20-XIV.
const PARITY: [(u32, bool); 6] = [
    (
        mask(&[1, 2, 3, 5, 6, 10, 11, 12, 13, 14, 17, 18, 20, 23]),
        true,
    ),
    (
        mask(&[2, 3, 4, 6, 7, 11, 12, 13, 14, 15, 18, 19, 21, 24]),
        false,
    ),
    (
        mask(&[1, 3, 4, 5, 7, 8, 12, 13, 14, 15, 16, 19, 20, 22]),
        true,
    ),
    (
        mask(&[2, 4, 5, 6, 8, 9, 13, 14, 15, 16, 17, 20, 21, 23]),
        false,
    ),
    (
        mask(&[1, 3, 5, 6, 7, 9, 10, 14, 15, 16, 17, 18, 21, 22, 24]),
        false,
    ),
    (mask(&[3, 5, 6, 8, 9, 10, 11, 13, 15, 19, 22, 23, 24]), true),
];

const fn mask(bits: &[u32]) -> u32 {
    let mut m = 0;
    let mut i = 0;
    while i < bits.len() {
        m |= 1 << (24 - bits[i]);
        i += 1;
    }
    m
}

/// The six parity bits (D25 in bit 5 .. D30 in bit 0) of 24 source data bits.
fn parity_of(d: u32, d29: bool, d30: bool) -> u32 {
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

/// One subframe: the ten 24 bit data words (parity removed, polarity fixed).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Subframe {
    pub words: [u32; 10],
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

    fn split_u(&self, a: usize, la: usize, b: usize, lb: usize) -> u64 {
        (u64::from(self.bits(a, la)) << lb) | u64::from(self.bits(b, lb))
    }

    fn split_s(&self, a: usize, la: usize, b: usize, lb: usize) -> i64 {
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

/// Encode ten 24 bit data words into 300 transmitted bits. The two
/// non-information bits of words 2 and 10 are chosen so that they end in 00,
/// so every subframe starts with D29* = D30* = 0.
pub fn encode_subframe(words: &[u32; 10]) -> [u8; 300] {
    let mut out = [0u8; 300];
    let (mut p29, mut p30) = (false, false);
    for (w, &word) in words.iter().enumerate() {
        let mut d = word & 0xFF_FFFF;
        if w == 1 || w == 9 {
            for t in 0..4 {
                d = (d & !3) | t;
                if parity_of(d, p29, p30) & 3 == 0 {
                    break;
                }
            }
        }
        let par = parity_of(d, p29, p30);
        let tx = if p30 { d ^ 0xFF_FFFF } else { d };
        let raw = (tx << 6) | par;
        for i in 0..30 {
            out[30 * w + i] = ((raw >> (29 - i)) & 1) as u8;
        }
        p29 = par & 2 != 0;
        p30 = par & 1 != 0;
    }
    out
}

/// Write `len` bits of `v` at bit `first` (1 based, data positions only).
pub fn put_bits(words: &mut [u32; 10], first: usize, len: usize, v: u64) {
    for k in 0..len {
        let p = first + k - 1;
        let (w, off) = (p / 30, p % 30);
        if w >= 10 || off >= 24 {
            continue;
        }
        let bit = ((v >> (len - 1 - k)) & 1) as u32;
        let m = 1u32 << (23 - off);
        if bit == 1 {
            words[w] |= m;
        } else {
            words[w] &= !m;
        }
    }
}

fn put_split(words: &mut [u32; 10], a: usize, la: usize, b: usize, lb: usize, v: u64) {
    put_bits(words, a, la, v >> lb);
    put_bits(words, b, lb, v & ((1 << lb) - 1));
}

/// Quantise a signed field (two's complement of `bits`).
fn qs(v: f64, lsb: f64, bits: u32) -> u64 {
    let hi = (1i64 << (bits - 1)) - 1;
    let q = ((v / lsb).round() as i64).clamp(-hi - 1, hi);
    (q as u64) & ((1u64 << bits) - 1)
}

fn qu(v: f64, lsb: f64, bits: u32) -> u64 {
    let hi = (1i64 << bits) - 1;
    ((v / lsb).round() as i64).clamp(0, hi) as u64
}

#[allow(non_snake_case)]
fn P2(n: i32) -> f64 {
    2f64.powi(n)
}

/// TLM and HOW words for subframe `id` whose next subframe starts at TOW count `tow_next`.
pub fn tlm_how(words: &mut [u32; 10], id: u8, tow_next: u32) {
    words[0] = PREAMBLE << 16;
    words[1] = ((tow_next & 0x1_FFFF) << 7) | (u32::from(id & 7) << 2);
}

/// Subframes 1, 2 and 3 for an ephemeris (TLM and HOW left zero).
pub fn encode_ephemeris(e: &Ephemeris) -> [[u32; 10]; 3] {
    let sc = 1.0 / GPS_PI;
    let mut s1 = [0u32; 10];
    put_bits(&mut s1, 61, 10, u64::from(e.week10 & 0x3FF));
    put_bits(&mut s1, 71, 2, 1);
    put_bits(&mut s1, 73, 4, u64::from(e.ura & 15));
    put_bits(&mut s1, 77, 6, u64::from(e.health & 63));
    put_bits(&mut s1, 83, 2, u64::from(e.iodc >> 8));
    put_bits(&mut s1, 197, 8, qs(e.tgd, P2(-31), 8));
    put_bits(&mut s1, 211, 8, u64::from(e.iodc & 0xFF));
    put_bits(&mut s1, 219, 16, qu(e.toc, 16.0, 16));
    put_bits(&mut s1, 241, 8, qs(e.af2, P2(-55), 8));
    put_bits(&mut s1, 249, 16, qs(e.af1, P2(-43), 16));
    put_bits(&mut s1, 271, 22, qs(e.af0, P2(-31), 22));

    let mut s2 = [0u32; 10];
    put_bits(&mut s2, 61, 8, u64::from(e.iode));
    put_bits(&mut s2, 69, 16, qs(e.crs, P2(-5), 16));
    put_bits(&mut s2, 91, 16, qs(e.dn * sc, P2(-43), 16));
    put_split(&mut s2, 107, 8, 121, 24, qs(e.m0 * sc, P2(-31), 32));
    put_bits(&mut s2, 151, 16, qs(e.cuc, P2(-29), 16));
    put_split(&mut s2, 167, 8, 181, 24, qu(e.e, P2(-33), 32));
    put_bits(&mut s2, 211, 16, qs(e.cus, P2(-29), 16));
    put_split(&mut s2, 227, 8, 241, 24, qu(e.sqrt_a, P2(-19), 32));
    put_bits(&mut s2, 271, 16, qu(e.toe, 16.0, 16));
    put_bits(&mut s2, 287, 1, u64::from(e.fit_interval));

    let mut s3 = [0u32; 10];
    put_bits(&mut s3, 61, 16, qs(e.cic, P2(-29), 16));
    put_split(&mut s3, 77, 8, 91, 24, qs(e.omega0 * sc, P2(-31), 32));
    put_bits(&mut s3, 121, 16, qs(e.cis, P2(-29), 16));
    put_split(&mut s3, 137, 8, 151, 24, qs(e.i0 * sc, P2(-31), 32));
    put_bits(&mut s3, 181, 16, qs(e.crc, P2(-5), 16));
    put_split(&mut s3, 197, 8, 211, 24, qs(e.omega * sc, P2(-31), 32));
    put_bits(&mut s3, 241, 24, qs(e.omega_dot * sc, P2(-43), 24));
    put_bits(&mut s3, 271, 8, u64::from(e.iode));
    put_bits(&mut s3, 279, 14, qs(e.idot * sc, P2(-43), 14));
    [s1, s2, s3]
}

/// Subframe 4 page 18 (ionosphere and UTC), TLM and HOW left zero.
pub fn encode_page18(io: &Iono, u: &Utc) -> [u32; 10] {
    let mut w = [0u32; 10];
    put_bits(&mut w, 61, 2, 1);
    put_bits(&mut w, 63, 6, 56);
    put_bits(&mut w, 69, 8, qs(io.alpha[0], P2(-30), 8));
    put_bits(&mut w, 77, 8, qs(io.alpha[1], P2(-27), 8));
    put_bits(&mut w, 91, 8, qs(io.alpha[2], P2(-24), 8));
    put_bits(&mut w, 99, 8, qs(io.alpha[3], P2(-24), 8));
    put_bits(&mut w, 107, 8, qs(io.beta[0], P2(11), 8));
    put_bits(&mut w, 121, 8, qs(io.beta[1], P2(14), 8));
    put_bits(&mut w, 129, 8, qs(io.beta[2], P2(16), 8));
    put_bits(&mut w, 137, 8, qs(io.beta[3], P2(16), 8));
    put_bits(&mut w, 151, 24, qs(u.a1, P2(-50), 24));
    put_split(&mut w, 181, 24, 211, 8, qs(u.a0, P2(-30), 32));
    put_bits(&mut w, 219, 8, qu(u.tot, 4096.0, 8));
    put_bits(&mut w, 227, 8, u64::from(u.wnt));
    put_bits(&mut w, 241, 8, (u.dt_ls as u8).into());
    put_bits(&mut w, 249, 8, u64::from(u.wn_lsf));
    put_bits(&mut w, 257, 8, u64::from(u.dn));
    put_bits(&mut w, 271, 8, (u.dt_lsf as u8).into());
    w
}

/// Subframe 4 / 5 page ID (data ID 2 bits, SV ID 6 bits), or None for subframes 1 to 3.
pub fn page_sv_id(sf: &Subframe) -> Option<u8> {
    (sf.id() >= 4).then(|| sf.bits(63, 6) as u8)
}

/// Read subframe 4 page 18.
pub fn decode_page18(sf: &Subframe) -> Option<(Iono, Utc)> {
    if sf.id() != 4 || page_sv_id(sf) != Some(56) {
        return None;
    }
    let s = |a, l| sf.sbits(a, l) as f64;
    let io = Iono {
        alpha: [
            s(69, 8) * P2(-30),
            s(77, 8) * P2(-27),
            s(91, 8) * P2(-24),
            s(99, 8) * P2(-24),
        ],
        beta: [
            s(107, 8) * P2(11),
            s(121, 8) * P2(14),
            s(129, 8) * P2(16),
            s(137, 8) * P2(16),
        ],
    };
    let u = Utc {
        a1: s(151, 24) * P2(-50),
        a0: sf.split_s(181, 24, 211, 8) as f64 * P2(-30),
        tot: f64::from(sf.bits(219, 8)) * 4096.0,
        wnt: sf.bits(227, 8) as u8,
        dt_ls: sf.sbits(241, 8) as i8,
        wn_lsf: sf.bits(249, 8) as u8,
        dn: sf.bits(257, 8) as u8,
        dt_lsf: sf.sbits(271, 8) as i8,
    };
    Some((io, u))
}

/// Builds an ephemeris from subframes 1, 2 and 3 of one issue.
#[derive(Clone, Debug, Default)]
pub struct EphAssembler {
    sf: [Option<Subframe>; 3],
}

impl EphAssembler {
    /// Add a subframe; returns a new ephemeris when 1, 2 and 3 agree on the issue.
    pub fn push(&mut self, prn: u8, sf: &Subframe) -> Option<Ephemeris> {
        let id = usize::from(sf.id());
        if !(1..=3).contains(&id) {
            return None;
        }
        self.sf[id - 1] = Some(*sf);
        let (s1, s2, s3) = (self.sf[0]?, self.sf[1]?, self.sf[2]?);
        let iodc = (s1.bits(83, 2) << 8 | s1.bits(211, 8)) as u16;
        let iode2 = s2.bits(61, 8) as u8;
        let iode3 = s3.bits(271, 8) as u8;
        if iode2 != iode3 || (iodc & 0xFF) as u8 != iode2 {
            return None;
        }
        let e = ephemeris_from(prn, &s1, &s2, &s3);
        self.sf = [None; 3];
        Some(e)
    }
}

fn ephemeris_from(prn: u8, s1: &Subframe, s2: &Subframe, s3: &Subframe) -> Ephemeris {
    let pi = GPS_PI;
    Ephemeris {
        prn,
        week10: s1.bits(61, 10) as u16,
        ura: s1.bits(73, 4) as u8,
        health: s1.bits(77, 6) as u8,
        iodc: (s1.bits(83, 2) << 8 | s1.bits(211, 8)) as u16,
        iode: s2.bits(61, 8) as u8,
        tgd: s1.sbits(197, 8) as f64 * P2(-31),
        toc: f64::from(s1.bits(219, 16)) * 16.0,
        af2: s1.sbits(241, 8) as f64 * P2(-55),
        af1: s1.sbits(249, 16) as f64 * P2(-43),
        af0: s1.sbits(271, 22) as f64 * P2(-31),
        crs: s2.sbits(69, 16) as f64 * P2(-5),
        dn: s2.sbits(91, 16) as f64 * P2(-43) * pi,
        m0: s2.split_s(107, 8, 121, 24) as f64 * P2(-31) * pi,
        cuc: s2.sbits(151, 16) as f64 * P2(-29),
        e: s2.split_u(167, 8, 181, 24) as f64 * P2(-33),
        cus: s2.sbits(211, 16) as f64 * P2(-29),
        sqrt_a: s2.split_u(227, 8, 241, 24) as f64 * P2(-19),
        toe: f64::from(s2.bits(271, 16)) * 16.0,
        fit_interval: s2.bits(287, 1) == 1,
        cic: s3.sbits(61, 16) as f64 * P2(-29),
        omega0: s3.split_s(77, 8, 91, 24) as f64 * P2(-31) * pi,
        cis: s3.sbits(121, 16) as f64 * P2(-29),
        i0: s3.split_s(137, 8, 151, 24) as f64 * P2(-31) * pi,
        crc: s3.sbits(181, 16) as f64 * P2(-5),
        omega: s3.split_s(197, 8, 211, 24) as f64 * P2(-31) * pi,
        omega_dot: s3.sbits(241, 24) as f64 * P2(-43) * pi,
        idot: s3.sbits(279, 14) as f64 * P2(-43) * pi,
    }
}

/// Quantise an ephemeris the way the broadcast does (encode then decode), so a
/// generator and a receiver use the same numbers.
pub fn quantise(e: &Ephemeris) -> Ephemeris {
    let w = encode_ephemeris(e);
    let s = |w: [u32; 10]| Subframe { words: w };
    ephemeris_from(e.prn, &s(w[0]), &s(w[1]), &s(w[2]))
}

#[cfg(test)]
mod tests {
    use super::*;

    pub(crate) fn sample_eph() -> Ephemeris {
        Ephemeris {
            prn: 7,
            week10: 400,
            ura: 1,
            health: 0,
            iodc: 0x15A,
            iode: 0x5A,
            tgd: -1.1e-8,
            toc: 201_600.0,
            af0: 1.2e-4,
            af1: -3.4e-12,
            af2: 0.0,
            crs: 41.5,
            dn: 4.5e-9,
            m0: 1.234,
            cuc: 2.1e-6,
            e: 0.0123,
            cus: 7.4e-6,
            sqrt_a: 5153.65,
            toe: 201_600.0,
            cic: -1.1e-7,
            omega0: -2.5,
            cis: 9.0e-8,
            i0: 0.96,
            crc: 230.25,
            omega: 0.75,
            omega_dot: -8.0e-9,
            idot: 2.0e-10,
            fit_interval: false,
        }
    }

    #[test]
    fn subframes_round_trip_with_parity() {
        let e = sample_eph();
        let w = encode_ephemeris(&e);
        let mut asm = EphAssembler::default();
        let mut got = None;
        for (k, words) in w.iter().enumerate() {
            let mut words = *words;
            tlm_how(&mut words, k as u8 + 1, 33_601 + k as u32);
            let bits = encode_subframe(&words);
            let sf = decode_subframe(&bits, false, false).expect("parity");
            assert_eq!(sf.id(), k as u8 + 1);
            assert_eq!(sf.tow_count(), 33_601 + k as u32);
            // one flipped bit breaks a word
            let mut bad = bits;
            bad[100 + k] ^= 1;
            assert!(decode_subframe(&bad, false, false).is_none());
            got = asm.push(e.prn, &sf);
        }
        let d = got.expect("ephemeris");
        assert_eq!(d.iode, e.iode);
        assert_eq!(d.iodc, e.iodc);
        assert_eq!(d.week10, 400);
        assert!((d.sqrt_a - e.sqrt_a).abs() < 1e-5);
        assert!((d.e - e.e).abs() < 1e-9);
        assert!((d.m0 - e.m0).abs() < 1e-8);
        assert!((d.omega0 - e.omega0).abs() < 1e-8);
        assert!((d.omega_dot - e.omega_dot).abs() < 1e-12);
        assert!((d.af0 - e.af0).abs() < 1e-9);
        assert!((d.crc - e.crc).abs() < 0.04);
        // positions agree to a few cm
        let (a, b) = (e.position(203_000.0), d.position(203_000.0));
        let err = ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt();
        assert!(err < 0.5, "{err}");
        let r = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
        assert!((2.6e7..2.7e7).contains(&r));
    }

    #[test]
    fn page18_round_trip() {
        let io = Iono {
            alpha: [1.1176e-8, 7.4506e-9, -5.9605e-8, -5.9605e-8],
            beta: [90112.0, 0.0, -196_608.0, -65536.0],
        };
        let u = Utc {
            a0: 1.8e-9,
            a1: 3.5e-15,
            tot: 405_504.0,
            wnt: 144,
            dt_ls: 18,
            wn_lsf: 137,
            dn: 7,
            dt_lsf: 18,
        };
        let mut w = encode_page18(&io, &u);
        tlm_how(&mut w, 4, 100);
        let sf = decode_subframe(&encode_subframe(&w), false, false).unwrap();
        let (io2, u2) = decode_page18(&sf).unwrap();
        for i in 0..4 {
            assert!((io.alpha[i] - io2.alpha[i]).abs() <= 3e-8);
            assert_eq!(io.beta[i], io2.beta[i]);
        }
        assert_eq!(u2.dt_ls, 18);
        assert_eq!(u2.wnt, 144);
        assert!((u2.a0 - u.a0).abs() < 1e-9);
        let d = klobuchar(&io2, 54.7, 25.3, 120.0, 30.0, 50_000.0);
        assert!(d > 5e-9 && d < 1e-7, "{d}");
    }

    #[test]
    fn coordinates_round_trip() {
        let x = lla_to_ecef(54.687, 25.28, 140.0);
        let (la, lo, h) = ecef_to_lla(&x);
        assert!(
            (la - 54.687).abs() < 1e-9 && (lo - 25.28).abs() < 1e-9 && (h - 140.0).abs() < 1e-3
        );
        let up = lla_to_ecef(54.687, 25.28, 20_000_000.0);
        let (_, el) = az_el(&x, &up);
        assert!(el > 89.9);
        let t = troposphere(54.7, 140.0, 90.0);
        assert!((2.2..2.6).contains(&t), "{t}");
    }
}
