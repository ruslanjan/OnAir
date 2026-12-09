// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The atmosphere along a radio path, from the ITU-R texts. Port of
//! `core/src/prop/itu_atmos.cpp`:
//!
//! * P.835-7 reference atmosphere,
//! * P.676-13 Annex 1 line-by-line specific attenuation of oxygen and water
//!   vapour, terrestrial and slant paths,
//! * P.838-3 rain specific attenuation,
//! * P.453-14 refractivity and the median effective earth radius factor,
//! * P.530-19 rain on a terrestrial link, P.618-14 rain and scintillation on
//!   an earth-space path, P.839-4 rain height (a latitude fit),
//! * the inverse complementary normal distribution of P.1057.

use crate::tables::{H2O_LINES, O2_LINES};
use std::f64::consts::PI;

const DEG: f64 = PI / 180.0;
const EARTH_KM: f64 = 6371.0;

/// Total pressure (hPa), temperature (K), water vapour density (g/m3).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Atmos {
    pub p_hpa: f64,
    pub t_k: f64,
    pub rho_gm3: f64,
}

/// P.835-7 section 1.1: the mean annual global reference atmosphere at
/// `h_km` above sea level, surface water vapour density `rho0`.
pub fn ref_atmosphere(h_km: f64, rho0: f64) -> Atmos {
    let h = h_km.max(0.0);
    let hp = 6356.766 * h / (6356.766 + h);
    let (t, mut p);
    if hp <= 11.0 {
        t = 288.15 - 6.5 * hp;
        p = 1013.25 * (288.15 / t).powf(-34.1632 / 6.5);
    } else if hp <= 20.0 {
        t = 216.65;
        p = 226.3226 * (-34.1632 * (hp - 11.0) / 216.65).exp();
    } else if hp <= 32.0 {
        t = 216.65 + (hp - 20.0);
        p = 54.74980 * (216.65 / t).powf(34.1632);
    } else if hp <= 47.0 {
        t = 228.65 + 2.8 * (hp - 32.0);
        p = 8.680422 * (228.65 / t).powf(34.1632 / 2.8);
    } else if hp <= 51.0 {
        t = 270.65;
        p = 1.109106 * (-34.1632 * (hp - 47.0) / 270.65).exp();
    } else if hp <= 71.0 {
        t = 270.65 - 2.8 * (hp - 51.0);
        p = 0.6694167 * (270.65 / t).powf(-34.1632 / 2.8);
    } else {
        let hq = hp.min(84.852);
        t = 214.65 - 2.0 * (hq - 71.0);
        p = 0.03956649 * (214.65 / t).powf(-34.1632 / 2.0);
        if hp > 84.852 {
            p *= (-(hp - 84.852) / 6.0).exp();
        }
    }
    let mut rho = rho0 * (-h / 2.0).exp();
    let e = vapour_pressure_hpa(rho, t);
    if p > 0.0 && e / p < 2e-6 {
        rho = 2e-6 * p * 216.7 / t;
    }
    Atmos {
        p_hpa: p,
        t_k: t,
        rho_gm3: rho,
    }
}

/// P.676 eq. (4): water vapour pressure (hPa).
pub fn vapour_pressure_hpa(rho_gm3: f64, t_k: f64) -> f64 {
    rho_gm3 * t_k / 216.7
}

/// P.676-13 Annex 1: oxygen lines and the dry continuum, dB/km.
pub fn gamma_oxygen_db_km(f: f64, p: f64, e: f64, t: f64) -> f64 {
    let th = 300.0 / t;
    let mut n = 0.0;
    for l in &O2_LINES {
        let fi = l[0];
        let s = l[1] * 1e-7 * p * th * th * th * (l[2] * (1.0 - th)).exp();
        let mut df = l[3] * 1e-4 * (p * th.powf(0.8 - l[4]) + 1.1 * e * th);
        df = (df * df + 2.25e-6).sqrt();
        let dl = (l[5] + l[6] * th) * 1e-4 * (p + e) * th.powf(0.8);
        let ff = f / fi
            * ((df - dl * (fi - f)) / ((fi - f).powi(2) + df * df)
                + (df - dl * (fi + f)) / ((fi + f).powi(2) + df * df));
        n += s * ff;
    }
    let d = 5.6e-4 * (p + e) * th.powf(0.8);
    let nd = f
        * p
        * th
        * th
        * (6.14e-5 / (d * (1.0 + (f / d).powi(2)))
            + 1.4e-12 * p * th.powf(1.5) / (1.0 + 1.9e-5 * f.powf(1.5)));
    0.1820 * f * (n + nd)
}

/// P.676-13 Annex 1: water vapour lines, dB/km.
pub fn gamma_water_db_km(f: f64, p: f64, e: f64, t: f64) -> f64 {
    let th = 300.0 / t;
    let mut n = 0.0;
    for l in &H2O_LINES {
        let fi = l[0];
        let s = l[1] * 1e-1 * e * th.powf(3.5) * (l[2] * (1.0 - th)).exp();
        let mut df = l[3] * 1e-4 * (p * th.powf(l[4]) + l[5] * e * th.powf(l[6]));
        df = 0.535 * df + (0.217 * df * df + 2.1316e-12 * fi * fi / th).sqrt();
        let ff = f / fi * (df / ((fi - f).powi(2) + df * df) + df / ((fi + f).powi(2) + df * df));
        n += s * ff;
    }
    0.1820 * f * n
}

/// Total gaseous attenuation, dB/km, from the total pressure (hPa),
/// temperature (K) and water vapour density (g/m3).
pub fn gamma_gas_db_km(f_ghz: f64, p_tot: f64, t_k: f64, rho: f64) -> f64 {
    let e = vapour_pressure_hpa(rho, t_k);
    let p = (p_tot - e).max(0.0);
    gamma_oxygen_db_km(f_ghz, p, e, t_k) + gamma_water_db_km(f_ghz, p, e, t_k)
}

/// Sea level, 15 C, 7.5 g/m3.
pub fn gamma_gas_sea_level(f_ghz: f64) -> f64 {
    gamma_gas_db_km(f_ghz, 1013.25, 288.15, 7.5)
}

/// P.453-14 eq. (1): radio refractivity N.
pub fn refractivity_n(p_tot: f64, t_k: f64, e: f64) -> f64 {
    77.6 / t_k * (p_tot + 4810.0 * e / t_k)
}

/// P.676-13 Annex 1 section 2.2.1: gaseous attenuation from a station at
/// `hs_km` to the top of the atmosphere at an elevation (degrees), with ray
/// bending, through the P.835 reference atmosphere.
pub fn slant_gas_db(f: f64, hs_km: f64, elev_deg: f64, rho0: f64) -> f64 {
    let mut beta = (90.0 - elev_deg.clamp(0.0, 90.0)) * DEG;
    let mut h = hs_km.max(0.0);
    let mut a_tot = 0.0;
    let at = ref_atmosphere(h, rho0);
    let mut n_cur =
        1.0 + 1e-6 * refractivity_n(at.p_hpa, at.t_k, vapour_pressure_hpa(at.rho_gm3, at.t_k));
    let mut i = 1;
    while h < 100.0 && i < 5000 {
        let dlt = 1e-4 * (f64::from(i - 1) / 100.0).exp();
        let r = EARTH_KM + h;
        let cb = beta.cos();
        let a = -r * cb + 0.5 * (4.0 * r * r * cb * cb + 8.0 * r * dlt + 4.0 * dlt * dlt).sqrt();
        let m = ref_atmosphere(h + dlt / 2.0, rho0);
        a_tot += a * gamma_gas_db_km(f, m.p_hpa, m.t_k, m.rho_gm3);
        let ca =
            ((-a * a - 2.0 * r * dlt - dlt * dlt) / (2.0 * a * r + 2.0 * a * dlt)).clamp(-1.0, 1.0);
        let alpha = PI - ca.acos();
        h += dlt;
        let up = ref_atmosphere(h + 1e-4 * (f64::from(i) / 100.0).exp() / 2.0, rho0);
        let n_next =
            1.0 + 1e-6 * refractivity_n(up.p_hpa, up.t_k, vapour_pressure_hpa(up.rho_gm3, up.t_k));
        beta = (n_cur / n_next * alpha.sin()).clamp(-1.0, 1.0).asin();
        n_cur = n_next;
        i += 1;
    }
    a_tot
}

// P.838-3 Tables 1..4 (a, b, c)
const KH: [(f64, f64, f64); 4] = [
    (-5.33980, -0.10008, 1.13098),
    (-0.35351, 1.26970, 0.45400),
    (-0.23789, 0.86036, 0.15354),
    (-0.94158, 0.64552, 0.16817),
];
const KV: [(f64, f64, f64); 4] = [
    (-3.80595, 0.56934, 0.81061),
    (-3.44965, -0.22911, 0.51059),
    (-0.39902, 0.73042, 0.11899),
    (0.50167, 1.07319, 0.27195),
];
const AH: [(f64, f64, f64); 5] = [
    (-0.14318, 1.82442, -0.55187),
    (0.29591, 0.77564, 0.19822),
    (0.32177, 0.63773, 0.13164),
    (-5.37610, -0.96230, 1.47828),
    (16.1721, -3.29980, 3.43990),
];
const AV: [(f64, f64, f64); 5] = [
    (-0.07771, 2.33840, -0.76284),
    (0.56727, 0.95545, 0.54039),
    (-0.20238, 1.14520, 0.26809),
    (-48.2991, 0.791669, 0.116226),
    (48.5833, 0.791459, 0.116479),
];

fn gsum(t: &[(f64, f64, f64)], lf: f64) -> f64 {
    t.iter()
        .map(|&(a, b, c)| {
            let u = (lf - b) / c;
            a * (-u * u).exp()
        })
        .sum()
}

/// P.838-3: k and alpha for a polarisation tilt (degrees from horizontal:
/// 0 horizontal, 90 vertical, 45 circular) and a path elevation.
pub fn rain_coefficients(f_ghz: f64, elev_deg: f64, tau_deg: f64) -> (f64, f64) {
    let lf = f_ghz.clamp(1.0, 1000.0).log10();
    let kh = 10f64.powf(gsum(&KH, lf) - 0.18961 * lf + 0.71147);
    let kv = 10f64.powf(gsum(&KV, lf) - 0.16398 * lf + 0.63297);
    let ah = gsum(&AH, lf) + 0.67849 * lf - 1.95537;
    let av = gsum(&AV, lf) - 0.053739 * lf + 0.83433;
    let c = (elev_deg * DEG).cos();
    let ct = c * c * (2.0 * tau_deg * DEG).cos();
    let k = (kh + kv + (kh - kv) * ct) / 2.0;
    let alpha = (kh * ah + kv * av + (kh * ah - kv * av) * ct) / (2.0 * k);
    (k, alpha)
}

/// Rain specific attenuation gamma = k R^alpha, dB/km (0 below 1 GHz).
pub fn rain_gamma_db_km(f_ghz: f64, rain_mmh: f64, elev_deg: f64, tau_deg: f64) -> f64 {
    if rain_mmh.is_nan() || rain_mmh <= 0.0 || f_ghz.is_nan() || f_ghz < 1.0 {
        return 0.0;
    }
    let (k, a) = rain_coefficients(f_ghz, elev_deg, tau_deg);
    k * rain_mmh.powf(a)
}

/// P.1812-8 eq. (6): k50 = 157 / (157 - dN).
pub fn k50_from_delta_n(dn: f64) -> f64 {
    157.0 / (157.0 - dn.clamp(0.0, 150.0))
}

/// Rain height above sea level (km): a latitude fit of the P.839 map.
pub fn rain_height_km(lat: f64) -> f64 {
    let a = lat.abs();
    (if a <= 23.0 {
        5.0
    } else {
        5.0 - 0.075 * (a - 23.0)
    })
    .max(0.0)
}

/// P.530-19 section 2.4.1: rain attenuation of a terrestrial link exceeded
/// for `p_pct` % of an average year, from R0.01 (mm/h).
pub fn rain_terrestrial_db(f_ghz: f64, d_km: f64, r001: f64, p_pct: f64, tau: f64) -> f64 {
    if r001.is_nan() || r001 <= 0.0 || d_km.is_nan() || d_km <= 0.0 || f_ghz.is_nan() || f_ghz < 1.0
    {
        return 0.0;
    }
    let (k, al) = rain_coefficients(f_ghz, 0.0, tau);
    let g = k * r001.powf(al);
    let (fr, dr, rr) = (f_ghz.max(6.0), d_km.min(30.0), r001.max(3.0));
    let mut r = 1.0
        / (0.477 * dr.powf(0.633) * rr.powf(0.073 * al) * fr.powf(0.123)
            - 10.579 * (1.0 - (-0.024 * dr).exp()));
    if r.is_nan() || r <= 0.0 {
        r = 2.5;
    }
    let a001 = g * d_km * r;
    let c0 = if f_ghz >= 10.0 {
        0.12 + 0.4 * (f_ghz / 10.0).powf(0.8).log10()
    } else {
        0.12
    };
    let c1 = 0.07f64.powf(c0) * 0.12f64.powf(1.0 - c0);
    let c2 = 0.855 * c0 + 0.546 * (1.0 - c0);
    let c3 = 0.139 * c0 + 0.043 * (1.0 - c0);
    let pp = p_pct.clamp(0.001, 1.0);
    a001 * c1 * pp.powf(-(c2 + c3 * pp.log10()))
}

/// P.618-14 section 2.2.1.1: rain attenuation on an earth-space path
/// exceeded for `p_pct` % of an average year (0.001..5 %). `hr_km` < 0:
/// the rain height from the latitude.
#[allow(clippy::too_many_arguments)]
pub fn rain_slant_db(
    f: f64,
    el: f64,
    lat: f64,
    hs: f64,
    r001: f64,
    p_pct: f64,
    tau: f64,
    hr_km: f64,
) -> f64 {
    if r001.is_nan() || r001 <= 0.0 || f.is_nan() || f < 1.0 || el.is_nan() || el <= 0.0 {
        return 0.0;
    }
    let hr = if hr_km >= 0.0 {
        hr_km
    } else {
        rain_height_km(lat)
    };
    if hr - hs <= 0.0 {
        return 0.0;
    }
    let th = el * DEG;
    let re = 8500.0;
    let ls = if el >= 5.0 {
        (hr - hs) / th.sin()
    } else {
        2.0 * (hr - hs) / ((th.sin().powi(2) + 2.0 * (hr - hs) / re).sqrt() + th.sin())
    };
    let lg = ls * th.cos();
    let g = rain_gamma_db_km(f, r001, el, tau);
    let r001f = 1.0 / (1.0 + 0.78 * (lg * g / f).sqrt() - 0.38 * (1.0 - (-2.0 * lg).exp()));
    let zeta = (hr - hs).atan2(lg * r001f) / DEG;
    let lr = if zeta > el {
        lg * r001f / th.cos()
    } else {
        (hr - hs) / th.sin()
    };
    let chi = if lat.abs() < 36.0 {
        36.0 - lat.abs()
    } else {
        0.0
    };
    let v001 = 1.0
        / (1.0
            + th.sin().sqrt()
                * (31.0 * (1.0 - (-(el / (1.0 + chi))).exp()) * (lr * g).sqrt() / (f * f) - 0.45));
    let a001 = g * lr * v001;
    let pp = p_pct.clamp(0.001, 5.0);
    let beta = if pp >= 1.0 || lat.abs() >= 36.0 {
        0.0
    } else if el >= 25.0 {
        -0.005 * (lat.abs() - 36.0)
    } else {
        -0.005 * (lat.abs() - 36.0) + 1.8 - 4.25 * th.sin()
    };
    let ex = -(0.655 + 0.033 * pp.ln() - 0.045 * a001.ln() - beta * (1.0 - pp) * th.sin());
    a001 * (pp / 0.01).powf(ex)
}

/// P.618-14 section 2.4.1: scintillation fade exceeded for `p_pct` %
/// (0.01..50 %), antenna diameter (m), wet refractivity, efficiency.
pub fn scintillation_db(f: f64, el: f64, d_m: f64, p_pct: f64, n_wet: f64, eta: f64) -> f64 {
    if el.is_nan() || el <= 0.0 {
        return 0.0;
    }
    let th = el.max(5.0) * DEG;
    let s = th.sin();
    let sref = 3.6e-3 + 1e-4 * n_wet;
    let l = 2.0 * 1000.0 / ((s * s + 2.35e-4).sqrt() + s);
    let deff = eta.max(0.0).sqrt() * d_m.max(0.01);
    let x = 1.22 * deff * deff * f / l;
    let g2 = 3.86 * (x * x + 1.0).powf(11.0 / 12.0) * (11.0 / 6.0 * (1.0 / x).atan()).sin()
        - 7.08 * x.powf(5.0 / 6.0);
    let gx = if g2 > 0.0 { g2.sqrt() } else { 0.0 };
    let sigma = sref * f.powf(7.0 / 12.0) * gx / s.powf(1.2);
    let lp = p_pct.clamp(0.01, 50.0).log10();
    let ap = -0.061 * lp * lp * lp + 0.072 * lp * lp - 1.71 * lp + 3.0;
    ap * sigma
}

/// P.618-14 section 2.5: A = Agas + sqrt((Arain + Acloud)^2 + Ascint^2).
pub fn total_earth_space_db(gas: f64, rain: f64, cloud: f64, scint: f64) -> f64 {
    gas + ((rain + cloud).powi(2) + scint * scint).sqrt()
}

/// The inverse complementary cumulative normal distribution, 0 < x < 1
/// (I(0.1) = 1.2816).
pub fn inv_q(x: f64) -> f64 {
    if x.is_nan() || x <= 0.0 {
        return 8.0;
    }
    if x >= 1.0 {
        return -8.0;
    }
    if x > 0.5 {
        return -inv_q(1.0 - x);
    }
    let t = (-2.0 * x.ln()).sqrt();
    let xi = ((0.010328 * t + 0.802853) * t + 2.515516698)
        / (((0.001308 * t + 0.189269) * t + 1.432788) * t + 1.0);
    t - xi
}

#[cfg(test)]
#[allow(clippy::excessive_precision)]
mod tests {
    use super::*;

    fn rel(a: f64, b: f64, r: f64) {
        assert!((a - b).abs() <= b.abs() * r, "{a} vs {b}");
    }

    #[test]
    fn p676_against_the_itu_sheet() {
        let (p, e, t) = (1013.25, 9.97288878634056, 288.15);
        let f = [12.0, 20.0, 60.0, 90.0, 130.0];
        let go = [
            8.6982640687735709E-3,
            1.18835504778076E-2,
            14.6234747964861,
            3.8869711072423499E-2,
            4.1509083599522802E-2,
        ];
        let gw = [
            9.5353882202459297E-3,
            9.7047304815111701E-2,
            0.15484184063624701,
            0.341973394422181,
            0.75184470364612899,
        ];
        for i in 0..5 {
            rel(gamma_oxygen_db_km(f[i], p, e, t), go[i], 1e-5);
            rel(gamma_water_db_km(f[i], p, e, t), gw[i], 1e-5);
        }
        assert!((slant_gas_db(28.0, 0.0, 30.0, 7.5) - 0.47081173472870474).abs() < 0.003);
        let z = slant_gas_db(28.0, 0.0, 90.0, 7.5);
        assert!(z < 0.47 && z > 0.47 * 0.45);
    }

    #[test]
    fn atmosphere_and_refraction() {
        let a = ref_atmosphere(0.0, 7.5);
        assert!((a.p_hpa - 1013.25).abs() < 1e-6 && (a.t_k - 288.15).abs() < 1e-9);
        let b = ref_atmosphere(11.019, 7.5);
        assert!((b.t_k - 216.65).abs() < 0.05 && (b.p_hpa - 226.32).abs() < 0.5);
        let n = refractivity_n(a.p_hpa, a.t_k, vapour_pressure_hpa(a.rho_gm3, a.t_k));
        assert!((n - 318.0).abs() < 6.0);
        assert!((k50_from_delta_n(39.25) - 4.0 / 3.0).abs() < 1e-3);
        assert!((inv_q(0.1) - 1.2816).abs() < 0.001);
        assert!(inv_q(0.5).abs() < 0.001);
        assert!((inv_q(0.9) + 1.2816).abs() < 0.001);
    }

    #[test]
    fn p838_and_p618_against_the_itu_sheets() {
        let (k, a) = rain_coefficients(14.25, 0.0, 0.0);
        rel(k, 3.9186742018373702E-2, 1e-6);
        rel(a, 1.1352800825355001, 1e-6);
        let (k, a) = rain_coefficients(14.25, 0.0, 90.0);
        rel(k, 4.3451215355383301E-2, 1e-6);
        rel(a, 1.05905291969976, 1e-6);
        let (k, a) = rain_coefficients(14.25, 31.076991235657001, 0.0);
        rel(k, 3.9754879732931299E-2, 1e-6);
        rel(a, 1.12418042813791, 1e-6);
        rel(
            rain_gamma_db_km(14.25, 26.480519999999999, 31.076991235657001, 0.0),
            1.58130839366869,
            1e-6,
        );
        rel(
            rain_gamma_db_km(14.25, 33.936231999999997, 40.232035996361603, 0.0),
            2.0617321312636201,
            1e-6,
        );
        let cs = [
            (
                51.5,
                3.1382983999999003E-2,
                31.076991235657001,
                2.4527333333333301,
                26.480519999999999,
                1.0,
                0.495317069022985,
            ),
            (
                51.5,
                3.1382983999999003E-2,
                31.076991235657001,
                2.4527333333333301,
                26.480519999999999,
                0.1,
                2.1858474220521602,
            ),
            (
                51.5,
                3.1382983999999003E-2,
                31.076991235657001,
                2.4527333333333301,
                26.480519999999999,
                0.01,
                6.7980722665477398,
            ),
            (
                51.5,
                3.1382983999999003E-2,
                31.076991235657001,
                2.4527333333333301,
                26.480519999999999,
                0.001,
                14.8998224790914,
            ),
            (
                41.9,
                4.6122988010001503E-2,
                40.232035996361603,
                3.0474933333333301,
                33.936231999999997,
                0.01,
                8.2232650085818104,
            ),
            (
                41.9,
                4.6122988010001503E-2,
                40.232035996361603,
                3.0474933333333301,
                33.936231999999997,
                0.001,
                17.6715576625202,
            ),
        ];
        for (lat, hs, el, hr, r, p, want) in cs {
            rel(rain_slant_db(14.25, el, lat, hs, r, p, 0.0, hr), want, 1e-4);
        }
        assert_eq!(rain_terrestrial_db(0.5, 10.0, 42.0, 0.01, 45.0), 0.0);
        let a = rain_terrestrial_db(18.0, 10.0, 42.0, 0.01, 45.0);
        assert!(a > 5.0 && a < 40.0);
        assert!(rain_terrestrial_db(18.0, 10.0, 42.0, 0.001, 45.0) > a);
        assert!(rain_terrestrial_db(18.0, 10.0, 42.0, 0.1, 45.0) < a);
        assert_eq!(rain_gamma_db_km(f64::NAN, 10.0, 0.0, 0.0), 0.0);
    }
}
