// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Antenna calculators: wavelength, wire lengths, cable loss, SWR and
//! return loss, L networks, line transforms, EIRP. Public formulas. Port of
//! `core/src/antd/antd_calc.cpp`.

use super::mom::{C0, ETA0};
use num_complex::Complex64 as C;
use std::f64::consts::PI;

pub fn wavelength(f: f64, vf: f64) -> f64 {
    C0 / f.max(1.0) * vf
}

/// The usual practical lengths (end effect included), metres.
#[derive(Debug, Clone, Copy)]
pub struct WireLengths {
    pub half_dipole: f64,
    pub quarter_vertical: f64,
    pub full_loop: f64,
    pub efhw: f64,
    pub five_eighths: f64,
    pub inverted_v: f64,
}

pub fn wire_lengths(f: f64) -> WireLengths {
    let fm = f.max(1.0) / 1e6;
    WireLengths {
        half_dipole: 142.65 / fm,
        quarter_vertical: 71.3 / fm,
        full_loop: 306.3 / fm,
        efhw: 0.49 * 299.792_458 / fm,
        five_eighths: 0.625 * 0.95 * 299.792_458 / fm,
        inverted_v: 146.0 / fm,
    }
}

/// A cable: matched loss dB/100 m = k1 sqrt(f MHz) + k2 f MHz.
#[derive(Debug, Clone, Copy)]
pub struct Cable {
    pub name: &'static str,
    pub z0: f64,
    pub vf: f64,
    pub k1: f64,
    pub k2: f64,
}

pub const CABLES: &[Cable] = &[
    Cable {
        name: "RG-174",
        z0: 50.0,
        vf: 0.66,
        k1: 2.60,
        k2: 0.035,
    },
    Cable {
        name: "RG-58",
        z0: 50.0,
        vf: 0.66,
        k1: 1.39,
        k2: 0.021,
    },
    Cable {
        name: "RG-8X (mini-8)",
        z0: 50.0,
        vf: 0.78,
        k1: 1.00,
        k2: 0.015,
    },
    Cable {
        name: "H155",
        z0: 50.0,
        vf: 0.79,
        k1: 0.83,
        k2: 0.0038,
    },
    Cable {
        name: "RG-213",
        z0: 50.0,
        vf: 0.66,
        k1: 0.60,
        k2: 0.009,
    },
    Cable {
        name: "LMR-240",
        z0: 50.0,
        vf: 0.84,
        k1: 0.85,
        k2: 0.0,
    },
    Cable {
        name: "LMR-400",
        z0: 50.0,
        vf: 0.85,
        k1: 0.39,
        k2: 0.0012,
    },
    Cable {
        name: "Belden 9913",
        z0: 50.0,
        vf: 0.84,
        k1: 0.41,
        k2: 0.0014,
    },
    Cable {
        name: "Aircell 7",
        z0: 50.0,
        vf: 0.83,
        k1: 0.62,
        k2: 0.0065,
    },
    Cable {
        name: "Ecoflex 10",
        z0: 50.0,
        vf: 0.86,
        k1: 0.38,
        k2: 0.002,
    },
    Cable {
        name: "Ecoflex 15",
        z0: 50.0,
        vf: 0.86,
        k1: 0.27,
        k2: 0.0015,
    },
    Cable {
        name: "LMR-600",
        z0: 50.0,
        vf: 0.87,
        k1: 0.25,
        k2: 0.0011,
    },
    Cable {
        name: "1/2\" Heliax (LDF4-50A)",
        z0: 50.0,
        vf: 0.88,
        k1: 0.19,
        k2: 0.0009,
    },
    Cable {
        name: "7/8\" Heliax (LDF5-50A)",
        z0: 50.0,
        vf: 0.89,
        k1: 0.11,
        k2: 0.0005,
    },
    Cable {
        name: "RG-6 (75 ohm TV)",
        z0: 75.0,
        vf: 0.85,
        k1: 0.60,
        k2: 0.0013,
    },
    Cable {
        name: "300-ohm twin lead",
        z0: 300.0,
        vf: 0.82,
        k1: 0.25,
        k2: 0.003,
    },
    Cable {
        name: "450-ohm window line",
        z0: 450.0,
        vf: 0.91,
        k1: 0.10,
        k2: 0.002,
    },
    Cable {
        name: "600-ohm open wire",
        z0: 600.0,
        vf: 0.97,
        k1: 0.05,
        k2: 0.001,
    },
];

pub fn cable_loss_db(c: &Cable, f: f64, length_m: f64) -> f64 {
    let fm = f.max(0.0) / 1e6;
    (c.k1 * fm.sqrt() + c.k2 * fm) * length_m / 100.0
}

/// Loss of a line with a mismatched load.
#[derive(Debug, Clone, Copy)]
pub struct LineLoss {
    pub matched_db: f64,
    pub total_db: f64,
    pub swr_in: f64,
    pub swr_load: f64,
}

pub fn mismatched_line_loss(matched_db: f64, swr_load: f64) -> LineLoss {
    let md = matched_db.max(0.0);
    let sl = swr_load.max(1.0);
    let a = 10f64.powf(md / 10.0);
    let g = (sl - 1.0) / (sl + 1.0);
    let mut total = 10.0 * ((a * a - g * g) / (a * (1.0 - g * g))).log10();
    if !total.is_finite() {
        total = 99.0;
    }
    let gi = g / a;
    LineLoss {
        matched_db: md,
        total_db: total,
        swr_in: if gi >= 0.999_999 {
            1e6
        } else {
            (1.0 + gi) / (1.0 - gi)
        },
        swr_load: sl,
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Mismatch {
    pub gamma: f64,
    pub swr: f64,
    pub return_loss_db: f64,
    pub mismatch_loss_db: f64,
    pub reflected_pct: f64,
}

fn from_gamma(g: f64) -> Mismatch {
    let g = if g.is_finite() {
        g.clamp(0.0, 1.0)
    } else {
        1.0
    };
    Mismatch {
        gamma: g,
        swr: if g >= 0.999_999 {
            1e6
        } else {
            (1.0 + g) / (1.0 - g)
        },
        return_loss_db: if g > 0.0 { -20.0 * g.log10() } else { 99.0 },
        mismatch_loss_db: if g < 1.0 {
            -10.0 * (1.0 - g * g).log10()
        } else {
            99.0
        },
        reflected_pct: 100.0 * g * g,
    }
}

pub fn from_swr(swr: f64) -> Mismatch {
    let s = swr.max(1.0);
    from_gamma((s - 1.0) / (s + 1.0))
}
pub fn from_z(z: C, z0: f64) -> Mismatch {
    from_gamma(((z - z0) / (z + z0)).norm())
}
pub fn from_return_loss(rl: f64) -> Mismatch {
    from_gamma(10f64.powf(-rl.max(0.0) / 20.0))
}

/// "123 nH" or "45.6 pF".
pub fn reactance_part(x: f64, f: f64) -> String {
    let w = 2.0 * PI * f.max(1.0);
    if x.abs() < 1e-9 {
        return "none".into();
    }
    let g = |v: f64| {
        let s = format!("{v:.3}");
        let s = s.trim_end_matches('0').trim_end_matches('.').to_owned();
        if v >= 100.0 { format!("{v:.0}") } else { s }
    };
    if x > 0.0 {
        let l = x / w;
        if l >= 1e-3 {
            format!("{} mH", g(l * 1e3))
        } else if l >= 1e-6 {
            format!("{} uH", g(l * 1e6))
        } else {
            format!("{} nH", g(l * 1e9))
        }
    } else {
        let c = -1.0 / (w * x);
        if c >= 1e-6 {
            format!("{} uF", g(c * 1e6))
        } else if c >= 1e-9 {
            format!("{} nF", g(c * 1e9))
        } else {
            format!("{} pF", g(c * 1e12))
        }
    }
}

/// An L network that matches a load to a resistive source.
#[derive(Debug, Clone)]
pub struct LMatch {
    pub shunt_at_load: bool,
    pub x_series: f64,
    pub x_shunt: f64,
    pub series: String,
    pub shunt: String,
}

pub fn l_network(zl: C, z0: f64, f: f64) -> Vec<LMatch> {
    let mut out = Vec::new();
    let (r, x) = (zl.re, zl.im);
    if !(r > 0.0) || !(z0 > 0.0) || !x.is_finite() {
        return out;
    }
    if r > z0 {
        let q = (r / z0).sqrt() * (r * r + x * x - z0 * r).max(0.0).sqrt();
        for s in [1.0, -1.0] {
            let b = (x + s * q) / (r * r + x * x);
            if b.abs() < 1e-15 {
                continue;
            }
            out.push(LMatch {
                shunt_at_load: true,
                x_shunt: -1.0 / b,
                x_series: 1.0 / b + x * z0 / r - z0 / (b * r),
                series: String::new(),
                shunt: String::new(),
            });
        }
    } else {
        let q = (r * (z0 - r)).max(0.0).sqrt();
        for s in [1.0, -1.0] {
            let b = s * ((z0 - r) / r).sqrt() / z0;
            out.push(LMatch {
                shunt_at_load: false,
                x_series: s * q - x,
                x_shunt: if b.abs() > 1e-15 { -1.0 / b } else { 1e12 },
                series: String::new(),
                shunt: String::new(),
            });
        }
    }
    for m in &mut out {
        m.series = reactance_part(m.x_series, f);
        m.shunt = if m.x_shunt.abs() >= 1e11 {
            "none".into()
        } else {
            reactance_part(m.x_shunt, f)
        };
    }
    out
}

/// The input impedance of a line of `len` metres ending in `zl`.
pub fn line_transform(zl: C, z0: f64, len: f64, f: f64, vf: f64, loss_db_per_m: f64) -> C {
    let beta = 2.0 * PI * f / (C0 * vf.max(0.01));
    let gl = C::new(loss_db_per_m.max(0.0) / 8.685_889_638, beta) * len;
    let t = super::mom::ctanh(gl);
    z0 * (zl + z0 * t) / (z0 + zl * t)
}

/// A quarter-wave transformer: its impedance and length.
pub fn quarter_wave(r_load: f64, z0: f64, f: f64, vf: f64) -> (f64, f64) {
    ((r_load * z0).max(0.0).sqrt(), wavelength(f, vf) / 4.0)
}

#[derive(Debug, Clone, Copy)]
pub struct Eirp {
    pub eirp_w: f64,
    pub eirp_dbm: f64,
    pub erp_w: f64,
    pub erp_dbm: f64,
}

pub fn eirp(tx_w: f64, loss_db: f64, gain_dbi: f64) -> Eirp {
    let dbm = 10.0 * (tx_w.max(1e-15) * 1000.0).log10() - loss_db + gain_dbi;
    Eirp {
        eirp_dbm: dbm,
        eirp_w: 10f64.powf(dbm / 10.0) / 1000.0,
        erp_dbm: dbm - 2.15,
        erp_w: 10f64.powf((dbm - 2.15) / 10.0) / 1000.0,
    }
}

/// dB(1/m).
pub fn antenna_factor_db(f: f64, gain_dbi: f64, z0: f64) -> f64 {
    let lam = wavelength(f, 1.0);
    let g = 10f64.powf(gain_dbi / 10.0);
    20.0 * ((4.0 * PI * ETA0 / (z0 * g)).sqrt() / lam).log10()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn numbers() {
        assert!((wavelength(299.792_458e6, 1.0) - 1.0).abs() < 1e-12);
        assert!((wire_lengths(14.2e6).half_dipole - 10.0458).abs() < 1e-3);
        let m = from_swr(2.0);
        assert!((m.gamma - 1.0 / 3.0).abs() < 1e-12 && (m.return_loss_db - 9.542).abs() < 1e-3);
        assert!((from_z(C::new(50.0, 0.0), 50.0).swr - 1.0).abs() < 1e-12);
        assert!((from_return_loss(20.0).swr - 1.2222).abs() < 1e-3);
        let rg58 = CABLES.iter().find(|c| c.name == "RG-58").unwrap();
        assert!((cable_loss_db(rg58, 100e6, 100.0) - 15.99).abs() < 0.01);
        let ll = mismatched_line_loss(1.0, 3.0);
        assert!(ll.total_db > 1.0 && ll.swr_in < 3.0);
        // L network: 200 ohm to 50 ohm, both solutions bring the load to 50
        for m in l_network(C::new(200.0, 0.0), 50.0, 14e6) {
            assert!(m.shunt_at_load);
            let zp = 1.0 / (1.0 / C::new(200.0, 0.0) + 1.0 / C::new(0.0, m.x_shunt));
            let z = zp + C::new(0.0, m.x_series);
            assert!((z - 50.0).norm() < 1e-6, "{z}");
        }
        assert!(reactance_part(100.0, 1e6).contains("uH"));
        assert!(reactance_part(-100.0, 1e6).contains("nF"));
        // a quarter-wave line inverts the impedance
        let lam = wavelength(10e6, 1.0);
        let z = line_transform(C::new(100.0, 0.0), 50.0, lam / 4.0, 10e6, 1.0, 0.0);
        assert!((z - 25.0).norm() < 1e-6, "{z}");
        assert!(
            (super::super::mom::ctanh(C::new(0.3, 0.7)) - C::new(0.3, 0.7).tanh()).norm() < 1e-12
        );
        assert!((eirp(100.0, 0.0, 2.15).erp_dbm - 50.0).abs() < 1e-9);
        assert!(antenna_factor_db(100e6, 0.0, 50.0).is_finite());
    }
}
