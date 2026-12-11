// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// P.1239 eq. (4): the modified dip X = atan(I / sqrt(cos lat)), I at 300 km.
pub fn modip_deg(lat: f64, lon: f64) -> f64 {
    let (i, _) = mag_field(lat, lon, 300.0);
    (i * DEG / (lat * DEG).cos().max(1e-6).sqrt()).atan() / DEG
}

/// The gyrofrequency fH = 2.8 F (gauss), MHz.
pub fn gyro_mhz(lat: f64, lon: f64, h_km: f64) -> f64 {
    2.8 * mag_field(lat, lon, h_km).1
}

/// Monthly median foF2, MHz (R12 limited to 160).
pub fn fo_f2(month: u32, lat: f64, lon: f64, utc: f64, r12: f64) -> f64 {
    ccir(true, month, lat, lon, utc, r12)
}

/// Monthly median M(3000)F2.
pub fn m3000_f2(month: u32, lat: f64, lon: f64, utc: f64, r12: f64) -> f64 {
    ccir(false, month, lat, lon, utc, r12)
}

/// foF2 and M(3000)F2 for the 24 whole UTC hours.
pub fn fo_f2_day(month: u32, lat: f64, lon: f64, r12: f64) -> ([f64; 24], [f64; 24]) {
    let m = month_index(month);
    let x = modip_deg(lat, lon);
    let r = r12.clamp(0.0, 160.0) / 100.0;
    let mut g = [0.0; 76];
    let (mut a0, mut a1, mut b0, mut b1) = ([0.0; 13], [0.0; 13], [0.0; 13], [0.0; 13]);
    geo_functions(lat, lon, x, &QF, &mut g);
    map_coefs(&CCIR[m][..], 13, 76, &g, &mut a0, &mut a1);
    geo_functions(lat, lon, x, &QM, &mut g);
    map_coefs(&CCIR[m][1976..], 9, 49, &g, &mut b0, &mut b1);
    let (mut fo, mut mm) = ([0.0; 24], [0.0; 24]);
    for h in 0..24 {
        let hf = h as f64;
        let (f0, f1) = (time_series(&a0, 13, hf), time_series(&a1, 13, hf));
        let (m0, m1) = (time_series(&b0, 9, hf), time_series(&b1, 9, hf));
        fo[h] = (f0 + (f1 - f0) * r).max(0.5);
        mm[h] = m0 + (m1 - m0) * r;
    }
    (fo, mm)
}

/// P.533 Table 4: latitude of the sub-solar point in the month, degrees.
pub fn subsolar_lat_deg(month: u32) -> f64 {
    const SX: [f64; 12] = [
        -21.2, -12.7, -2.2, 9.7, 18.8, 23.3, 21.6, 14.1, 3.1, -8.4, -18.4, -23.3,
    ];
    SX[month_index(month)]
}

/// P.533 eqs. (34), (35): the solar zenith angle, degrees.
pub fn solar_zenith_deg(lat: f64, lon: f64, month: u32, utc: f64) -> f64 {
    let dl = subsolar_lat_deg(month) * DEG;
    let ph = lat * DEG;
    let eta = (utc / 12.0 - 1.0) * PI + lon * DEG;
    let c = ph.sin() * dl.sin() + ph.cos() * dl.cos() * eta.cos();
    c.clamp(-1.0, 1.0).acos() / DEG
}

/// P.1239-4 section 4: foE, MHz (`phi`: the 12-month smoothed 10.7 cm flux).
pub fn fo_e(month: u32, lat: f64, lon: f64, utc: f64, phi: f64) -> f64 {
    let a = 1.0 + 0.0094 * (phi - 66.0);
    let alat = lat.abs();
    let cl = (lat * DEG).cos();
    let n = (lat - subsolar_lat_deg(month)).abs().min(80.0);
    let mexp = if alat <= 32.0 {
        -1.93 + 1.92 * cl
    } else {
        0.11 - 0.49 * cl
    };
    let b = (n * DEG).cos().powf(mexp);
    let cc = if alat <= 32.0 {
        23.0 + 116.0 * cl
    } else {
        92.0 + 35.0 * cl
    };
    let pexp = if alat <= 12.0 { 1.31 } else { 1.20 };
    let chi = solar_zenith_deg(lat, lon, month, utc);
    let d = if chi <= 73.0 {
        (chi * DEG).cos().powf(pexp)
    } else if chi < 90.0 {
        let dc = 6.27e-13 * (chi - 50.0).powi(8);
        ((chi - dc) * DEG).cos().powf(pexp)
    } else {
        let mut hs = -1.0;
        let mut t = 0.25;
        while t <= 24.0 {
            if solar_zenith_deg(lat, lon, month, (utc - t + 48.0).rem_euclid(24.0)) < 90.0 {
                hs = t;
                break;
            }
            t += 0.25;
        }
        let d2 = 0.072f64.powf(pexp) * (25.2 - 0.28 * chi).exp();
        if hs < 0.0 {
            d2
        } else {
            (0.072f64.powf(pexp) * (-1.4 * hs).exp()).max(d2)
        }
    };
    let f4 = (a * b * cc * d).max(0.004 * (1.0 + 0.021 * phi).powi(2));
    f4.powf(0.25)
}

/// P.1239 Tables 2 and 3: the lower or upper decile factor of foF2.
pub fn fo_f2_decile_factor(upper: bool, month: u32, lat: f64, local_hour: f64, r12: f64) -> f64 {
    let s = season_of(month, lat);
    let ri = if r12 < 50.0 {
        0
    } else if r12 <= 100.0 {
        1
    } else {
        2
    };
    let a = lat.abs().clamp(0.0, 90.0);
    let i0 = (((90.0 - a) / 5.0) as usize).min(18);
    let i1 = (i0 + 1).min(18);
    let t = ((90.0 - a) / 5.0 - i0 as f64).clamp(0.0, 1.0);
    let h = (local_hour.round() as i64).rem_euclid(24) as usize;
    let tb = &FOF2_DECILE[usize::from(upper)][s][ri];
    f64::from(tb[i0][h]) + t * (f64::from(tb[i1][h]) - f64::from(tb[i0][h]))
}

/// Geomagnetic latitude (dipole pole 78.5 N, 68.2 W), degrees.
pub fn geomagnetic_lat_deg(lat: f64, lon: f64) -> f64 {
    let (g0, l0) = (78.5 * DEG, -68.2 * DEG);
    (g0.sin() * (lat * DEG).sin() + g0.cos() * (lat * DEG).cos() * (lon * DEG - l0).cos())
        .clamp(-1.0, 1.0)
        .asin()
        / DEG
}

/// The inverse of P.371: R12 from the 10.7 cm flux.
pub fn r12_from_sfi(sfi: f64) -> f64 {
    let (a, b, c) = (0.00089, 0.728, 63.7 - sfi);
    ((-b + (b * b - 4.0 * a * c).max(0.0).sqrt()) / (2.0 * a)).max(0.0)
}

/// P.371: SFI = 63.7 + 0.728 R + 0.00089 R^2.
pub fn sfi_from_r12(r: f64) -> f64 {
    63.7 + 0.728 * r + 0.00089 * r * r
}

/// P.372-18 noise: man-made by environment, galactic above foF2,
/// atmospheric; with the decile deviations.
#[allow(clippy::too_many_arguments)]
pub fn noise(
    f: f64,
    env: usize,
    lat: f64,
    lon: f64,
    year: i32,
    month: u32,
    day: u32,
    utc: f64,
    fo_f2_rx: f64,
    atmo: bool,
) -> Noise {
    const C: [f64; 4] = [53.6, 67.2, 72.5, 76.8];
    const DD: [f64; 4] = [28.6, 27.7, 27.7, 27.7];
    const DU: [f64; 4] = [9.2, 9.2, 10.6, 11.0];
    const DL: [f64; 4] = [4.6, 4.6, 5.3, 6.7];
    let e = env.min(3);
    let lf = f.max(0.01).log10();
    let man = C[e] - DD[e] * lf;
    let pm = 10f64.powf(man / 10.0);
    let (mut gal, mut pg) = (-99.0, 0.0);
    if f > fo_f2_rx {
        gal = 52.0 - 23.0 * lf;
        pg = 10f64.powf(gal / 10.0);
    }
    let (mut atm, mut pa) = (-99.0, 0.0);
    if atmo {
        atm = atmospheric_fa(f, lat, lon, year, month, day, utc);
        pa = 10f64.powf(atm / 10.0);
    }
    let tot = pm + pg + pa;
    Noise {
        fa_db: 10.0 * tot.log10(),
        man_db: man,
        gal_db: gal,
        atm_db: atm,
        du: (pm * DU[e] + pg * 2.0 + pa * 9.0) / tot,
        dl: (pm * DL[e] + pg * 2.0 + pa * 7.0) / tot,
    }
}

/// Predict a circuit.
pub fn predict(p: &Path) -> Prediction {
    let mut o = Prediction::default();
    let ok = [
        p.tx_lat,
        p.tx_lon,
        p.rx_lat,
        p.rx_lon,
        p.utc_hour,
        p.r12,
        p.f_mhz,
        p.tx_power_dbw,
    ]
    .iter()
    .all(|v| v.is_finite());
    if !ok {
        return o;
    }
    let g = Gc::new(p.tx_lat, p.tx_lon, p.rx_lat, p.rx_lon);
    o.dist_km = g.d;
    if g.d.is_nan() || g.d <= 1.0 || p.f_mhz <= 0.0 {
        return o;
    }
    let r12 = p.r12.max(0.0);
    let sfi12 = p
        .sfi12
        .filter(|s| *s > 0.0)
        .unwrap_or_else(|| sfi_from_r12(r12));
    let es = if g.d < 9000.0 {
        short_path_field(p, &g, r12, sfi12, &mut o)
    } else {
        -999.0
    };
    let el = if g.d > 7000.0 {
        long_path_field(p, &g, r12, &mut o)
    } else {
        -999.0
    };
    let e = if g.d <= 7000.0 {
        o.method = 0;
        es
    } else if g.d >= 9000.0 {
        o.method = 1;
        el
    } else {
        o.method = 2;
        let (xs, xl) = (10f64.powf(0.01 * es), 10f64.powf(0.01 * el));
        100.0
            * (xs + (g.d - 7000.0) / 2000.0 * (xl - xs))
                .max(1e-30)
                .log10()
    };
    o.field_dbuv = e;
    o.pr_dbw = e + p.rx_gain_dbi - 20.0 * p.f_mhz.log10() - 107.2;
    o.noise = noise(
        p.f_mhz,
        p.noise_env,
        p.rx_lat,
        p.rx_lon,
        p.year,
        p.month,
        p.day,
        p.utc_hour,
        fo_f2(p.month, p.rx_lat, p.rx_lon, p.utc_hour, r12),
        p.atmospheric_noise,
    );
    let mut fa = o.noise.fa_db;
    if let Some(x) = p.extra_noise_db.filter(|x| *x > -90.0) {
        fa = 10.0 * (10f64.powf(fa / 10.0) + 10f64.powf(x / 10.0)).log10();
    }
    o.snr_db = o.pr_dbw - fa - 10.0 * p.bandwidth_hz.max(1.0).log10() + 204.0;
    let hi_lat = geomagnetic_lat_deg(p.tx_lat, p.tx_lon).abs() >= 60.0
        || geomagnetic_lat_deg(p.rx_lat, p.rx_lon).abs() >= 60.0;
    let (ld, ud) = signal_deciles(p.f_mhz / o.basic_muf_mhz.max(0.1), hi_lat);
    let dl = (64.0 + ld * ld + o.noise.du * o.noise.du).sqrt();
    let du = (25.0 + ud * ud + o.noise.dl * o.noise.dl).sqrt();
    o.snr_lower_db = o.snr_db - dl;
    o.snr_upper_db = o.snr_db + du;
    let x = o.snr_db - p.required_snr_db;
    o.reliability = if x >= 0.0 {
        ((130.0 - 80.0 / (1.0 + x / dl)) / 100.0).min(1.0)
    } else {
        ((80.0 / (1.0 - x / du) - 30.0) / 100.0).max(0.0)
    };
    let mu = o.op_muf_mhz.max(0.1);
    let r = p.f_mhz / mu;
    let (dlo, dhi) = (o.owf_mhz / mu, o.hpf_mhz / mu);
    o.muf_prob = if r <= 1.0 {
        (1.3 - 0.8 / (1.0 + (1.0 - r) / (1.0 - dlo).max(0.01))).min(1.0)
    } else {
        (0.8 / (1.0 + (r - 1.0) / (dhi - 1.0).max(0.01)) - 0.3).max(0.0)
    };
    o.valid = true;
    o
}

/// Predict every UTC hour for each frequency.
pub fn chart(mut p: Path, freqs: &[f64]) -> Chart {
    let nf = freqs.len();
    let mut c = Chart {
        freq_mhz: freqs.to_vec(),
        rel: vec![0.0; 24 * nf],
        snr: vec![-99.0; 24 * nf],
        ..Chart::default()
    };
    for h in 0..24 {
        p.utc_hour = h as f64;
        let mut luf = 0.0;
        for (i, &f) in freqs.iter().enumerate() {
            p.f_mhz = f;
            let q = predict(&p);
            c.rel[h * nf + i] = q.reliability as f32;
            c.snr[h * nf + i] = q.snr_db as f32;
            if i == 0 {
                c.muf[h] = q.op_muf_mhz;
                c.owf[h] = q.owf_mhz;
            }
            if luf == 0.0 && q.snr_db >= p.required_snr_db && f <= q.op_muf_mhz {
                luf = f;
            }
        }
        c.luf[h] = luf;
    }
    c
}
