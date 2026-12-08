// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#![allow(clippy::needless_range_loop)]
//! Least-squares position, clock, velocity and clock drift from GPS pseudoranges
//! and Dopplers.

use crate::nav::{
    C, Ephemeris, Iono, L1_HZ, OMEGA_E, az_el, ecef_to_lla, klobuchar, troposphere, wrap_week,
};

/// One satellite's measurement at the epoch.
#[derive(Clone, Debug)]
pub struct Obs {
    pub prn: u8,
    /// Transmit time on the satellite's clock, seconds of week.
    pub tx: f64,
    /// Carrier offset from L1 (Doppler plus the radio's error), Hz.
    pub doppler: f64,
    pub eph: Ephemeris,
}

/// Per satellite result.
#[derive(Clone, Debug, PartialEq)]
pub struct SatSol {
    pub prn: u8,
    pub az: f64,
    pub el: f64,
    pub used: bool,
    pub residual: f64,
}

/// A position fix.
#[derive(Clone, Debug, PartialEq)]
pub struct Fix {
    pub pos: [f64; 3],
    pub lat: f64,
    pub lon: f64,
    pub height: f64,
    /// Receiver clock bias, metres (receiver time minus GPS time, times c).
    pub bias_m: f64,
    pub vel: [f64; 3],
    /// Receiver clock drift (and the radio's frequency error), m/s.
    pub drift_mps: f64,
    pub pdop: f64,
    pub hdop: f64,
    pub sats: Vec<SatSol>,
    pub used: usize,
    /// GPS time of week of the epoch (receiver time minus the bias).
    pub tow: f64,
}

/// Solve the 4x4 (or n x n) system a x = b in place (Gaussian elimination with
/// partial pivoting). False when singular.
fn solve_lin<const K: usize>(a: &mut [[f64; K]; K], b: &mut [f64; K]) -> bool {
    for c in 0..K {
        let piv = (c..K)
            .max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs()))
            .unwrap_or(c);
        if a[piv][c].abs().partial_cmp(&1e-12) != Some(std::cmp::Ordering::Greater) {
            return false;
        }
        a.swap(c, piv);
        b.swap(c, piv);
        for r in 0..K {
            if r != c {
                let f = a[r][c] / a[c][c];
                for k in c..K {
                    a[r][k] -= f * a[c][k];
                }
                b[r] -= f * b[c];
            }
        }
    }
    for c in 0..K {
        b[c] /= a[c][c];
    }
    b.iter().all(|v| v.is_finite())
}

fn invert4(m: &[[f64; 4]; 4]) -> Option<[[f64; 4]; 4]> {
    let mut inv = [[0.0; 4]; 4];
    for (c, col) in (0..4).map(|c| (c, c)) {
        let mut a = *m;
        let mut b = [0.0; 4];
        b[col] = 1.0;
        if !solve_lin(&mut a, &mut b) {
            return None;
        }
        for r in 0..4 {
            inv[r][c] = b[r];
        }
    }
    Some(inv)
}

struct Prepared {
    prn: u8,
    sat: [f64; 3],
    vel: [f64; 3],
    clk: f64,
    drift: f64,
    pr: f64,
    doppler: f64,
}

/// Solve at the receiver time `rx_time` (seconds of week, any offset: the bias
/// absorbs it). `mask` is the elevation mask in degrees.
pub fn solve(obs: &[Obs], rx_time: f64, iono: Option<&Iono>, mask: f64) -> Option<Fix> {
    let prep: Vec<Prepared> = obs
        .iter()
        .filter(|o| o.tx.is_finite() && o.eph.plausible())
        .map(|o| {
            let mut t = o.tx;
            for _ in 0..2 {
                t = o.tx - o.eph.clock_offset(t);
            }
            Prepared {
                prn: o.prn,
                sat: o.eph.position(t),
                vel: o.eph.velocity(t),
                clk: o.eph.clock_offset(t),
                drift: o.eph.clock_drift(t),
                pr: C * wrap_week(rx_time - o.tx),
                doppler: o.doppler,
            }
        })
        .filter(|p| p.pr.abs() < 0.5 * C)
        .collect();
    if prep.len() < 4 {
        return None;
    }
    let mut use_ = vec![true; prep.len()];
    for _attempt in 0..3 {
        let fix = solve_set(&prep, &use_, rx_time, iono, mask)?;
        // drop the worst satellite once if it is far off and enough remain
        let worst = fix
            .sats
            .iter()
            .enumerate()
            .filter(|(_, s)| s.used)
            .max_by(|a, b| a.1.residual.abs().total_cmp(&b.1.residual.abs()));
        match worst {
            Some((i, s)) if s.residual.abs() > 150.0 && fix.used > 5 => use_[i] = false,
            _ => return Some(fix),
        }
    }
    None
}

fn solve_set(
    prep: &[Prepared],
    use_: &[bool],
    rx_time: f64,
    iono: Option<&Iono>,
    mask: f64,
) -> Option<Fix> {
    let mut x = [0.0f64; 4];
    let n = prep.len();
    let mut el = vec![90.0; n];
    let mut az = vec![0.0; n];
    let mut res = vec![0.0; n];
    let mut used = vec![false; n];
    let mut rot = vec![[0.0; 3]; n];
    let mut converged = false;
    for _iter in 0..20 {
        let have_pos = (x[0] * x[0] + x[1] * x[1] + x[2] * x[2]).sqrt() > 6.0e6;
        let (lat, lon, h) = if have_pos {
            ecef_to_lla(&[x[0], x[1], x[2]])
        } else {
            (0.0, 0.0, 0.0)
        };
        let mut hth = [[0.0; 4]; 4];
        let mut hty = [0.0; 4];
        let mut cnt = 0;
        for i in 0..n {
            let p = &prep[i];
            let d0 = dist(&p.sat, &[x[0], x[1], x[2]]);
            let a = OMEGA_E * d0 / C;
            let s = [
                p.sat[0] * a.cos() + p.sat[1] * a.sin(),
                -p.sat[0] * a.sin() + p.sat[1] * a.cos(),
                p.sat[2],
            ];
            rot[i] = s;
            let r = dist(&s, &[x[0], x[1], x[2]]);
            let mut corr = 0.0;
            if have_pos {
                let (a_, e_) = az_el(&[x[0], x[1], x[2]], &s);
                az[i] = a_;
                el[i] = e_;
                corr += troposphere(lat, h, e_.max(1.0));
                if let Some(io) = iono {
                    corr += C * klobuchar(
                        io,
                        lat,
                        lon,
                        a_,
                        e_.max(0.0),
                        wrap_week(rx_time - x[3] / C).rem_euclid(86_400.0 * 7.0),
                    );
                }
            }
            let model = r + x[3] - C * p.clk + corr;
            res[i] = p.pr - model;
            used[i] = use_[i] && (!have_pos || el[i] >= mask) && r > 0.0;
            if !used[i] {
                continue;
            }
            cnt += 1;
            let g = [(x[0] - s[0]) / r, (x[1] - s[1]) / r, (x[2] - s[2]) / r, 1.0];
            for a_ in 0..4 {
                for b_ in 0..4 {
                    hth[a_][b_] += g[a_] * g[b_];
                }
                hty[a_] += g[a_] * res[i];
            }
        }
        if cnt < 4 || !solve_lin(&mut hth, &mut hty) {
            return None;
        }
        for k in 0..4 {
            x[k] += hty[k];
        }
        let step = (hty[0] * hty[0] + hty[1] * hty[1] + hty[2] * hty[2]).sqrt();
        if step < 1e-3 && have_pos {
            converged = true;
            break;
        }
    }
    if !converged {
        return None;
    }
    let pos = [x[0], x[1], x[2]];
    let (lat, lon, height) = ecef_to_lla(&pos);
    if !(-1000.0..100_000.0).contains(&height) {
        return None;
    }
    // DOP
    let mut hth = [[0.0; 4]; 4];
    for i in (0..n).filter(|&i| used[i]) {
        let r = dist(&rot[i], &pos);
        let g = [
            (pos[0] - rot[i][0]) / r,
            (pos[1] - rot[i][1]) / r,
            (pos[2] - rot[i][2]) / r,
            1.0,
        ];
        for a in 0..4 {
            for b in 0..4 {
                hth[a][b] += g[a] * g[b];
            }
        }
    }
    let q = invert4(&hth)?;
    let pdop = (q[0][0] + q[1][1] + q[2][2]).max(0.0).sqrt();
    // HDOP in the local frame
    let (la, lo) = (lat.to_radians(), lon.to_radians());
    let e_ = [-lo.sin(), lo.cos(), 0.0];
    let n_ = [-la.sin() * lo.cos(), -la.sin() * lo.sin(), la.cos()];
    let quad = |v: &[f64; 3]| -> f64 {
        let mut s = 0.0;
        for a in 0..3 {
            for b in 0..3 {
                s += v[a] * q[a][b] * v[b];
            }
        }
        s
    };
    let hdop = (quad(&e_) + quad(&n_)).max(0.0).sqrt();
    // velocity and clock drift from the Dopplers
    let lambda = C / L1_HZ;
    let mut hth = [[0.0; 4]; 4];
    let mut hty = [0.0; 4];
    let mut cnt = 0;
    for i in (0..n).filter(|&i| used[i]) {
        let p = &prep[i];
        let r = dist(&rot[i], &pos);
        let u = [
            (rot[i][0] - pos[0]) / r,
            (rot[i][1] - pos[1]) / r,
            (rot[i][2] - pos[2]) / r,
        ];
        let vs = p.vel[0] * u[0] + p.vel[1] * u[1] + p.vel[2] * u[2];
        let y = -lambda * p.doppler - vs + C * p.drift;
        let g = [-u[0], -u[1], -u[2], 1.0];
        for a in 0..4 {
            for b in 0..4 {
                hth[a][b] += g[a] * g[b];
            }
            hty[a] += g[a] * y;
        }
        cnt += 1;
    }
    let (vel, drift) = if cnt >= 4 && solve_lin(&mut hth, &mut hty) {
        ([hty[0], hty[1], hty[2]], hty[3])
    } else {
        ([0.0; 3], 0.0)
    };
    let sats = (0..n)
        .map(|i| SatSol {
            prn: prep[i].prn,
            az: az[i],
            el: el[i],
            used: used[i],
            residual: res[i],
        })
        .collect();
    Some(Fix {
        pos,
        lat,
        lon,
        height,
        bias_m: x[3],
        vel,
        drift_mps: drift,
        pdop,
        hdop,
        sats,
        used: used.iter().filter(|&&u| u).count(),
        tow: (rx_time - x[3] / C).rem_euclid(crate::nav::WEEK_S),
    })
}

fn dist(a: &[f64; 3], b: &[f64; 3]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}
