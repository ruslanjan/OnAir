// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// A polygon loop in the y-z plane (x = 0) around (0, z0), n sides, one side centred at the bottom; returns the bottom wire's index.
pub(super) fn loop_yz(m: &mut Model, z0: f64, radius: f64, n: usize, r: f64) -> usize {
    let first = m.wires.len();
    let nf = n as f64;
    for i in 0..n {
        let a0 = -PI / 2.0 - PI / nf + 2.0 * PI * i as f64 / nf;
        let a1 = a0 + 2.0 * PI / nf;
        m.wires.push(Wire::new(
            Vec3::new(0.0, radius * a0.cos(), z0 + radius * a0.sin()),
            Vec3::new(0.0, radius * a1.cos(), z0 + radius * a1.sin()),
            r,
        ));
    }
    first
}

pub(super) fn square(m: &mut Model, x0: f64, z0: f64, s: f64, r: f64) {
    let v3 = Vec3::new;
    let pts = [
        v3(x0, -s / 2.0, z0),
        v3(x0, s / 2.0, z0),
        v3(x0, s / 2.0, z0 + s),
        v3(x0, -s / 2.0, z0 + s),
    ];
    for i in 0..4 {
        m.wires.push(Wire::new(pts[i], pts[(i + 1) % 4], r));
    }
}

/// Move one parameter until the feed reactance is zero at `f` (bisection
/// between grid points where X changes sign; else the lowest SWR). Returns
/// the impedance there.
pub fn trim_param(
    id: &str,
    f: f64,
    prm: &mut [TParam],
    key: &str,
    ground: Option<Ground>,
    z0: f64,
) -> Option<num_complex::Complex64> {
    let idx = prm.iter().position(|p| p.key == key)?;
    let (lo, hi, cur) = (prm[idx].lo, prm[idx].hi, prm[idx].value);
    let mut z_at = |x: f64| {
        let keep = prm[idx].value;
        prm[idx].value = x;
        let (m, _) = build_template(id, f, prm, ground);
        prm[idx].value = keep;
        let s = solve(&m, f);
        s.ok.then_some(s.zin)
    };
    const N: usize = 16;
    let xs: Vec<f64> = (0..=N)
        .map(|i| lo + (hi - lo) * i as f64 / N as f64)
        .collect();
    let zs: Vec<Option<num_complex::Complex64>> = xs.iter().map(|&x| z_at(x)).collect();
    let mut bracket = None;
    let mut best_d = f64::MAX;
    for i in 0..N {
        let (Some(a), Some(b)) = (zs[i], zs[i + 1]) else {
            continue;
        };
        if (a.im <= 0.0) != (b.im <= 0.0) && a.norm() < 1e5 && b.norm() < 1e5 {
            let d = (0.5 * (a.re + b.re) - z0).abs()
                + (0.5 * (xs[i] + xs[i + 1]) - cur).abs() / (hi - lo) * z0;
            if d < best_d {
                best_d = d;
                bracket = Some(i);
            }
        }
    }
    let x = if let Some(i) = bracket {
        let (mut a, mut b) = (xs[i], xs[i + 1]);
        let a_neg = zs[i].is_some_and(|z| z.im <= 0.0);
        for _ in 0..40 {
            let mid = 0.5 * (a + b);
            let Some(z) = z_at(mid) else { break };
            if (z.im <= 0.0) == a_neg {
                a = mid;
            } else {
                b = mid;
            }
            if b - a < 1e-7 * (hi - lo) {
                break;
            }
        }
        0.5 * (a + b)
    } else {
        // no zero crossing: the lowest SWR (golden section around the best grid point)
        let (bi, _) = zs
            .iter()
            .enumerate()
            .filter_map(|(i, z)| z.map(|z| (i, vswr(z, z0))))
            .min_by(|a, b| a.1.total_cmp(&b.1))?;
        let (mut a, mut b) = (xs[bi.saturating_sub(1)], xs[(bi + 1).min(N)]);
        let mut swr = |x: f64| z_at(x).map_or(f64::MAX, |z| vswr(z, z0));
        const G: f64 = 0.618_033_988_7;
        let mut c = b - G * (b - a);
        let mut d = a + G * (b - a);
        let (mut fc, mut fd) = (swr(c), swr(d));
        for _ in 0..40 {
            if fc < fd {
                b = d;
                d = c;
                fd = fc;
                c = b - G * (b - a);
                fc = swr(c);
            } else {
                a = c;
                c = d;
                fc = fd;
                d = a + G * (b - a);
                fd = swr(d);
            }
        }
        0.5 * (a + b)
    };
    prm[idx].value = x;
    let (m, _) = build_template(id, f, prm, ground);
    let s = solve(&m, f);
    s.ok.then_some(s.zin)
}
