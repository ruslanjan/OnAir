// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

const F: f64 = 100e6;

fn lam() -> f64 {
    C0 / F
}

fn dipole(len_lam: f64, rad_lam: f64) -> Model {
    let l = lam();
    Model {
        wires: vec![Wire::new(
            Vec3::new(0.0, 0.0, -len_lam * l / 2.0),
            Vec3::new(0.0, 0.0, len_lam * l / 2.0),
            rad_lam * l,
        )],
        sources: vec![Source::at(0, 0.5)],
        seg_per_wavelength: 40.0,
        ..Model::default()
    }
}

fn near(a: f64, b: f64, tol: f64) {
    assert!((a - b).abs() <= tol, "{a} != {b} +- {tol}");
}

#[test]
fn lu() {
    let mut x0 = 1u64;
    let mut rnd = || {
        x0 = x0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (x0 >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
    };
    for n in [5usize, 47, 130] {
        let a: Vec<C> = (0..n * n).map(|_| C::new(rnd(), rnd())).collect();
        let x: Vec<C> = (0..n).map(|_| C::new(rnd(), rnd())).collect();
        let mut b = vec![C::default(); n];
        for i in 0..n {
            for j in 0..n {
                b[i] += a[i * n + j] * x[j];
            }
        }
        let mut lu = a.clone();
        let mut piv = Vec::new();
        assert!(lu_factor(&mut lu, n, &mut piv));
        lu_solve(&lu, n, &piv, &mut b);
        let e = b
            .iter()
            .zip(&x)
            .map(|(a, b)| (a - b).norm())
            .fold(0.0, f64::max);
        assert!(e < 1e-9, "{e}");
    }
    let mut z = vec![C::default(); 4];
    assert!(!lu_factor(&mut z, 2, &mut Vec::new()));
}

#[test]
fn half_wave_dipole() {
    let m = dipole(0.5, 1e-5);
    let s = solve(&m, F);
    assert!(s.ok, "{}", s.error);
    near(s.zin.re, 76.0, 4.5);
    near(s.zin.im, 42.5, 4.0);
    let p = pattern(&m, &s, 5.0, 10.0);
    near(p.max_dbi, 2.15, 0.05);
    near(p.max_theta, 90.0, 0.1);
    near(p.efficiency, 1.0, 0.01);
    let fg = figures(&m, &s, &p);
    near(fg.max_dbd, 0.0, 0.05);
    near(fg.bw_el_deg, 78.0, 3.0);
    assert!(fg.bw_az_deg >= 359.0);
    let (mut lo, mut hi) = (0.45, 0.5);
    for _ in 0..20 {
        let mid = 0.5 * (lo + hi);
        let t = solve(&dipole(mid, 1e-5), F);
        if t.zin.im > 0.0 {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    let res = 0.5 * (lo + hi);
    assert!(res > 0.47 && res < 0.495, "{res}");
    near(solve(&dipole(res, 1e-5), F).zin.re, 72.0, 3.0);
}

#[test]
fn short_dipole_and_monopole() {
    let mut m = dipole(0.05, 1e-6);
    m.min_segments = 11;
    let s = solve(&m, F);
    near(s.zin.re, 20.0 * PI * PI * 0.0025, 0.03);
    near(pattern(&m, &s, 5.0, 10.0).max_dbi, 1.76, 0.05);

    let l = lam();
    let g = Model {
        wires: vec![Wire::new(
            Vec3::default(),
            Vec3::new(0.0, 0.0, l / 4.0),
            1e-5 * l,
        )],
        sources: vec![Source::at(0, 0.0)],
        ground: Ground {
            kind: GroundType::Perfect,
            ..Ground::default()
        },
        seg_per_wavelength: 40.0,
        ..Model::default()
    };
    let s = solve(&g, F);
    assert!(s.ok, "{}", s.error);
    let d = solve(&dipole(0.5, 1e-5), F);
    near(s.zin.re, d.zin.re / 2.0, 0.5);
    near(s.zin.im, d.zin.im / 2.0, 0.5);
    let p = pattern(&g, &s, 2.0, 10.0);
    near(p.max_dbi, 5.16, 0.06);
    near(90.0 - p.max_theta, 0.0, 0.1);
    near(p.efficiency, 1.0, 0.02);

    let mut h = dipole(0.48, 1e-4);
    h.wires[0].a = Vec3::new(0.0, -0.24 * l, l / 4.0);
    h.wires[0].b = Vec3::new(0.0, 0.24 * l, l / 4.0);
    h.ground.kind = GroundType::Perfect;
    let hs = solve(&h, F);
    let hp = pattern(&h, &hs, 5.0, 10.0);
    near(hp.max_theta, 0.0, 0.1);
    assert!(hp.max_dbi > 6.5 && hp.max_dbi < 9.0);
    h.ground.kind = GroundType::Real;
    let rs = solve(&h, F);
    let rp = pattern(&h, &rs, 5.0, 10.0);
    assert!(rp.max_dbi < hp.max_dbi);
    assert!(
        rp.efficiency < 0.98 && rp.efficiency > 0.3,
        "{}",
        rp.efficiency
    );
}

#[test]
fn yagi_and_sweep() {
    let l = lam();
    let m = Model {
        wires: vec![
            Wire::new(
                Vec3::new(0.0, -0.25 * l, 0.0),
                Vec3::new(0.0, 0.25 * l, 0.0),
                1e-3 * l,
            ),
            Wire::new(
                Vec3::new(0.15 * l, -0.237 * l, 0.0),
                Vec3::new(0.15 * l, 0.237 * l, 0.0),
                1e-3 * l,
            ),
        ],
        sources: vec![Source::at(1, 0.5)],
        seg_per_wavelength: 30.0,
        ..Model::default()
    };
    let s = solve(&m, F);
    let p = pattern(&m, &s, 5.0, 5.0);
    let fg = figures(&m, &s, &p);
    assert!(fg.max_dbi > 6.0 && fg.max_dbi < 8.0, "{}", fg.max_dbi);
    assert!(fg.az_max_deg.abs() < 1.0 || (fg.az_max_deg - 360.0).abs() < 1.0);
    assert!(fg.fb_db > 5.0);
    assert!(s.zin.re > 10.0 && s.zin.re < 60.0);

    let d = dipole(0.48, 1e-4);
    let sw = sweep(&d, 0.8 * F, 1.2 * F, 11, 72.0, &|| false);
    assert!(sw.iter().all(|p| p.ok));
    assert!(sw.windows(2).all(|w| w[1].z.im > w[0].z.im));
    let best = sw.iter().min_by(|a, b| a.swr.total_cmp(&b.swr)).unwrap();
    assert!((best.f_hz - F).abs() < 0.15 * F);
}

#[test]
fn loads_lines_and_bad_models() {
    // a 50 ohm load in the middle of a short wire fed at one quarter
    let l = lam();
    let mut m = dipole(0.5, 1e-4);
    m.loads.push(Load {
        wire: 0,
        pos: 0.75,
        kind: LoadType::Rx,
        r: 50.0,
        ..Load::default()
    });
    let s = solve(&m, F);
    assert!(s.ok && s.p_loss > 0.0 && s.p_loss < s.p_in);
    // a lossy wire loses power
    let mut c = dipole(0.5, 1e-4);
    c.wires[0].conductivity = 1e5;
    let s = solve(&c, F);
    assert!(s.ok && s.p_loss > 0.0);
    // a quarter-wave 100 ohm line from the source to a dipole: Z = 100^2 / Zdipole
    let mut t = dipole(0.48, 1e-4);
    t.sources = vec![Source {
        line: Some(0),
        ..Source::at(0, 0.5)
    }];
    t.lines.push(TLine {
        wire1: 0,
        pos1: 0.5,
        z0: 100.0,
        length: l / 4.0,
        ..TLine::default()
    });
    let st = solve(&t, F);
    let sd = solve(&dipole(0.48, 1e-4), F);
    assert!(st.ok, "{}", st.error);
    let want = 100.0 * 100.0 / sd.zin;
    assert!(
        (st.zin - want).norm() < 0.05 * want.norm(),
        "{} vs {want}",
        st.zin
    );
    // bad models do not panic
    for bad in [
        Model::default(),
        Model {
            wires: vec![Wire::new(Vec3::default(), Vec3::default(), 0.001)],
            sources: vec![Source::at(0, 0.5)],
            ..Model::default()
        },
        Model {
            wires: vec![Wire::new(
                Vec3::default(),
                Vec3::new(f64::NAN, 0.0, 1.0),
                0.001,
            )],
            sources: vec![Source::at(3, 0.5)],
            ..Model::default()
        },
    ] {
        let s = solve(&bad, F);
        assert!(!s.ok);
        let _ = pattern(&bad, &s, 5.0, 5.0);
        assert!(!check_model(&bad, F).is_empty());
    }
    assert!(!solve(&dipole(0.5, 1e-4), 0.0).ok);
}
