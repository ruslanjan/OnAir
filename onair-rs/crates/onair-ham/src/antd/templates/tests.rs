// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn templates_match_the_cpp_resistance_ranges() {
    // the expectations of the C++ tests/antd/test_antd_tools.cpp
    let ex: [(&str, f64, f64, f64); 19] = [
        ("dipole", 14.2e6, 40.0, 110.0),
        ("invv", 7.1e6, 25.0, 90.0),
        ("folded", 145e6, 200.0, 380.0),
        ("ocf", 7.1e6, 80.0, 400.0),
        ("efhw", 14.2e6, 300.0, 8000.0),
        ("g5rv", 14.2e6, 5.0, 2000.0),
        ("delta", 14.2e6, 50.0, 250.0),
        ("quadloop", 145e6, 70.0, 200.0),
        ("magloop", 7.1e6, 25.0, 100.0),
        ("yagi", 145e6, 5.0, 80.0),
        ("quad", 28.5e6, 40.0, 200.0),
        ("vertical", 14.2e6, 15.0, 60.0),
        ("groundplane", 145e6, 25.0, 80.0),
        ("jpole", 145e6, 30.0, 90.0),
        ("slimjim", 145e6, 1.0, 3000.0),
        ("helix", 435e6, 30.0, 400.0),
        ("turnstile", 137.5e6, 10.0, 150.0),
        ("lpda", 200e6, 10.0, 300.0),
        ("discone", 145e6, 5.0, 300.0),
    ];
    assert_eq!(TEMPLATES.len(), ex.len());
    for (id, f, lo, hi) in ex {
        assert!(find_template(id).is_some(), "{id}");
        let prm = template_params(id, f);
        let (m, _) = build_template(id, f, &prm, None);
        let s = solve(&m, f);
        assert!(s.ok, "{id}: {}", s.error);
        assert!(s.zin.re > lo && s.zin.re < hi, "{id}: Z = {}", s.zin);
    }
    // the helix beams straight up
    let f = 435e6;
    let h = build_template("helix", f, &template_params("helix", f), None).0;
    let hs = solve(&h, f);
    let p = pattern(&h, &hs, 5.0, 15.0);
    assert!(p.max_theta < 20.0, "helix beam at theta {}", p.max_theta);
    assert!(p.max_dbi > 9.0, "helix gain {}", p.max_dbi);
}

#[test]
fn every_template_builds_and_solves() {
    for t in TEMPLATES {
        let f = 145e6;
        let prm = template_params(t.id, f);
        assert!(!prm.is_empty(), "{}", t.id);
        let (m, _) = build_template(t.id, f, &prm, None);
        assert!(!m.wires.is_empty() && !m.sources.is_empty(), "{}", t.id);
        let s = solve(&m, f);
        assert!(s.ok, "{}: {}", t.id, s.error);
        assert!(s.zin.re > 0.0, "{}: {}", t.id, s.zin);
    }
}

#[test]
fn yagi_points_forward_and_dipole_trims() {
    let f = 100e6;
    let prm = template_params("yagi", f);
    let (y, _) = build_template("yagi", f, &prm, None);
    let s = solve(&y, f);
    let p = pattern(&y, &s, 5.0, 5.0);
    assert!(p.max_dbi > 6.5, "{}", p.max_dbi);
    assert!(p.max_phi.to_radians().cos() > 0.9);
    let mut tp = template_params("dipole", f);
    let z = trim_param("dipole", f, &mut tp, "len", Some(Ground::default()), 50.0).unwrap();
    assert!(z.re > 60.0 && z.re < 80.0 && z.im.abs() < 1.0, "{z}");
    let l = param_value(&tp, "len", 0.0) / lam(f);
    assert!(l > 0.46 && l < 0.5, "{l}");
}

#[test]
fn dipole_in_free_space_has_no_ground_lobe() {
    // finding B18: a half-wave dipole in free space has about 2.15 dBi and
    // no take-off angle (the HF template's usual ground is real ground)
    let f = 14.2e6;
    let prm = template_params("dipole", f);
    let (m, _) = build_template("dipole", f, &prm, Some(Ground::default()));
    assert_eq!(m.ground.kind, GroundType::Free);
    let s = solve(&m, f);
    assert!(s.ok, "{}", s.error);
    let fg = figures(&m, &s, &pattern(&m, &s, 5.0, 5.0));
    assert!(fg.max_dbi > 1.9 && fg.max_dbi < 2.4, "{}", fg.max_dbi);
    assert_eq!(fg.takeoff_deg, 0.0);
    // over real ground the same dipole has the ground lobe
    let (g, _) = build_template("dipole", f, &prm, None);
    assert_eq!(g.ground.kind, GroundType::Real);
}
