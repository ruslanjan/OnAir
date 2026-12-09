// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn free_space_and_noise() {
    assert!((fspl_db(100.0, 10.0) - 92.45).abs() < 1e-9);
    assert!((ktb_dbm(1.0) + 174.0).abs() < 1e-9);
    assert!((ktb_dbm(12500.0) + 133.03).abs() < 0.01);
    assert!(man_made_fa(1.0, Env::City) > man_made_fa(1.0, Env::Quiet));
    assert_eq!(galactic_fa(3.0), -100.0);
    assert!((galactic_fa(20.0) - (52.0 - 23.0 * 20f64.log10())).abs() < 1e-9);
    assert!((cascade_nf_db(0.0, 6.0, None) - 6.0).abs() < 1e-9);
    // a preamplifier at the antenna hides a lossy feeder
    let a = cascade_nf_db(3.0, 6.0, None);
    let b = cascade_nf_db(3.0, 6.0, Some((20.0, 1.0)));
    assert!((a - 9.0).abs() < 1e-9 && b < 1.5);
    assert!((system_noise_dbm(1.0, 0.0, 0.0) + 174.0).abs() < 1e-9);
    assert!((dbm_to_uv50(-107.0) - 1.0).abs() < 0.01);
    // a 10 m and 2 m antenna pair: about 18.9 km
    assert!((radio_horizon_km(10.0, 2.0) - 18.86).abs() < 0.05);
    let n = atmospheric_fa(2.0, 45.0, 0.0, 2026, 7, 1, 0.0);
    let d = atmospheric_fa(2.0, 45.0, 0.0, 2026, 7, 1, 12.0);
    assert!(n > d + 10.0);
    assert_eq!(atmospheric_fa(50.0, 0.0, 0.0, 2026, 1, 1, 0.0), -100.0);
}

#[test]
fn ground_reflection_and_diffraction() {
    // the two-ray model is free space close in and 40 log d far out
    let far = two_ray_loss_db(100.0, 50.0, 10.0, 2.0);
    assert!((far - plane_earth_loss_db(50.0, 10.0, 2.0)).abs() < 1.0);
    assert!(knife_edge_j(-1.0) == 0.0);
    assert!((knife_edge_j(0.0) - 6.0).abs() < 0.1);
    assert!(knife_edge_j(2.0) > 15.0);
    assert!(fresnel_v(10.0, 5.0, 5.0, 100.0) > 0.0);
    // inside a clear line of sight no diffraction; beyond the horizon a lot
    assert_eq!(
        diffraction_loss_db(100.0, 1.0, 30.0, 30.0, Ground::Average, Pol::Vertical),
        0.0
    );
    let a = diffraction_loss_db(100.0, 60.0, 10.0, 2.0, Ground::Average, Pol::Vertical);
    let b = diffraction_loss_db(100.0, 100.0, 10.0, 2.0, Ground::Average, Pol::Vertical);
    assert!(a > 10.0 && b > a);
    // and it rises smoothly across the horizon
    let h = radio_horizon_km(10.0, 2.0);
    let l0 = diffraction_loss_db(100.0, h - 0.1, 10.0, 2.0, Ground::Average, Pol::Vertical);
    let l1 = diffraction_loss_db(100.0, h + 0.1, 10.0, 2.0, Ground::Average, Pol::Vertical);
    assert!((l0 - l1).abs() < 3.0, "{l0} {l1}");
    assert!(troposcatter_loss_db(1000.0, 300.0, 30.0, 30.0, 0.0) > fspl_db(1000.0, 300.0));
    assert_eq!(clutter_loss_db(100.0, 2.0, Clutter::Open), 0.0);
    assert!(clutter_loss_db(900.0, 2.0, Clutter::Urban) > 5.0);
    assert_eq!(rain_loss_db(500.0, 10.0, 50.0), 0.0);
    assert!(rain_loss_db(20_000.0, 10.0, 50.0) > 10.0);
    assert_eq!(gas_specific_db_km(100.0), 0.0);
    assert!(gas_specific_db_km(22_235.0) > gas_specific_db_km(15_000.0));
    assert_eq!(pol_loss_db(Pol::Vertical, Pol::Horizontal), 20.0);
    assert_eq!(pol_loss_db(Pol::Vertical, Pol::CircularRight), 3.0);
    assert_eq!(pol_loss_db(Pol::CircularLeft, Pol::CircularRight), 20.0);
}

#[test]
fn ground_wave() {
    // medium wave over sea carries much further than over dry ground
    let sea = ground_wave_loss_db(1.0, 200.0, Ground::Sea, Pol::Vertical, 2.0, 2.0);
    let dry = ground_wave_loss_db(1.0, 200.0, Ground::Dry, Pol::Vertical, 2.0, 2.0);
    assert!(dry > sea + 10.0);
    assert!(sea >= fspl_db(1.0, 200.0));
    let f = ground_wave_factor(1.0, 10.0, Ground::Average, Pol::Vertical);
    assert!(f > 0.0 && f <= 1.0);
}

#[test]
fn geodesy() {
    assert!((great_circle_km(0.0, 0.0, 0.0, 90.0) - RE_KM * PI / 2.0).abs() < 1e-6);
    assert!((bearing_deg(0.0, 0.0, 0.0, 10.0) - 90.0).abs() < 1e-9);
    let (la, lo) = destination(54.0, 25.0, 270.0, 500.0);
    assert!((great_circle_km(54.0, 25.0, la, lo) - 500.0).abs() < 1e-6);
    assert!((sfi_to_sunspot(63.7 + 0.728 * 100.0 + 0.00089 * 1e4) - 100.0).abs() < 1e-6);
    assert!((solar_cos_zenith(0.0, 0.0, 2026, 3, 21, 12.0) - 1.0).abs() < 0.01);
}
