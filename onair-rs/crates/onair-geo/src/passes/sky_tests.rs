// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

// ISS (ZARYA), elements of 2020-07-12 (the example of the sgp4 crate).
const ISS1: &str = "1 25544U 98067A   20194.88612269 -.00002218  00000-0 -31515-4 0  9992";
const ISS2: &str = "2 25544  51.6461 221.2784 0001413  89.1723 280.4612 15.49507896236008";

const VNO: Observer = Observer {
    lat_deg: 54.69,
    lon_deg: 25.28,
    alt_km: 0.0,
};

#[test]
fn sky_plot_positions() {
    let near = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).abs() < 1e-9 && (a.1 - b.1).abs() < 1e-9;
    assert!(
        near(sky_xy(0.0, 90.0), (0.0, 0.0)),
        "the zenith is the centre"
    );
    assert!(
        near(sky_xy(0.0, 0.0), (0.0, -1.0)),
        "north on the horizon is up"
    );
    assert!(near(sky_xy(90.0, 0.0), (1.0, 0.0)), "east is to the right");
    assert!(near(sky_xy(180.0, 45.0), (0.0, 0.5)));
    assert!(
        near(sky_xy(270.0, -20.0), (-1.0, 0.0)),
        "below the horizon stays on it"
    );
}

#[test]
fn track_of_a_pass_and_the_armed_pass() {
    let s = Satellite::from_tle(Some("ISS"), ISS1, ISS2).unwrap();
    let t0 = s.epoch_unix;
    let p = find_passes_peak(&s, &VNO, t0, t0 + 86400.0, 0.0, 20.0)[0];
    let tr = pass_track(&s, &VNO, &p, 50);
    assert_eq!(tr.len(), 50);
    let top = tr.iter().map(|x| x.1).fold(f64::MIN, f64::max);
    assert!((top - p.max_el_deg).abs() < 2.0, "{top} {}", p.max_el_deg);
    assert!(
        tr[0].1.abs() < 1.0 && tr[49].1.abs() < 1.0,
        "the ends are on the horizon"
    );
    assert!((tr[0].0 - p.aos_az_deg).abs() < 2.0);

    let f = 145.8e6;
    let mut t = PassTracker::new(s.norad, p, f, 100.0);
    assert!(
        matches!(t.step(&s, &VNO, p.aos - 90.0), TrackStep::Waiting(w) if (w - 90.0).abs() < 1e-6)
    );
    assert!(!t.started());
    // at the rise the satellite comes nearer: the frequency is higher
    let TrackStep::Start(hz) = t.step(&s, &VNO, p.aos + 1.0) else {
        panic!("no start")
    };
    assert!(hz > f + 1000.0 && hz < f + 4000.0, "{}", hz - f);
    assert!(t.started());
    assert_eq!(
        t.step(&s, &VNO, p.aos + 1.01),
        TrackStep::Hold,
        "inside the tolerance"
    );
    // near the set it goes away: the frequency is lower
    let TrackStep::Retune(hz) = t.step(&s, &VNO, p.los - 1.0) else {
        panic!("no retune")
    };
    assert!(hz < f - 1000.0, "{}", hz - f);
    assert_eq!(t.retunes(), 2);
    assert_eq!(t.step(&s, &VNO, p.los + 0.5), TrackStep::Done);
}
