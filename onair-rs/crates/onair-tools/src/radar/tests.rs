// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests (port of `tests/radar/test_passive_radar.cpp`): cancellation
//! depth, range and Doppler accuracy, detection and false alarms against
//! the simulator, tracking of a moving target, range ellipses, the file
//! sources and the CSV.

use super::*;
use crate::util::Rng;

fn cpi(s: &mut PassiveSimSource, n: usize) -> (Vec<Cd>, Vec<Cd>) {
    s.read(n).unwrap()
}

/// True when a detection lies within 1.5 range bins and 3 Hz of the truth.
fn trial(level_db: f64, seed: u64, fm: bool) -> bool {
    let mut g = Rng::new(seed * 7 + 3);
    let t = SimTarget {
        range_m: 30e3 + 20e3 * g.u01(),
        rate_mps: if g.u01() < 0.5 { -1.0 } else { 1.0 } * (40.0 + 140.0 * g.u01()),
        level_db,
    };
    let mut src = PassiveSimSource::new(PassiveSimConfig {
        seed,
        fm,
        targets: vec![t],
        ..Default::default()
    });
    let rc = RadarConfig::default();
    let mut rad = PassiveRadar::new(rc);
    let (r, s) = cpi(&mut src, rc.caf.cpi_samples());
    let mid = 0.5 * rc.caf.cpi_samples() as f64 / 250e3;
    let res = rad.process(&r, s, 0.0);
    let (tr, tf) = (t.range_m + t.rate_mps * mid, -t.rate_mps / rc.caf.lambda());
    res.dets.iter().any(|d| {
        (d.range_m - tr).abs() < 1.5 * rc.caf.range_step_m() && (d.doppler_hz - tf).abs() < 3.0
    })
}

#[test]
fn cancellation_depth() {
    let mut src = PassiveSimSource::new(PassiveSimConfig {
        seed: 5,
        ..Default::default()
    });
    let (r, s) = cpi(&mut src, 128_000);
    let (mut a, mut b) = (s.clone(), s);
    let e = cancel_eca(&r, &mut a, 12);
    let n = cancel_nlms(&r, &mut b, 12, 0.5, 2);
    assert!(e > 50.0, "ECA depth {e:.1}");
    assert!(n > 25.0, "NLMS depth {n:.1}");
    assert_eq!(cancel_eca(&r[..10], &mut a[..10], 12), 0.0, "too short");
}

#[test]
fn detection_probability_and_false_alarms() {
    let trials = 6;
    for (lv, fm_min, ofdm_min) in [(-80.0, trials - 1, trials - 1), (-90.0, trials - 1, 0)] {
        let fm = (0..trials).filter(|k| trial(lv, 100 + k, true)).count() as u64;
        let of = (0..trials).filter(|k| trial(lv, 200 + k, false)).count() as u64;
        assert!(
            fm >= fm_min && of >= ofdm_min,
            "level {lv}: FM {fm}, OFDM {of} of {trials}"
        );
    }
    let weak = (0..trials).filter(|k| trial(-110.0, 100 + k, true)).count() as u64;
    assert!(
        weak <= trials / 2,
        "110 dB down must not be reliably detected ({weak})"
    );
    let mut total = 0;
    for k in 0..8 {
        let mut src = PassiveSimSource::new(PassiveSimConfig {
            seed: 900 + k,
            fm: k % 2 == 0,
            ..Default::default()
        });
        let mut rad = PassiveRadar::new(RadarConfig::default());
        let (r, s) = cpi(&mut src, rad.cfg.caf.cpi_samples());
        total += rad.process(&r, s, 0.0).dets.len();
    }
    assert!(total <= 2, "false alarms: {total}");
}

#[test]
fn a_moving_target_is_tracked() {
    let t = SimTarget {
        range_m: 42e3,
        rate_mps: -150.0,
        level_db: -78.0,
    };
    let mut src = PassiveSimSource::new(PassiveSimConfig {
        seed: 41,
        targets: vec![t],
        ..Default::default()
    });
    let mut rad = PassiveRadar::new(RadarConfig::default());
    let n = rad.cfg.caf.cpi_samples();
    let cpi_s = n as f64 / 250e3;
    let mut last = RadarResult::default();
    for _ in 0..10 {
        let (r, s) = cpi(&mut src, n);
        last = rad.process(&r, s, 0.0);
    }
    assert_eq!(last.doppler_row.len(), 512);
    let conf: Vec<&Track> = rad
        .tracker()
        .tracks()
        .iter()
        .filter(|k| k.confirmed)
        .collect();
    assert_eq!(conf.len(), 1, "{:?}", rad.tracker().tracks());
    let k = conf[0];
    assert!(
        (k.r - (t.range_m + t.rate_mps * 9.5 * cpi_s)).abs() < 1500.0,
        "range {}",
        k.r
    );
    assert!((k.rdot - t.rate_mps).abs() < 15.0, "rate {}", k.rdot);
    assert!(k.hits >= 8);
    let csv = tracks_csv(rad.tracker().tracks(), rad.cfg.caf.lambda());
    assert_eq!(csv.lines().count(), 2);
    rad.reset();
    assert!(rad.tracker().tracks().is_empty());
}

#[test]
fn ellipse_and_bearing() {
    let (tx, rx) = (
        LatLon {
            lat: 54.90,
            lon: 23.90,
        },
        LatLon {
            lat: 54.70,
            lon: 24.30,
        },
    );
    let (l, ex) = (distance_m(tx, rx), 25e3);
    let pts = bistatic_ellipse(tx, rx, ex, 120);
    assert_eq!(pts.len(), 120);
    let worst = pts
        .iter()
        .map(|p| (distance_m(tx, *p) + distance_m(*p, rx) - l - ex).abs())
        .fold(0.0, f64::max);
    assert!(worst < 300.0, "path error {worst:.0} m");
    assert!(bistatic_ellipse(tx, rx, -5.0, 120).is_empty());
    assert!(bearing_deg(LatLon::default(), LatLon { lat: 1.0, lon: 0.0 }).abs() < 1e-6);
}

#[test]
fn file_sources_and_csv() {
    let dir = std::env::temp_dir().join(format!("rustyair-radar-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let (ra, rb, two) = (
        dir.join("ref.cf32"),
        dir.join("surv.cf32"),
        dir.join("two.cf32"),
    );
    let (mut a, mut b, mut c) = (Vec::new(), Vec::new(), Vec::new());
    for i in 0..100 {
        let (x, y) = ([i as f32, 1.0], [-(i as f32), 2.0]);
        for v in x {
            a.extend(v.to_le_bytes());
        }
        for v in y {
            b.extend(v.to_le_bytes());
        }
        for v in x.iter().chain(&y) {
            c.extend(v.to_le_bytes());
        }
    }
    std::fs::write(&ra, a).unwrap();
    std::fs::write(&rb, b).unwrap();
    std::fs::write(&two, c).unwrap();
    let mut s = TwoFiles::open(&ra, &rb).unwrap();
    let (r, v) = s.read(60).unwrap();
    assert_eq!((r.len(), v[5]), (60, Cd::new(-5.0, 2.0)));
    assert_eq!(s.read(60).unwrap().0.len(), 40, "short read at the end");
    assert!(s.read(60).is_none());
    let mut t = TwoChannelFile::open(&two).unwrap();
    let (r, v) = t.read(100).unwrap();
    assert_eq!((r[7], v[7]), (Cd::new(7.0, 1.0), Cd::new(-7.0, 2.0)));
    assert!(TwoFiles::open(&dir.join("missing"), &rb).is_err());
    let _ = std::fs::remove_dir_all(dir);
    let k = |id, r, rdot, snr_db, confirmed| Track {
        id,
        r,
        rdot,
        snr_db,
        confirmed,
        ..Track::default()
    };
    let csv = tracks_csv(
        &[
            k(1, 42e3, -120.0, 18.0, true),
            k(2, 55e3, 30.0, 12.0, true),
            k(3, 60e3, 0.0, 0.0, false),
        ],
        3.0,
    );
    assert_eq!(
        csv,
        "track,range_km,rate_mps,doppler_hz,snr_db\n1,42.0,-120,+40.0,18\n2,55.0,+30,-10.0,12\n"
    );
}
