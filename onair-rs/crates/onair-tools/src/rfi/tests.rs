// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::util::Rng;

/// A flat sweep at -100 dB with noise, 0..30 MHz, 5 kHz bins.
fn flat(seed: u64) -> Sweep {
    let mut rng = Rng::new(seed);
    let n = 6000;
    let db: Vec<f32> = (0..n).map(|_| -100.0 + rng.gauss() as f32 * 0.7).collect();
    Sweep {
        start_hz: 0.0,
        bin_hz: 5e3,
        time_sec: seed as f64,
        floor_db: vec![-100.0; n],
        floor_overall_db: -100.0,
        db,
    }
}

fn add_spur(s: &mut Sweep, hz: f64, db: f32) {
    let i = (hz / s.bin_hz).round() as usize;
    s.db[i] = s.db[i].max(-100.0 + db);
}

#[test]
fn spurs_and_comb_give_a_switching_supply() {
    let mut s = flat(1);
    for k in 0..12 {
        add_spur(&mut s, 2.0e6 + k as f64 * 65e3, 20.0);
    }
    add_spur(&mut s, 25e6, 30.0); // a clock harmonic
    let sp = find_spurs(&s, &SpurConfig::default());
    assert_eq!(sp.len(), 13, "{sp:?}");
    let c = find_comb(&sp, s.bin_hz);
    assert!(c.ok() && (c.spacing_hz - 65e3).abs() < 100.0, "{c:?}");
    let f = classify(&sp, &[], s.bin_hz);
    assert_eq!(f[0].kind, Kind::SwitchingSupply);
    assert_eq!(f[0].count, 12);
    let leak = f.iter().find(|f| f.kind == Kind::LoLeak).unwrap();
    assert_eq!(leak.clock_hz, 25e6);
}

#[test]
fn hump_with_ham_notches_is_powerline() {
    let mut s = flat(2);
    for i in 0..s.bins() {
        let f = s.freq_of(i);
        let in_ham = HAM.iter().any(|b| f >= b.0 && f <= b.1);
        if (2.5e6..25e6).contains(&f) && !in_ham {
            s.db[i] += 12.0;
        }
    }
    let h = find_humps(&s, &[], 4.0, 400e3);
    assert!(!h.is_empty());
    let f = classify(&[], &h, s.bin_hz);
    assert!(
        f.iter()
            .any(|f| f.kind == Kind::Powerline && f.ham_notches >= 2),
        "{f:?} {h:?}"
    );
}

#[test]
fn monitor_learns_alerts_and_clears() {
    let mut m = Monitor::new(MonitorConfig::default());
    for k in 0..5 {
        assert!(m.add(&flat(10 + k)).is_empty());
    }
    assert!(!m.learning());
    let mut s = flat(20);
    add_spur(&mut s, 7.3e6, 25.0);
    assert!(m.add(&s).is_empty()); // seen once
    let mut s = flat(21);
    add_spur(&mut s, 7.3e6, 25.0);
    let a = m.add(&s);
    assert_eq!(a.len(), 1);
    assert_eq!(a[0].kind_of_alert, AlertType::NewSpur);
    assert!((a[0].freq_hz - 7.3e6).abs() < 3e3);
    // Floor rise.
    let mut raised = Vec::new();
    for k in 0..2 {
        let mut s = flat(30 + k);
        s.floor_overall_db = -94.0;
        add_spur(&mut s, 7.3e6, 25.0);
        raised.extend(m.add(&s));
    }
    assert!(
        raised
            .iter()
            .any(|a| a.kind_of_alert == AlertType::FloorRise)
    );
    let mut cleared = Vec::new();
    for k in 0..3 {
        cleared.extend(m.add(&flat(40 + k)));
    }
    assert_eq!(
        cleared
            .iter()
            .filter(|a| a.kind_of_alert == AlertType::Cleared)
            .count(),
        2
    );
    assert!(m.log_csv().lines().count() >= 5);
    assert!(m.floor_csv().lines().count() > 10);
}

#[test]
fn walk_meter_and_exports() {
    let mut w = Walk::new(WalkConfig::default());
    for k in 0..6 {
        let mut s = flat(50 + k);
        s.db.iter_mut().for_each(|v| *v += 3.0 * k as f32);
        w.add(&s, Some((54.0 + k as f64 * 1e-4, 25.0)));
    }
    assert_eq!(w.trend(), 1);
    assert!(w.meter() > 0.3);
    assert_eq!(w.loudest(), Some(5));
    assert_eq!(w.gpx().matches("<wpt").count(), 6);
    assert!(w.csv().contains("54.000000,25.000000"));
    w.ignore_now();
    w.clear();
    assert!(w.readings().is_empty());
}

#[test]
fn nmea_and_time() {
    let f =
        parse_nmea("$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47").unwrap();
    assert!(f.valid && (f.lat - 48.1173).abs() < 1e-4 && (f.lon - 11.516_666).abs() < 1e-4);
    assert_eq!(f.sats, 8);
    assert!(
        parse_nmea("$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*48").is_none()
    );
    let r =
        parse_nmea("$GPRMC,123519,A,4807.038,S,01131.000,W,022.4,084.4,230394,003.1,W").unwrap();
    assert!(r.valid && r.lat < 0.0 && r.lon < 0.0);
    assert!(parse_nmea("$\u{1F600}\u{1F600}*zz").is_none());
    assert_eq!(iso_time(0.0), "1970-01-01T00:00:00Z");
    assert_eq!(iso_time(1_700_000_000.0), "2023-11-14T22:13:20Z");
}

#[test]
fn sweep_from_iq_and_bad_input() {
    let fs = 1e6;
    let mut x = crate::util::tone(65536, fs, 123e3, 0.5);
    crate::util::add_noise(&mut x, 30.0, &mut Rng::new(4));
    let s = sweep_from_clip(&x, fs, 7e6, 1024, 0.0);
    let sp = find_spurs(&s, &SpurConfig::default());
    assert!(
        sp.iter().any(|p| (p.freq_hz - 7.123e6).abs() < 2e3),
        "{sp:?}"
    );
    let mut bad = flat(1);
    bad.db[5] = f32::NAN;
    assert!(find_spurs(&bad, &SpurConfig::default()).is_empty());
    let mut m = Monitor::default();
    assert!(m.add(&bad).is_empty());
    assert!(find_comb(&[], 1.0) == Comb::default());
}

#[test]
fn fm_stations_are_broadcast_not_interference() {
    // finding B15: FM stations on a regular raster were named "switching
    // power supply" and "LED lamp". 88-108 MHz, 2 kHz bins, a station every
    // 400 kHz, 25 dB over the floor in the middle and 100 kHz wide.
    let mut rng = Rng::new(9);
    let (start, bin) = (87.5e6, 2e3);
    let n = ((108.5e6 - start) / bin) as usize;
    let mut db: Vec<f32> = (0..n).map(|_| -100.0 + rng.gauss() as f32 * 0.7).collect();
    let mut st = 88.1e6;
    while st < 108e6 {
        for (i, v) in db.iter_mut().enumerate() {
            let d = (start + i as f64 * bin - st).abs();
            if d < 50e3 {
                *v = v.max(-100.0 + 25.0 * (1.0 - (d / 50e3) as f32));
            }
        }
        st += 400e3;
    }
    let s = Sweep {
        start_hz: start,
        bin_hz: bin,
        time_sec: 0.0,
        floor_db: vec![-100.0; n],
        floor_overall_db: -100.0,
        db,
    };
    let sp = find_spurs(&s, &SpurConfig::default());
    assert!(sp.len() >= 40, "{} {sp:?}", sp.len());
    let f = classify(&sp, &[], s.bin_hz);
    assert!(!f.is_empty());
    assert!(f.iter().all(|f| f.kind == Kind::Broadcast), "{f:?}");
    // a hump of the band with a station in it is the station
    let h = [Hump {
        start_hz: 88.0e6,
        stop_hz: 88.5e6,
        rise_db: 6.0,
        ..Default::default()
    }];
    let f = classify(&sp, &h, s.bin_hz);
    assert!(f.iter().all(|f| f.kind == Kind::Broadcast), "{f:?}");
    // the same comb outside the band is still a switching supply
    let moved: Vec<Spur> = sp
        .iter()
        .map(|x| Spur {
            freq_hz: x.freq_hz - 60e6,
            ..*x
        })
        .collect();
    let f = classify(&moved, &[], s.bin_hz);
    assert!(f.iter().any(|f| f.kind == Kind::SwitchingSupply), "{f:?}");
}
