// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn fix(l: &str) -> String {
    let mut l: String = l.to_owned();
    while l.len() < 68 {
        l.push(' ');
    }
    l.truncate(68);
    let s: u32 = l
        .bytes()
        .map(|c| match c {
            b'0'..=b'9' => u32::from(c - b'0'),
            b'-' => 1,
            _ => 0,
        })
        .sum();
    l.push(char::from(b'0' + (s % 10) as u8));
    l
}

fn noaa() -> (String, String) {
    (
        fix("1 33591U 09005A   24275.50000000  .00000100  00000-0  70000-4 0  999"),
        fix("2 33591  99.1000 300.0000 0013000 200.0000 160.0000 14.12500000800000"),
    )
}

// ISS (ZARYA), elements of 2020-07-12 (the example of the sgp4 crate).
const ISS1: &str = "1 25544U 98067A   20194.88612269 -.00002218  00000-0 -31515-4 0  9992";
const ISS2: &str = "2 25544  51.6461 221.2784 0001413  89.1723 280.4612 15.49507896236008";

fn dist(a: [f64; 3], b: [f64; 3]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

#[test]
fn vallado_vectors() {
    let s = Satellite::from_tle(
        Some("VANGUARD 1"),
        "1 00005U 58002B   00179.78495062  .00000023  00000-0  28098-4 0  4753",
        "2 00005  34.2682 348.7242 1859667 331.7664  19.3264 10.82419157413667",
    )
    .unwrap();
    assert_eq!(s.norad, 5);
    let (r, v) = s.teme(s.epoch_unix).unwrap();
    assert!(
        dist(r, [7022.46529266, -1400.08296755, 0.03995155]) < 0.01,
        "{r:?}"
    );
    assert!(dist(v, [1.893841015, 6.405893759, 4.534807250]) < 1e-5);
    let (r, _) = s.teme(s.epoch_unix + 360.0 * 60.0).unwrap();
    assert!(
        dist(r, [-7154.03120202, -3783.17682504, -3536.19412294]) < 0.01,
        "{r:?}"
    );
}

#[test]
fn parsing() {
    let (l1, l2) = noaa();
    let mut bad = l2.clone().into_bytes();
    bad[68] = b'0' + (bad[68] - b'0' + 1) % 10;
    let bad = String::from_utf8(bad).unwrap();
    let text = format!("NOAA 19\r\n{l1}\r\n{l2}\r\n\r\n{l1}\n{bad}\nISS (ZARYA)\n{ISS1}\n{ISS2}\n");
    let v = parse_tle_text(&text);
    assert_eq!(v.len(), 2);
    assert_eq!(v[0].name, "NOAA 19");
    assert_eq!(v[1].norad, 25544);
    assert!(Satellite::from_tle(None, &l1, &bad).is_none());
    assert!(parse_tle_text("").is_empty());
    assert!(parse_tle_text("1 x\n2 y\n").is_empty());
    assert_eq!(Satellite::from_tle(None, &l1, &l2).unwrap().name, "33591");
}

#[test]
fn time_and_geo() {
    assert!((gmst(946_728_000.0) / DEG - 280.460_618_37).abs() < 1e-6);
    let o = Observer {
        lat_deg: 54.687,
        lon_deg: 25.280,
        alt_km: 0.15,
    };
    let l = geo_look(&o, 19.2).unwrap();
    assert!(l.el_deg > 22.0 && l.el_deg < 38.0 && l.az_deg > 175.0 && l.az_deg < 195.0);
    assert!((footprint_radius_km(850.0, 0.0) - 3200.0).abs() < 100.0);
    assert!(footprint_radius_km(850.0, 10.0) < footprint_radius_km(850.0, 0.0));
    assert_eq!(footprint_radius_km(-1.0, 0.0), 0.0);
}

#[test]
fn overhead_pass_and_doppler() {
    let (l1, l2) = noaa();
    let s = Satellite::from_tle(Some("NOAA 19"), &l1, &l2).unwrap();
    let t = s.epoch_unix + 0.3 * 86400.0 + 1234.5;
    let (la, lo, alt) = sub_point(&s, t).unwrap();
    assert!(alt > 800.0 && alt < 900.0, "{alt}");
    let o = Observer {
        lat_deg: la,
        lon_deg: lo,
        alt_km: 0.0,
    };
    let ps = find_passes(&s, &o, t - 3600.0, t + 3600.0, 0.0);
    let p = ps.iter().find(|p| p.aos <= t && p.los >= t).unwrap();
    assert!((p.tca - t).abs() < 30.0, "{}", p.tca - t);
    assert!(p.max_el_deg > 85.0);
    assert!(p.duration() > 13.0 * 60.0 && p.duration() < 17.0 * 60.0);
    let mut scan = 0.0;
    let mut x = t;
    while x > t - 1800.0 {
        if look_at(&s, &o, x).unwrap().el_deg < 0.0 {
            scan = x + 1.0;
            break;
        }
        x -= 1.0;
    }
    assert!((scan - p.aos).abs() < 2.0, "{} {}", scan, p.aos);
    let opp = ((p.los_az_deg - p.aos_az_deg + 360.0) % 360.0 - 180.0).abs();
    assert!(opp < 20.0);
    let d = |t| doppler_hz(137.1e6, look_at(&s, &o, t).unwrap().range_rate_kms);
    assert!(
        (2500.0..3500.0).contains(&d(p.aos + 5.0)),
        "{}",
        d(p.aos + 5.0)
    );
    assert!((-3500.0..-2500.0).contains(&d(p.los - 5.0)));
    assert!(d(p.tca).abs() < 150.0);
    // the range rate is the slope of the range
    let r = |t| look_at(&s, &o, t).unwrap();
    let slope = r(p.aos + 60.5).range_km - r(p.aos + 59.5).range_km;
    assert!((slope - r(p.aos + 60.0).range_rate_kms).abs() < 0.005);
    // the Doppler follower retunes only when the shift moved
    let mut f = DopplerFollower::new(137.1e6, 150.0);
    let mut n = 0;
    let mut tt = p.aos;
    while tt < p.los {
        if let Some(hz) = f.step(&s, &o, tt) {
            assert!((hz - 137.1e6).abs() < 4000.0);
            n += 1;
        }
        tt += 1.0;
    }
    assert!(n > 20 && n < 200, "{n} retunes");
    // ground track
    let (tr, now) = ground_track(&s, t, 10.0, 10.0, 1.0);
    assert_eq!(tr.len(), 21);
    assert_eq!(now, 10);
    assert!((tr[now].0 - la).abs() < 1e-6);
}

#[test]
fn a_day_of_passes() {
    let (l1, l2) = noaa();
    let s = Satellite::from_tle(None, &l1, &l2).unwrap();
    let vno = Observer {
        lat_deg: 54.69,
        lon_deg: 25.28,
        alt_km: 0.0,
    };
    let t0 = s.epoch_unix;
    let day = find_passes(&s, &vno, t0, t0 + 86400.0, 0.0);
    assert!((4..=12).contains(&day.len()), "{}", day.len());
    for (i, p) in day.iter().enumerate() {
        assert!(p.los > p.aos && p.tca >= p.aos && p.tca <= p.los && p.max_el_deg >= 0.0);
        if i > 0 {
            assert!(p.aos > day[i - 1].los);
        }
    }
    let high = find_passes_peak(&s, &vno, t0, t0 + 86400.0, 0.0, 20.0);
    assert!(high.len() < day.len());
    assert!(high.iter().all(|p| p.max_el_deg >= 20.0));
    // the observer's height: a little lower in the sky, rises later
    let p0 = day.iter().find(|p| p.aos > t0 + 60.0).unwrap();
    let hi = Observer { alt_km: 2.0, ..vno };
    let tm = p0.aos + (p0.tca - p0.aos) * 0.3;
    let (lg, lh) = (
        look_at(&s, &vno, tm).unwrap(),
        look_at(&s, &hi, tm).unwrap(),
    );
    assert!(lh.el_deg < lg.el_deg && lg.el_deg - lh.el_deg < 0.5);
    assert!(lh.range_km < lg.range_km);
    let ph = find_passes(&s, &hi, t0, t0 + 86400.0, 0.0);
    let k = match_pass(p0, &ph, 300.0).unwrap();
    assert!(ph[k].aos > p0.aos && ph[k].los < p0.los);
}

#[test]
fn iss_pass_over_vilnius() {
    let s = Satellite::from_tle(Some("ISS (ZARYA)"), ISS1, ISS2).unwrap();
    assert!((s.period_min() - 92.9).abs() < 0.5);
    let vno = Observer {
        lat_deg: 54.687,
        lon_deg: 25.280,
        alt_km: 0.1,
    };
    let t0 = s.epoch_unix;
    let ps = find_passes(&s, &vno, t0, t0 + 2.0 * 86400.0, 0.0);
    // 51.6 degrees inclination: Vilnius at 54.7 N sees 4 to 7 passes a day
    assert!((6..=16).contains(&ps.len()), "{}", ps.len());
    for p in &ps {
        assert!(p.duration() < 12.0 * 60.0 && p.max_el_deg < 90.0);
        // the ISS never stands far north of the observer's zenith: it culminates in the south half
        let tca = look_at(&s, &vno, p.tca).unwrap();
        assert!(tca.az_deg > 90.0 && tca.az_deg < 270.0, "{}", tca.az_deg);
        // and the observer is in the footprint at the culmination
        let (la, lo, alt) = sub_point(&s, p.tca).unwrap();
        let (km, _) = crate::locator::great_circle(vno.lat_deg, vno.lon_deg, la, lo);
        assert!(km <= footprint_radius_km(alt, 0.0) + 50.0);
        assert!((380.0..450.0).contains(&alt));
    }
    // the Doppler of 145.8 MHz stays within 3.7 kHz
    let p = ps[0];
    let mut t = p.aos;
    while t < p.los {
        let d = doppler_hz(145.8e6, look_at(&s, &vno, t).unwrap().range_rate_kms);
        assert!(d.abs() < 3700.0, "{d}");
        t += 10.0;
    }
}

#[test]
fn freshness_and_update_rules() {
    assert_eq!(tle_freshness(1.0), TleFresh::Fresh);
    assert_eq!(tle_freshness(5.0), TleFresh::Ageing);
    assert_eq!(tle_freshness(20.0), TleFresh::Stale);
    assert_eq!(tle_freshness(31.0), TleFresh::Expired);
    assert_eq!(tle_freshness(-5.0), TleFresh::Expired);
    let (day, six) = (86400.0, 6.0 * 3600.0);
    assert!(tle_update_due(1e9, None, None, day, six));
    assert!(!tle_update_due(
        1e9,
        Some(1e9 - 3600.0),
        Some(1e9 - 3600.0),
        day,
        six
    ));
    assert!(tle_update_due(
        1e9,
        Some(1e9 - day),
        Some(1e9 - day),
        day,
        six
    ));
    assert!(!tle_update_due(1e9, None, Some(1e9 - 3600.0), day, six));
    assert!(
        tle_update_due(1e9, Some(1e9 + 1e5), None, day, six),
        "clock set back"
    );
}

#[test]
fn bad_input_does_not_panic() {
    let s = Satellite::from_tle(None, ISS1, ISS2).unwrap();
    let o = Observer::default();
    assert!(look_at(&s, &o, f64::NAN).is_none());
    assert!(find_passes(&s, &o, 10.0, 5.0, 0.0).is_empty());
    assert!(find_passes(&s, &o, 0.0, f64::INFINITY, 0.0).is_empty());
    // far in the future the orbit has decayed: no panic, few or no passes
    let _ = find_passes(
        &s,
        &o,
        s.epoch_unix + 3e8,
        s.epoch_unix + 3e8 + 86400.0,
        0.0,
    );
    assert!(ground_track(&s, 0.0, 1.0, 1.0, 0.0).0.is_empty());
}
