// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn schedule_arithmetic() {
    // slot 0 at 00:00:00 of the cycle: 4U1UN on 14.100, YV5B on 18.110 (it stepped up from 14.100)
    assert_eq!(ncdxf_beacon_at(0, 0.0), 0);
    assert_eq!(ncdxf_beacon_at(1, 5.0), 17);
    assert_eq!(ncdxf_beacon_at(0, 179.9), 17);
    assert_eq!(ncdxf_beacon_at(4, 40.0), 0);
    assert_eq!(ncdxf_slot_at(-5.0), 17);
    // 4U1UN on 28.200 at slot 4: 40 s into the cycle
    assert_eq!(
        ncdxf_next_start(0, 4, 1000.0 * 180.0 + 1.0),
        1000.0 * 180.0 + 40.0
    );
    assert_eq!(ncdxf_next_start(0, 0, 1000.0 * 180.0 + 1.0), 1001.0 * 180.0);
    assert_eq!(band_index_of(14100.0), 4);
    assert_eq!(BAND_NAMES[band_index_of(3594.7)], "other below 10 MHz");
}

#[test]
fn default_list_and_json() {
    let d = default_beacons();
    assert_eq!(d.len(), 90 + 8 + 72);
    assert!(
        d.iter()
            .any(|b| b.name.starts_with("4U1UN") && b.khz == 28200.0)
    );
    assert_eq!(
        d.iter()
            .filter(|b| b.kind == Kind::Letter && b.uncertain)
            .count(),
        3
    );
    let j = to_json(&d);
    let back = from_json(&j).unwrap();
    assert_eq!(back.len(), d.len());
    for (a, b) in d.iter().zip(&back) {
        assert_eq!(a.name, b.name);
        assert!((a.khz - b.khz).abs() < 1e-3);
        assert_eq!(
            (a.kind, a.letter, a.ncdxf_idx, a.ncdxf_band, a.dash_idx),
            (b.kind, b.letter, b.ncdxf_idx, b.ncdxf_band, b.dash_idx)
        );
    }
    assert!(from_json("[]").is_err());
    assert!(from_json("{\"beacons\": [{\"name\": \"x\"}]}").is_err());
    assert!(
        from_json("{\"beacons\": [{\"khz\": 7000, \"pattern\": \"letter\", \"letter\": \"Z\"}]}")
            .is_err()
    );
    assert!(from_json("{\"beacons\": [{\"khz\": 7000, \"pattern\": \"ncdxf\"}]}").is_err());
    let one =
        from_json("{\"x\": [1, {\"a\": 2}], \"beacons\": [{\"mhz\": \"7.0395\", \"lat\": 10}]}")
            .unwrap();
    assert_eq!(one[0].kind, Kind::Carrier);
    assert!((one[0].khz - 7039.5).abs() < 1e-9 && one[0].name == "7039.5 kHz");
}

#[test]
fn centres_cover_the_list() {
    let d = default_beacons();
    let c = plan_centres(&d, 10e6, None);
    let mut seen = vec![false; d.len()];
    for x in &c {
        for &bi in &x.beacons {
            seen[bi] = true;
            assert!((d[bi].khz * 1e3 - x.center_hz).abs() <= 0.4 * 10e6 - 3000.0);
        }
        assert!(x.center_hz >= 100e3);
    }
    assert!(seen.iter().all(|&s| s));
    assert!(c.len() <= 4, "{} centres", c.len());
    let n = plan_centres(&d, 2.4e6, Some(Kind::Ncdxf));
    assert_eq!(n.len(), 5);
}
