// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the field analysers: NAVTEX, water meters, ADS-B manoeuvres
//! and the feed from the decodes.

use super::navtex_parse::{cancel_refs, numbers, own_refs, self_expiry, title_of};
use super::*;
use crate::insight::Hub;
use rusty_air_sdr_core::{Decode, ModeId};

/// 2024-11-11 12:00:00 UTC.
const NOV11: i64 = 1_731_326_400;

#[test]
fn navtex_references_and_times() {
    assert_eq!(numbers("NAV WARN 081/24 AND 0123/2024 WZ 1093 X12/24"), vec!["81/24", "123/24", "WZ1093"]);
    assert_eq!(own_refs("111200 UTC NOV 24\nNAV WARN 123/24\nCANCEL 99/24\nFOURTH 5/24"), vec!["123/24"]);
    let c = cancel_refs("CANCEL NAV WARN 123/24 AND 124/24. CANCEL THIS MSG 241800 UTC NOV 24\nCANCELS EA42 TODAY");
    assert_eq!(c.into_iter().collect::<Vec<_>>(), vec!["123/24", "124/24", "EA42"]);
    // 24 November 2024 18:00 UTC
    assert_eq!(self_expiry("TEXT. CANCEL THIS MSG 241800 UTC NOV 24", NOV11), Some(1_732_471_200));
    // no month: the next such day after the reception
    assert_eq!(self_expiry("CANCEL THIS MSG 051200Z", NOV11), Some(1_733_400_000));
    assert_eq!(self_expiry("CANCEL THIS MSG 321200 UTC", NOV11), None);
    assert_eq!(self_expiry("NOTHING", NOV11), None);
    assert_eq!(title_of("\n111200 UTC NOV 24\n  NAV WARN 123/24 \nBUOY ADRIFT"), "NAV WARN 123/24");
}

#[test]
fn navtex_in_force_set() {
    use NavtexChangeKind::*;
    let mut n = NavtexInForce::default();
    let mut out = Vec::new();
    let w1 = "111200 UTC NOV 24\nNAV WARN 123/24\nBUOY ADRIFT IN POSITION 54-30N 010-20E";
    n.add('E', 'A', "EA42", w1, NOV11, &mut out);
    n.add('E', 'A', "EA42", w1, NOV11 + 3600, &mut out); // a repeat
    n.add('E', 'B', "EB07", "GALE WARNING\nWEST 8", NOV11, &mut out);
    n.add('E', 'A', "EA43", "NAV WARN 124/24\nLIGHT UNLIT\nCANCEL THIS MSG 121200 UTC NOV 24", NOV11, &mut out);
    n.add('E', 'E', "EE01", "WEATHER FORECAST", NOV11, &mut out); // not a warning
    n.add('E', 'A', "E*44", "NAV WARN 125/24", NOV11, &mut out); // a damaged header
    assert_eq!(out.iter().map(|c| c.kind).collect::<Vec<_>>(), vec![New, New, New]);
    assert_eq!(n.total(), 3);
    assert_eq!(n.in_force('E')[0].last_rx, NOV11 + 3600);
    assert_eq!(n.in_force('E')[0].refs, vec!["123/24", "EA42"]);
    assert_eq!(n.stations(), vec!['E']);
    // a cancellation by the series number
    out.clear();
    n.add('E', 'A', "EA50", "NAV WARN 130/24\nCANCEL NAV WARN 123/24", NOV11 + 7200, &mut out);
    assert_eq!(out.iter().map(|c| c.kind).collect::<Vec<_>>(), vec![Cancelled, New]);
    assert_eq!((out[0].w.header.as_str(), out[0].by.as_str()), ("EA42", "EA50"));
    // the own expiry time and the assumed lifetime of the weather warning
    out.clear();
    n.tick(NOV11 + 86400 + 60, &mut out);
    let mut kinds: Vec<(String, NavtexChangeKind)> = out.iter().map(|c| (c.w.header.clone(), c.kind)).collect();
    kinds.sort_by(|a, b| a.0.cmp(&b.0));
    assert_eq!(kinds, vec![("EA43".to_string(), Expired), ("EB07".to_string(), Aged)]);
    // an in-force list that does not name 130/24
    out.clear();
    n.add('E', 'A', "EA51", "NAV WARN 131/24\nWRECK", NOV11 + 90_000, &mut out);
    n.add('E', 'A', "EA00", "NAV WARNINGS IN FORCE\n2024 SERIES: 131 140", NOV11 + 100_000, &mut out);
    assert_eq!(out.iter().map(|c| c.kind).collect::<Vec<_>>(), vec![New, Dropped]);
    assert_eq!(n.in_force('E').len(), 1);
    // save and load
    let mut m = NavtexInForce::default();
    assert!(!m.load("x") && m.load(&n.save()));
    assert_eq!(m.in_force('E'), n.in_force('E'));
}

#[test]
fn water_meter_night_flow_and_continuous_flow() {
    assert_eq!(litres_from(1.5, "m3"), Some(1500.0));
    assert_eq!(litres_from(7.0, "l"), Some(7.0));
    assert_eq!(litres_from(7.0, "kWh"), None);
    let day0 = 19_000 * 86400; // a midnight (UTC)
    let mut w = WaterLeakCheck::default();
    let mut out = Vec::new();
    let mut litres = 1000.0;
    // three normal days: 20 L in each hour of the day, nothing between 22:00 and 07:00
    for h in 0..(3 * 24) {
        let hour = h % 24;
        for q in 0..4 {
            if (7..22).contains(&hour) {
                litres += 5.0;
            }
            w.add(day0 + h * 3600 + q * 900, litres, &mut out);
        }
    }
    assert!(out.is_empty(), "{out:?}");
    assert_eq!(w.nights().len(), 3);
    assert!(w.nights().values().all(|f| *f == 0.0));
    assert_eq!(w.baseline_lph(19_003), Some(0.0));
    assert!(w.hours_since_quiet(day0 + 72 * 3600) < 1.0);
    // then a leak: 3 L in each hour, also at night
    for h in (3 * 24)..(5 * 24) {
        for q in 0..4 {
            litres += 0.75;
            w.add(day0 + h * 3600 + q * 900, litres, &mut out);
        }
    }
    let nights: Vec<&LeakFinding> = out.iter().filter(|f| f.kind == "leak_night").collect();
    assert_eq!(nights.len(), 2, "{out:?}");
    assert_eq!((nights[0].severity, nights[1].severity), (0, 1));
    assert!(nights[1].text.contains("second night in a row") && nights[0].text.contains("3.0 L/h"));
    assert!(out.iter().any(|f| f.kind == "leak_continuous" && f.severity == 1), "{out:?}");
    // a register that steps back starts again
    w.add(day0 + 5 * 86400 + 10, 5.0, &mut out);
    assert_eq!((w.resets(), w.readings(), w.last_litres()), (1, 1, 5.0));
    // save and load
    let mut v = WaterLeakCheck::default();
    assert!(!v.load("x") && v.load(&w.save()));
    assert_eq!((v.readings(), v.nights().len()), (1, w.nights().len()));
}

fn state(t: f64, alt: f64, vr: f64) -> AdsbManState {
    AdsbManState {
        hex: "4CA123".into(),
        callsign: "RYR1AB".into(),
        t,
        alt_ft: Some(alt),
        vrate_fpm: Some(vr),
        heading_deg: Some(90.0),
        speed_kt: Some(250.0),
        position: Some((54.0, 25.0)),
        ..Default::default()
    }
}

#[test]
fn adsb_emergency_descent_turn_and_go_around() {
    let mut w = AdsbManoeuvreWatch::default();
    let mut out = Vec::new();
    w.add(&AdsbManState { squawk: Some(7700), ..state(0.0, 30_000.0, 0.0) }, &mut out);
    w.add(&AdsbManState { squawk: Some(7700), ..state(2.0, 30_000.0, 0.0) }, &mut out);
    assert_eq!(out.len(), 1);
    assert_eq!((out[0].kind, out[0].severity), ("emergency", 2));
    assert_eq!(out[0].text, "RYR1AB (4CA123) squawks 7700 (general emergency), 30000 ft");
    // a fast descent for 8 s or more
    out.clear();
    for i in 0..6 {
        w.add(&state(10.0 + f64::from(i) * 2.0, 29_000.0 - f64::from(i) * 200.0, -6000.0), &mut out);
    }
    assert_eq!(out.iter().map(|a| (a.kind, a.severity)).collect::<Vec<_>>(), vec![("descent", 1)]);
    // a fast turn to the right: 6 deg/s
    let mut w = AdsbManoeuvreWatch::default();
    out.clear();
    for i in 0..8 {
        let t = f64::from(i) * 2.0;
        w.add(&AdsbManState { heading_deg: Some(t * 6.0), ..state(t, 10_000.0, 0.0) }, &mut out);
    }
    assert_eq!(out.len(), 1);
    assert!(out[0].kind == "turn" && out[0].text.contains("turning right at 6.0 deg/s"), "{}", out[0].text);
    // an approach to 500 ft, then a climb: a go-around
    let mut w = AdsbManoeuvreWatch::default();
    out.clear();
    for i in 0..25 {
        w.add(&state(f64::from(i) * 2.0, 2500.0 - f64::from(i) * 80.0, -800.0), &mut out);
    }
    for i in 0..10 {
        w.add(&state(50.0 + f64::from(i) * 2.0, 580.0 + f64::from(i) * 100.0, 1500.0), &mut out);
    }
    assert_eq!(out.iter().map(|a| a.kind).collect::<Vec<_>>(), vec!["go_around"], "{out:?}");
    assert_eq!(w.tracked(), 1);
    w.prune(2000.0, 900.0);
    assert_eq!(w.tracked(), 0);
    assert_eq!((squawk_meaning(7600), emergency_name(3), emergency_name(9)), ("radio failure", "minimum fuel", ""));
}

fn decode(mode: &'static str, summary: &str, fields: &[(&str, &str)]) -> Decode {
    fields.iter().fold(Decode::new(ModeId(mode), summary.to_string()), |d, (k, v)| d.field(*k, *v))
}

#[test]
fn the_hub_gives_the_decodes_to_the_field_analysers() {
    let t = 1_731_326_400.0;
    let mut hub = Hub::default();
    hub.set_station("LY1ABC", "KO24", Some((54.0, 10.0)));
    // AIS: three far ships
    for i in 0..3 {
        let mmsi = format!("21100000{i}");
        hub.feed(&decode("ais", "", &[("type", "1"), ("mmsi", &mmsi), ("lat", "54.0"), ("lon", "13.1")]), t + f64::from(i), 161.975e6);
    }
    // a base station and a long-range report do not count
    hub.feed(&decode("ais", "", &[("type", "4"), ("mmsi", "211000009"), ("lat", "54.0"), ("lon", "13.1")]), t, 161.975e6);
    assert_eq!(hub.field.ducting.far_vessels(t + 5.0).len(), 3);
    // ADS-B: the messages carry parts of the state
    hub.feed(&decode("adsb", "", &[("icao", "4CA123"), ("callsign", "RYR1AB ")]), t, 1090e6);
    hub.feed(&decode("adsb", "", &[("icao", "4CA123"), ("altitude_ft", "30000")]), t + 1.0, 1090e6);
    hub.feed(&decode("adsb", "", &[("icao", "4CA123"), ("squawk", "7700")]), t + 2.0, 1090e6);
    // NAVTEX, HFDL (these go to the schedule analyser too)
    hub.feed(&decode("sitor", "", &[("header", "EA42"), ("station", "E"), ("text", "NAV WARN 123/24\nBUOY ADRIFT")]), t, 518e3);
    let sq = &[("direction", "uplink"), ("freq_khz", "8927"), ("gs_id", "7"), ("snr_db", "9.5"), ("ground_station", "Shannon"), ("gs_lat", "52.730"), ("gs_lon", "-8.930")];
    hub.feed(&decode("hfdl", "Squitter Shannon", sq), t, 8927e3);
    assert_eq!(hub.field.hfdl.stations(), vec![7]);
    assert_eq!((hub.field.hfdl_name(7), hub.field.hfdl_position(7)), ("Shannon".to_string(), Some((52.73, -8.93))));
    assert_eq!(hub.field.navtex.total(), 1);
    // mesh, with the role of the sender
    let m = &[("type", "nodeinfo"), ("bytes", "40"), ("from", "!a1b2c3d4"), ("id", "0000002a"), ("hops", "1"), ("SF", "11"), ("bandwidth kHz", "250"), ("CR", "4/5"), ("role", "ROUTER")];
    hub.feed(&decode("meshtastic", "", m), t, 869.525e6);
    assert_eq!(hub.field.mesh.nodes()[0].role, "ROUTER");
    // LoRaWAN, in the field spelling of the two receivers
    hub.feed(&decode("lorawan_all_channels", "", &[("type", "Unconfirmed up"), ("devaddr", "26011ABC"), ("fcnt", "5"), ("sf", "9"), ("crc", "ok")]), t, 868.1e6);
    hub.feed(&decode("lorawan", "", &[("type", "Join request"), ("DevEUI", "70B3D57ED0000001"), ("SF", "12")]), t, 868.1e6);
    assert_eq!(hub.field.lorawan.devices().len(), 2);
    // a water meter: listed, and checked only when it is the user's own
    let meter = &[("manufacturer", "KAM"), ("id", "12345678"), ("type", "Cold water"), ("1. Volume", "123.456 m3")];
    hub.feed(&decode("wireless_m_bus_meters", "", meter), t, 868.95e6);
    assert_eq!(hub.field.meters().get("KAM 12345678").map(|m| (m.litres, m.mine)), Some((123_456.0, false)));
    assert!(hub.field.leak_checks().is_empty());
    hub.field.set_my_meter("KAM 12345678", true);
    hub.feed(&decode("wireless_m_bus_meters", "", meter), t + 900.0, 868.95e6);
    assert_eq!(hub.field.leak_checks().get("KAM 12345678").map(WaterLeakCheck::readings), Some(1));
    assert_eq!(hub.field.my_meters(), vec!["KAM 12345678"]);
    hub.feed(&decode("wireless_m_bus_meters", "", &[("id", "9"), ("type", "Heat"), ("1. Volume", "1 m3")]), t, 868.95e6);
    assert_eq!(hub.field.meters().len(), 1);
    // the findings
    let kinds: Vec<String> = hub.take().into_iter().map(|i| format!("{}/{}", i.area, i.kind)).collect();
    for k in ["marine/ais_ducting", "aviation/adsb_emergency", "marine/navtex_in_force", "iot/mesh_router"] {
        assert!(kinds.iter().any(|x| x == k), "{k} not in {kinds:?}");
    }
    // the kept state comes back
    let mut again = Field::default();
    for (name, text) in hub.field.save() {
        again.load(&name, &text);
    }
    assert_eq!((again.hfdl.stations(), again.navtex.total(), again.my_meters().len()), (vec![7], 1, 1));
    // HFDL listening time
    hub.field.set_hfdl_listening(&[8927]);
    hub.tick(t + 60.0, &[8927e3]);
    hub.tick(t + 120.0, &[8927e3]);
    hub.field.set_hfdl_listening(&[]);
    hub.tick(t + 180.0, &[]);
    assert_eq!(hub.field.hfdl.rate(7, 8927, HfdlPropagation::hour_of(t)), None, "60 s is less than the 10 minutes that a rate needs");
}
