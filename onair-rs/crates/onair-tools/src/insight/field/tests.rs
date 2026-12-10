// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the field analysers: ducting, HFDL, mesh, LoRaWAN, thermals.

use super::*;

const T0: f64 = 1_700_000_000.0;

#[test]
fn ducting_starts_with_far_ships_and_ends() {
    let mut d = AisDucting::default();
    let mut out = Vec::new();
    d.add(T0, 211_000_001, 54.0, 11.0, "A", 162e6, &mut out);
    assert!(out.is_empty() && d.learned() == 0, "no home: nothing is learned");
    d.set_home(Some((54.0, 10.0)));
    let horizon = d.horizon_km();
    assert!((horizon - 4.12 * (10f64.sqrt() + 5.0)).abs() < 1e-9);
    // three ships about 200 km east: two ships beyond twice the normal range start the event
    for (i, mmsi) in [211_000_001u32, 211_000_002, 211_000_003].iter().enumerate() {
        d.add(T0 + i as f64, *mmsi, 54.0, 13.1, "A", 162e6, &mut out);
    }
    assert_eq!(out.len(), 1);
    assert!(out[0].start && out[0].vessels == 2 && out[0].text.contains("towards E"), "{}", out[0].text);
    assert!(d.active() && d.record_km() > 190.0 && d.far_vessels(T0 + 10.0).len() == 3);
    // base stations, aids, SAR aircraft and the long-range channels do not count
    assert!(AisDucting::excluded(2_111_000, "A", 162e6));
    assert!(AisDucting::excluded(111_211_000, "A", 162e6));
    assert!(AisDucting::excluded(211_000_001, "base", 162e6));
    assert!(AisDucting::excluded(211_000_001, "A", 156.775e6));
    assert!(!AisDucting::excluded(211_000_001, "A", 161.975e6));
    out.clear();
    d.tick(T0 + 800.0, &mut out);
    assert!(out.is_empty());
    d.tick(T0 + 2000.0, &mut out);
    assert_eq!(out.len(), 1);
    assert!(!out[0].start && !d.active() && out[0].text.starts_with("Ducting over"));
}

#[test]
fn ducting_learns_the_normal_range() {
    let mut d = AisDucting::default();
    d.min_samples = 20;
    d.set_home(Some((54.0, 10.0)));
    let mut out = Vec::new();
    // 30 ships at 20 km: under the horizon, the horizon stays the normal range
    for i in 0..30u32 {
        d.add(T0 + f64::from(i), 211_000_000 + i, 54.0, 10.3, "A", 162e6, &mut out);
    }
    assert_eq!(d.learned(), 30);
    assert!((d.normal_km() - d.horizon_km()).abs() < 1e-9 && out.is_empty());
    // the same ship again in 10 minutes gives no new sample
    d.add(T0 + 100.0, 211_000_000, 54.0, 10.3, "A", 162e6, &mut out);
    assert_eq!(d.learned(), 30);
}

#[test]
fn hfdl_rates_best_frequency_and_station_up() {
    let mut p = HfdlPropagation::default();
    let h = HfdlPropagation::hour_of(T0);
    assert_eq!(p.rate(1, 8927, h), None);
    // 640 s of listening: 20 squitters possible; 10 heard on 8927, 2 on 11184
    for i in 0..64 {
        p.listened(T0 + f64::from(i) * 10.0, &[8927, 11184], 10.0);
    }
    for i in 0..10 {
        assert_eq!(p.heard(T0 + f64::from(i) * 32.0, 1, 8927, 10.0, true), None);
    }
    p.heard(T0 + 5.0, 1, 11184, 4.0, true);
    p.heard(T0 + 37.0, 1, 11184, 6.0, true);
    p.heard(T0 + 40.0, 1, 11184, 6.0, false);
    assert_eq!(p.rate(1, 8927, h), Some(0.5));
    assert_eq!(p.rate(1, 11184, h), Some(0.1));
    assert_eq!(p.rate(2, 8927, h), Some(0.0));
    assert!((p.mean_snr(1, 11184, h) - 5.0).abs() < 1e-9);
    assert_eq!(p.best(1, h).khz, 8927);
    assert_eq!(p.best_frequency(h).khz, 8927);
    assert_eq!(p.best(9, h).khz, 0);
    assert_eq!(p.hours_heard(1, 0.05), vec![h]);
    assert_eq!(p.last24(1, T0 + 600.0), 1);
    assert_eq!(p.stations(), vec![1]);
    // silent for 7 h: the station is "up" again
    let up = p.heard(T0 + 7.0 * 3600.0, 1, 8927, 9.0, true).unwrap();
    assert!(up.gs_id == 1 && up.khz == 8927 && up.silent_sec > 6.0 * 3600.0);
    assert_eq!(p.last24(1, T0 + 7.0 * 3600.0) & 1, 1);
    // save and load
    let mut q = HfdlPropagation::default();
    assert!(!q.load("something else"));
    assert!(q.load(&p.save()));
    assert_eq!(q.rate(1, 8927, h), Some(0.5));
    assert_eq!(q.last_heard(1), (T0 + 7.0 * 3600.0).floor());
    assert!(q.load("hfdlprop 1\nL x y z\nC 1 2 99 4 5\nT -1 nan\n"), "bad lines are ignored");
}

#[test]
fn lora_airtime_matches_the_semtech_formula() {
    // SF7, 125 kHz, CR 4/5, 10 bytes, preamble 8, CRC on: 41.216 ms (Semtech calculator)
    assert!((lora_airtime(7, 125e3, 5, 10, 8) - 0.041_216).abs() < 1e-6);
    // SF12, 125 kHz (low data rate optimisation on), 10 bytes: 991.232 ms
    assert!((lora_airtime(12, 125e3, 5, 10, 8) - 0.991_232).abs() < 1e-6);
    assert_eq!(lora_airtime(4, 125e3, 5, 10, 8), 0.0);
    assert_eq!(lora_airtime(7, 0.0, 5, 10, 8), 0.0);
}

#[test]
fn mesh_census_counts_packets_once_and_reports_routers_and_busy() {
    let mut c = MeshCensus::default();
    let mut out = Vec::new();
    let f = |t: f64, from: &str, id: u32, hops: Option<u32>| MeshCensusFrame {
        t,
        from: from.into(),
        kind: "text".into(),
        packet_id: id,
        hops,
        payload_bytes: 40,
        ..Default::default()
    };
    c.add(&f(T0, "!a", 1, Some(0)), &mut out);
    c.add(&f(T0 + 1.0, "!a", 1, Some(2)), &mut out); // a relayed copy
    c.add(&f(T0 + 2.0, "!b", 7, Some(3)), &mut out);
    c.add(&MeshCensusFrame { crc_ok: false, ..f(T0 + 3.0, "!zz", 9, None) }, &mut out);
    assert_eq!(c.packets(), 2);
    let n = c.nodes();
    assert_eq!(n.len(), 2);
    let a = n.iter().find(|x| x.id == "!a").unwrap();
    assert_eq!((a.packets, a.copies, a.min_hops), (1, 2, Some(0)));
    assert_eq!(c.hops()[0], 1);
    assert_eq!(c.hops()[3], 1);
    assert_eq!(c.types().get("text"), Some(&2));
    assert_eq!(c.active_nodes(T0 + 10.0, 3600.0), 2);
    assert_eq!(c.roles().get("unknown"), Some(&2));
    assert!(c.total_airtime() > 0.0 && c.busiest_hours(3).len() == 1);
    // a router role
    c.add(&MeshCensusFrame { role: "ROUTER_CLIENT".into(), ..f(T0 + 4.0, "!b", 8, None) }, &mut out);
    assert!(out.iter().any(|x| x.0 == "mesh_router" && x.1 == "New mesh router client heard: !b"), "{out:?}");
    assert!(MeshCensus::is_router("repeater") && !MeshCensus::is_router("CLIENT"));
    // busy: more than 25 % airtime in an hour (each long-range frame is about 1.8 s)
    out.clear();
    let air = lora_airtime(11, 250e3, 5, 200, 16);
    let frames = (0.3 * 3600.0 / air) as u32;
    for i in 0..frames {
        c.add(&MeshCensusFrame { payload_bytes: 200, ..f(T0 + 3600.0 + f64::from(i) * 3.0, "!c", 100 + i, None) }, &mut out);
    }
    assert_eq!(out.iter().filter(|x| x.0 == "mesh_busy").count(), 1, "{out:?}");
}

#[test]
fn lorawan_join_storm_loss_and_counters() {
    let mut h = LorawanHealth::default();
    let mut out = Vec::new();
    let join = |t: f64| LwHealthFrame { t, mtype: 0, dev_eui: "70B3D57ED0000001".into(), sf: 12, ..Default::default() };
    for i in 0..5 {
        h.add(&join(T0 + f64::from(i) * 60.0), &mut out);
    }
    assert_eq!(out.iter().filter(|f| f.kind == "lorawan_join_storm").count(), 1);
    assert!(out.iter().any(|f| f.severity == 1 && f.text.contains("5 join requests")));
    // a device that loses each second uplink
    out.clear();
    let up = |t: f64, c: u32| LwHealthFrame { t, mtype: 2, dev_addr: "26011ABC".into(), fcnt: Some(c), sf: 7, ..Default::default() };
    for i in 0..20u32 {
        h.add(&up(T0 + 400.0 + f64::from(i), i * 2), &mut out);
    }
    h.add(&up(T0 + 430.0, 38), &mut out); // a repeat
    let d = h.devices().into_iter().find(|d| d.id == "26011ABC").unwrap();
    assert_eq!((d.frames, d.lost, d.repeats, d.restarts), (20, 19, 1, 0));
    assert_eq!(out.iter().filter(|f| f.kind == "lorawan_loss").count(), 1, "{out:?}");
    // a counter restart is not a loss
    h.add(&up(T0 + 440.0, 5000), &mut out);
    assert_eq!(h.devices().into_iter().find(|d| d.id == "26011ABC").unwrap().restarts, 1);
    let mix = h.sf_mix(T0 + 500.0, 1);
    assert!(mix[12] > 0.0 && mix[7] > 0.0 && (mix.iter().sum::<f64>() - 1.0).abs() < 1e-9);
    let hr = h.hours();
    assert_eq!(hr.iter().map(|x| x.join_req).sum::<u32>(), 5);
    assert_eq!(hr.iter().map(|x| x.up).sum::<u32>(), 22);
}

#[test]
fn lorawan_hour_with_requests_and_no_accept() {
    let mut h = LorawanHealth::default();
    let mut out = Vec::new();
    let hour0 = (T0 / 3600.0).floor() * 3600.0;
    h.add(&LwHealthFrame { t: hour0 + 1.0, mtype: 3, dev_addr: "26011ABC".into(), sf: 9, ..Default::default() }, &mut out);
    for i in 0..10u32 {
        let f = LwHealthFrame { t: hour0 + 10.0 + f64::from(i), mtype: 0, dev_eui: format!("EUI{i}"), sf: 9, ..Default::default() };
        h.add(&f, &mut out);
    }
    assert!(out.is_empty());
    h.add(&LwHealthFrame { t: hour0 + 3601.0, mtype: 3, dev_addr: "26011ABC".into(), sf: 9, ..Default::default() }, &mut out);
    assert_eq!(out.len(), 1);
    assert_eq!(out[0].kind, "lorawan_no_accepts");
}

/// A glider that circles with radius `r_m` and climbs `climb` m/s, one fix per second.
fn circle(map: &mut ThermalMap, id: u32, t0: f64, secs: u32, climb: f64, lat: f64, lon: f64) -> Vec<Thermal> {
    let mut made = Vec::new();
    for i in 0..secs {
        let a = f64::from(i) * std::f64::consts::TAU / 25.0; // one circle in 25 s
        let (dx, dy) = (100.0 * a.cos(), 100.0 * a.sin());
        let f = TrafficFix {
            id,
            t: t0 + f64::from(i),
            lat: lat + dy / 111_320.0,
            lon: lon + dx / (111_320.0 * lat.to_radians().cos()),
            alt_m: 1000.0 + climb * f64::from(i),
            speed_ms: 25.0,
            climb_ms: climb,
            reports_ground: false,
        };
        made.extend(map.add(&f));
    }
    made
}

#[test]
fn thermals_from_circling_gliders() {
    let mut m = ThermalMap::default();
    let made = circle(&mut m, 0xDD_0001, T0, 90, 2.5, 47.0, 11.0);
    assert_eq!(made.len(), 1, "one thermal");
    let th = &m.thermals()[0];
    assert!((th.climb_ms - 2.5).abs() < 0.2, "{}", th.climb_ms);
    assert!((th.lat - 47.0).abs() < 0.003 && (th.lon - 11.0).abs() < 0.003);
    assert!(th.top_m > th.base_m + 100.0);
    // a second glider in the same thermal joins it
    assert!(circle(&mut m, 0xDD_0002, T0 + 100.0, 90, 2.0, 47.001, 11.001).is_empty());
    assert_eq!(m.thermals().len(), 1);
    assert_eq!(m.thermals()[0].aircraft.len(), 2);
    assert!(m.thermals()[0].describe().contains("2 gliders"));
    // straight flight and sinking circles make no thermal
    let mut s = ThermalMap::default();
    for i in 0..90 {
        let f = TrafficFix { id: 1, t: T0 + f64::from(i), lat: 47.0, lon: 11.0 + f64::from(i) * 0.0003, alt_m: 1000.0 + f64::from(i), speed_ms: 25.0, ..Default::default() };
        assert!(s.add(&f).is_none());
    }
    assert!(circle(&mut s, 2, T0, 90, -1.0, 47.0, 11.0).is_empty());
    assert!(s.thermals().is_empty());
    assert_eq!(m.active(T0 + 300.0, 1800.0).len(), 1);
    m.prune(T0 + 4.0 * 3600.0);
    assert!(m.thermals().is_empty());
}
