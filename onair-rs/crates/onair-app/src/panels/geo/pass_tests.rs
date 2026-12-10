// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the armed pass and the satellite table of the passes window.

use super::*;
use crate::panels::Requests;
use onair_core::Station;
use onair_engine::Snapshot;

// ISS (ZARYA), elements of 2020-07-12 (the example of the sgp4 crate).
const ISS: &str = "ISS (ZARYA)\n1 25544U 98067A   20194.88612269 -.00002218  00000-0 -31515-4 0  9992\n2 25544  51.6461 221.2784 0001413  89.1723 280.4612 15.49507896236008\n";

/// Run one tick of the armed pass at a time; gives the requests.
fn tick_at(p: &mut PassesPanel, now: f64) -> Requests {
    let snap = Snapshot::default();
    let st = Station::default().at(54.69, 25.28);
    let mut r = Requests::default();
    let mut cx = PanelCtx {
        snapshot: &snap,
        new_decodes: &[],
        new_text: &[],
        mode: ModeId("nfm"),
        center: 100e6,
        offset: 0.0,
        station: &st,
        identify: None,
        identify_all: false,
        whole_span: false,
        follow_calls: false,
        source: None,
        new_memories: &[],
        requests: &mut r,
    };
    p.armed_tick(&mut cx, now);
    r
}

#[test]
fn an_armed_pass_starts_the_receiver_and_follows_the_doppler_shift() {
    let mut p = PassesPanel::new(Rc::default());
    p.load_text(ISS);
    let o = Observer {
        lat_deg: 54.69,
        lon_deg: 25.28,
        alt_km: 0.0,
    };
    let (norad, pass) = {
        let sh = p.sh.borrow();
        let s = &sh.sats[0];
        (
            s.norad,
            passes::find_passes_peak(s, &o, s.epoch_unix, s.epoch_unix + 86400.0, 0.0, 20.0)[0],
        )
    };
    assert_eq!(norad, 25544);
    assert!(p.arm(norad, pass), "the ISS has a built-in downlink");
    assert!(!p.arm(99, pass), "no downlink: not armed");
    assert!(p.message.contains("downlink"));
    assert!(p.arm(norad, pass));

    let r = tick_at(&mut p, pass.aos - 60.0);
    assert!(r.center.is_none() && !r.start, "nothing before the rise");
    let r = tick_at(&mut p, pass.aos + 1.0);
    let f = r.center.expect("tuned at the rise");
    assert!(r.start && r.offset == Some(0.0));
    assert!(f > 145.8e6 && f < 145.81e6, "{f}");
    let r = tick_at(&mut p, pass.los - 1.0);
    assert!(r.center.is_some_and(|f| f < 145.8e6) && !r.start);
    let r = tick_at(&mut p, pass.los + 1.0);
    assert!(r.center.is_none() && p.armed.is_none());
    assert!(p.message.contains("is over"), "{}", p.message);
}

#[test]
fn the_table_lists_the_names_that_match() {
    let mut p = PassesPanel::new(Rc::default());
    let rows: Vec<(u64, String, f64, f64)> = (0..500)
        .map(|n| (n, format!("SAT {n}"), 0.0, 90.0))
        .collect();
    assert_eq!(p.listed(rows.clone()).len(), 200, "a long table is cut");
    p.s.selected = Some(450);
    let v = p.listed(rows.clone());
    assert!(
        v.len() == 201 && v.iter().any(|s| s.0 == 450),
        "the selected satellite stays"
    );
    p.find = "sat 49".into();
    let v = p.listed(rows);
    assert_eq!(v.iter().filter(|s| s.1.starts_with("SAT 49")).count(), 11);
}

#[test]
fn the_map_hides_the_layers_that_are_off() {
    use onair_core::Decode;
    use onair_geo::layers::Layer;
    let sh: SharedRc = Rc::default();
    let mut m = MapPanel::new(sh.clone());
    for (mode, id) in [
        ("adsb", "3C6444"),
        ("adsb", "4B1234"),
        ("ais", "211000000"),
        ("aprs", "LY2ABC"),
    ] {
        let d = Decode::new(ModeId(mode), format!("{id} here"))
            .at(54.0, 25.0)
            .field("mmsi", id);
        sh.borrow_mut().tracks.feed(&d);
    }
    let n = m.layer_counts();
    assert_eq!(n.iter().sum::<usize>(), 4, "{n:?}");
    assert_eq!((n[0], n[1], n[2]), (2, 1, 1));
    assert!(m.s.shows("adsb") && m.s.shows("ais"));
    m.set_layer(Layer::Aircraft, false);
    m.set_layer(Layer::Aircraft, false);
    assert!(!m.s.shows("adsb") && !m.s.shows("uat") && m.s.shows("ais"));
    assert_eq!(m.s.hidden_layers, ["aircraft"]);
    // the choice comes back from the settings; old settings show all
    let saved = m.save().unwrap();
    let mut m2 = MapPanel::new(Rc::default());
    m2.load(&saved);
    assert!(!m2.s.shows("adsb"));
    m2.load("{\"lat\": 54.0}");
    assert!(m2.s.shows("adsb"));
    m.set_layer(Layer::Aircraft, true);
    assert!(m.s.hidden_layers.is_empty());
}
