// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the tool windows: the logic, and each window drawn headless.

use super::insights::{InsightsPanel, Tab};
use crate::panels::{Panel, PanelCtx, Requests};
use rusty_air_sdr_core::{Decode, ModeId, Station};
use rusty_air_sdr_engine::Snapshot;
use std::path::PathBuf;

pub(super) fn temp_dir(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("rustyair-toolbox-{name}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).unwrap();
    d
}

/// Run `f` with a panel context of these decodes, this station and this tuning.
pub(super) fn with_cx<R>(decodes: &[Decode], station: &Station, center: f64, f: impl FnOnce(&mut PanelCtx<'_>) -> R) -> (R, Requests) {
    with_snap(&Snapshot::default(), decodes, station, center, f)
}

/// As [`with_cx`], with this engine snapshot.
pub(super) fn with_snap<R>(
    snap: &Snapshot,
    decodes: &[Decode],
    station: &Station,
    center: f64,
    f: impl FnOnce(&mut PanelCtx<'_>) -> R,
) -> (R, Requests) {
    let mut r = Requests::default();
    let out = {
        let mut cx = PanelCtx {
            snapshot: snap,
            new_decodes: decodes,
            new_text: &[],
            mode: ModeId("fm"),
            center,
            offset: 0.0,
            station,
            identify: None,
            identify_all: false,
            whole_span: false,
            follow_calls: false,
            muted: false,
            source: None,
            new_memories: &[],
            requests: &mut r,
        };
        f(&mut cx)
    };
    (out, r)
}

/// Draw the window for a few frames with no input.
pub(super) fn draw(p: &mut dyn Panel, station: &Station) {
    let ctx = egui::Context::default();
    for _ in 0..3 {
        with_cx(&[], station, 100e6, |cx| {
            let mut out = ctx.run_ui(egui::RawInput::default(), |ui| p.ui(ui, cx));
            out.textures_delta.clear();
        });
    }
}

#[test]
fn insights_take_decodes_and_draw_each_tab() {
    let dir = temp_dir("insights");
    let mut p = InsightsPanel::new(dir.clone());
    p.load("not json");
    let st = Station { callsign: "LY1ABC".into(), position: Some((54.7, 25.3)), altitude_m: 0.0 };
    with_cx(&[], &st, 14.074e6, |cx| p.step(cx, 1000.0));
    let ft8 = |m: &str| Decode::new(ModeId("ft8"), "x").field("message", m).field("snr_db", "-8").field("rf_hz", "14075000");
    let ds = [ft8("CQ DL1XYZ JO62"), ft8("LY1ABC DL1XYZ -12")];
    with_cx(&ds, &st, 14.074e6, |cx| p.step(cx, 1010.0));
    assert_eq!(p.rows.len(), 1);
    assert_eq!(p.rows[0].kind, "heard_me");
    assert_eq!(p.hub.hears.list()[0].call, "DL1XYZ");
    let call = Decode::new(ModeId("dmr"), "end of call").field("kind", "group").field("destination", "91").field("duration_s", "4.5");
    with_cx(&[call], &st, 439e6, |cx| p.step(cx, 1020.0));
    assert_eq!(p.hub.heat.talkgroups(), vec!["DMR TG 91".to_string()]);
    for t in [Tab::Findings, Tab::Ham, Tab::Voice, Tab::Pagers, Tab::HfUtility] {
        p.tab = t;
        draw(&mut p, &st);
    }
    // Switched off: the decodes are not analysed.
    p.load(r#"{"on":false}"#);
    assert_eq!(p.save().as_deref(), Some(r#"{"on":false,"my_meters":[]}"#));
    with_cx(&[ft8("CQ K1ABC FN42")], &st, 14.074e6, |cx| p.step(cx, 1030.0));
    assert_eq!(p.hub.calls.count("K1ABC"), 0);
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn insights_field_pages_and_kept_state() {
    let dir = temp_dir("insights_field");
    let mut p = InsightsPanel::new(dir.clone());
    let st = Station { callsign: String::new(), position: Some((54.0, 10.0)), altitude_m: 0.0 };
    let t = 1_731_326_400.0;
    let d = |mode: &'static str, f: &[(&str, &str)]| f.iter().fold(Decode::new(ModeId(mode), "Squitter"), |d, (k, v)| d.field(*k, *v));
    let ds = [
        d("ais", &[("type", "1"), ("mmsi", "211000001"), ("lat", "54.0"), ("lon", "13.1")]),
        d("ais", &[("type", "1"), ("mmsi", "211000002"), ("lat", "54.0"), ("lon", "13.2")]),
        d("sitor", &[("header", "EA42"), ("text", "NAV WARN 123/24\nBUOY ADRIFT")]),
        d("hfdl", &[("direction", "uplink"), ("freq_khz", "8927"), ("gs_id", "7"), ("ground_station", "Shannon"), ("gs_lat", "52.7"), ("gs_lon", "-8.9")]),
        d("meshtastic", &[("type", "text"), ("bytes", "40"), ("from", "!a1b2c3d4"), ("id", "0000002a"), ("hops", "1")]),
        d("lorawan", &[("type", "Unconfirmed up"), ("DevAddr", "26011ABC"), ("FCnt", "5"), ("SF", "9")]),
        d("wireless_m_bus_meters", &[("manufacturer", "KAM"), ("id", "12345678"), ("type", "Water"), ("1. Volume", "123.456 m3")]),
    ];
    with_cx(&[], &st, 8927e3, |cx| p.step(cx, t - 10.0));
    with_cx(&ds, &st, 8927e3, |cx| p.step(cx, t));
    assert!(p.rows.iter().any(|r| r.kind == "ais_ducting") && p.rows.iter().any(|r| r.kind == "navtex_in_force"), "{:?}", p.rows);
    p.hub.field.set_my_meter("KAM 12345678", true);
    for tab in [Tab::Aviation, Tab::Marine, Tab::Iot] {
        p.tab = tab;
        draw(&mut p, &st);
    }
    assert_eq!(p.save().as_deref(), Some(r#"{"on":true,"my_meters":["KAM 12345678"]}"#));
    // The HFDL map, the NAVTEX set and the user's meters come back in the next run.
    with_cx(&[], &st, 8927e3, |cx| p.step(cx, t + 700.0));
    with_cx(&[], &st, 8927e3, |cx| p.step(cx, t + 1400.0));
    let mut q = InsightsPanel::new(dir.clone());
    q.load(&p.save().unwrap());
    with_cx(&[], &st, 8927e3, |cx| q.step(cx, t + 1500.0));
    assert_eq!((q.hub.field.hfdl.stations(), q.hub.field.navtex.total()), (vec![7], 1));
    assert_eq!(q.hub.field.my_meters(), vec!["KAM 12345678"]);
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn utc_text_formats() {
    assert_eq!(super::utc_text(1_800_000_000.0, true), "2027-01-15 08:00");
    assert_eq!(super::utc_text(1_800_000_000.0, false), "08:00");
}
