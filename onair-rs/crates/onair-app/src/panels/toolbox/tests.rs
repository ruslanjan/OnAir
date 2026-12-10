// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the tool windows: the logic, and each window drawn headless.

use super::insights::{InsightsPanel, Tab};
use crate::panels::{Panel, PanelCtx, Requests};
use onair_core::{Decode, ModeId, Station};
use onair_engine::Snapshot;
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
    assert_eq!(p.save().as_deref(), Some(r#"{"on":false}"#));
    with_cx(&[ft8("CQ K1ABC FN42")], &st, 14.074e6, |cx| p.step(cx, 1030.0));
    assert_eq!(p.hub.calls.count("K1ABC"), 0);
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn utc_text_formats() {
    assert_eq!(super::utc_text(1_800_000_000.0, true), "2027-01-15 08:00");
    assert_eq!(super::utc_text(1_800_000_000.0, false), "08:00");
}
