// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the whole window without a GPU: frames with and without data.

use super::*;
use eframe::App as _;
use onair_core::{Decode, ImageOut, Param, RxStatus, TableOut, TextOut};

fn input() -> egui::RawInput {
    egui::RawInput { screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1400.0, 840.0))), ..Default::default() }
}

/// Run whole frames without a window: the layout, the plot, the waterfall
/// texture and the decode table must work with and without data.
#[test]
fn headless_frames() {
    let ctx = egui::Context::default();
    let cc = eframe::CreationContext::_new_kittest(ctx.clone());
    let mut app = OnAirApp::new(&cc, Options { no_engine: true, ..Options::default() });
    let mut frame = eframe::Frame::_new_kittest();
    for i in 0..40u64 {
        if i == 10 {
            let mut spectrum = vec![-95.0f32; 4096];
            spectrum[2048] = -30.0;
            app.snap = Arc::new(Snapshot {
                running: true,
                source: "test".into(),
                center: 100e6,
                sample_rate: 2.4e6,
                mode: Some(ModeId("fm")),
                spectrum,
                spectrum_seq: i,
                status: RxStatus { locked: true, level_db: -20.0, snr_db: Some(30.0), text: "stereo".into(), decodes: 1 },
                ..Snapshot::default()
            });
            app.decodes.log.extend((0..50).map(|k| Decode::new(ModeId("ais"), format!("ship {k}")).field("mmsi", k)));
            app.decodes.selected = Some(3);
            app.s.peak_hold = true;
            let snap = Arc::make_mut(&mut app.snap);
            snap.params = vec![
                Param::bool("stereo", "Stereo", true),
                Param::int("bw", "Bandwidth", 200, 50, 300),
                Param::float("deemph", "De-emphasis", 50.0, 0.0, 100.0),
                Param::choice("region", "Region", "EU", &["EU", "US"]),
                Param::text("pi", "PI code", ""),
            ];
            snap.images = Arc::new(vec![Arc::new(ImageOut {
                key: "pic".into(),
                title: "Picture".into(),
                width: 64,
                height: 32,
                rgba: vec![128; 64 * 32 * 4],
                partial: true,
            })]);
            snap.tables = Arc::new(vec![Arc::new(TableOut {
                key: "stations".into(),
                title: "Stations".into(),
                columns: vec!["PI".into(), "Name".into()],
                rows: (0..300).map(|k| vec![format!("{k:04X}"), "RADIO".into()]).collect(),
            })]);
            app.text.push(vec![TextOut { channel: "RT".into(), text: "radiotext\n".into() }]);
        }
        match i {
            12 => app.tab = Tab::Params,
            14 => app.tab = Tab::Text,
            16 => app.tab = Tab::Images,
            18 => app.tab = Tab::Tables,
            19 => {
                // a picture of the same key replaces the old one
                let mut img = (*app.snap.images[0]).clone();
                img.partial = false;
                Arc::make_mut(&mut app.snap).images = Arc::new(vec![Arc::new(img)]);
            }
            22 => app.tab = Tab::Decodes,
            24 => {
                // the zoomed spectrum, the settings window and the mode reset
                app.s.zoom = 8.0;
                app.s.simple = false;
                app.settings_window.open = true;
                app.s.params.insert("fm".into(), [("k".to_owned(), "v".to_owned())].into());
                app.reset_mode();
                assert!(app.s.params.is_empty() && app.sent.mode.is_none());
            }
            30 => app.settings_window.search = "bias".into(),
            34 => {
                // the history keeps the whole band; the texture shows the zoomed part
                assert_eq!(app.waterfall_width(), 1024);
                assert_eq!(app.waterfall.shown().0.len(), 128);
                app.s.zoom = 1.0;
            }
            _ => {}
        }
        if i == 20 {
            app.s.theme = Theme::Light;
            app.s.fft_size = 1024;
            Arc::make_mut(&mut app.snap).spectrum = vec![-90.0; 1024];
        }
        let mut out = ctx.run_ui(input(), |ui| app.ui(ui, &mut frame));
        out.textures_delta.clear();
        let prims = ctx.tessellate(out.shapes, out.pixels_per_point);
        assert!(!prims.is_empty());
        if i >= 10 {
            Arc::make_mut(&mut app.snap).spectrum_seq = i + 1;
        }
    }
    assert_eq!(app.decodes.log.len(), 50);
    // the whole band: one column per pixel of the waterfall, at most one per bin
    let (cols, w) = app.waterfall.shown();
    assert_eq!(cols, 0..1024);
    // the left and the right panels take part of the 1400 points
    assert!((400..=1024).contains(&w), "{w}");
}

#[test]
fn offset_is_snapped_and_clamped() {
    let ctx = egui::Context::default();
    let cc = eframe::CreationContext::_new_kittest(ctx);
    let mut app = OnAirApp::new(&cc, Options { no_engine: true, ..Options::default() });
    app.snap = Arc::new(Snapshot { center: 100e6, sample_rate: 2.4e6, ..Snapshot::default() });
    app.set_offset(123_456.0);
    assert_eq!(app.s.offset, 120_000.0);
    app.set_offset(5e6);
    assert_eq!(app.s.offset, 1.2e6);
}

/// The Calls and Receiver tabs of a voice mode: the quality table goes to the
/// Receiver tab (not to Tables), the calls come from the decodes, and Tune
/// in the carrier list moves the channel.
#[test]
fn voice_tabs_draw_and_the_marker_follows_the_bandwidth() {
    let ctx = egui::Context::default();
    let cc = eframe::CreationContext::_new_kittest(ctx.clone());
    let mut app = OnAirApp::new(&cc, Options { no_engine: true, ..Options::default() });
    let mut frame = eframe::Frame::_new_kittest();
    app.s.mode = ModeId("p25");
    let mut spectrum = vec![-95.0f32; 4096];
    spectrum[1000..1012].fill(-40.0);
    app.snap = Arc::new(Snapshot {
        running: true,
        center: 446.5e6,
        sample_rate: 2.4e6,
        mode: Some(ModeId("p25")),
        spectrum,
        spectrum_seq: 1,
        status: RxStatus { locked: true, level_db: -35.0, snr_db: Some(17.8), text: "NAC 3D0".into(), decodes: 3 },
        tables: Arc::new(vec![
            Arc::new(onair_core::quality::quality_table("decoding well", vec![("TSBK", "306 good, 1 failed CRC".into())])),
            Arc::new(TableOut { key: "p25_sites".into(), title: "P25 sites".into(), columns: vec!["Site".into()], rows: vec![] }),
        ]),
        ..Snapshot::default()
    });
    let call = Decode::new(ModeId("p25"), "group call 2145 -> TG 141, encrypted")
        .field("kind", "group")
        .field("source", 2145)
        .field("destination", 141)
        .field("encrypted", "yes");
    app.calls.push(&[call]);
    for tab in [Tab::Calls, Tab::Receiver, Tab::Tables, Tab::Params] {
        app.tab = tab;
        for _ in 0..12 {
            Arc::make_mut(&mut app.snap).spectrum_seq += 1;
            ctx.run_ui(input(), |ui| app.ui(ui, &mut frame)).textures_delta.clear();
        }
    }
    assert_eq!(app.calls.len(), 1);
    assert!(app.calls.active_encrypted().is_some());
    assert_eq!(app.receiver.carriers.list().len(), 1);
    // the marker: the mode's own width, then the receiver's setting
    assert_eq!(app.channel_band(), (-6_250.0, 6_250.0));
    Arc::make_mut(&mut app.snap).params = vec![Param::float("bandwidth_khz", "Bandwidth (kHz)", 25.0, 1.0, 40.0)];
    assert_eq!(app.channel_band(), (-12_500.0, 12_500.0));
}
