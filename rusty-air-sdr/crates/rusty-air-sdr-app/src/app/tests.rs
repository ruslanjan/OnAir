// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the whole window without a GPU: frames with and without data.

use super::*;
use eframe::App as _;
use rusty_air_sdr_core::{Decode, ImageOut, Param, RxStatus, TableOut, TextOut};

fn input() -> egui::RawInput {
    egui::RawInput { screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1400.0, 840.0))), ..Default::default() }
}

/// Run whole frames without a window: the layout, the plot, the waterfall
/// texture and the decode table must work with and without data.
#[test]
fn headless_frames() {
    let ctx = egui::Context::default();
    let cc = eframe::CreationContext::_new_kittest(ctx.clone());
    let mut app = RustyAirSdrApp::new(&cc, Options { no_engine: true, ..Options::default() });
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
    let mut app = RustyAirSdrApp::new(&cc, Options { no_engine: true, ..Options::default() });
    app.snap = Arc::new(Snapshot { center: 100e6, sample_rate: 2.4e6, ..Snapshot::default() });
    app.set_offset(123_456.0);
    assert_eq!(app.s.offset, 120_000.0);
    app.set_offset(5e6);
    assert_eq!(app.s.offset, 1.2e6);
}

#[test]
fn a_mode_change_keeps_the_frequency() {
    use crate::settings::{SourceType, default_frequency};
    let ctx = egui::Context::default();
    let cc = eframe::CreationContext::_new_kittest(ctx);
    let mut app = RustyAirSdrApp::new(&cc, Options { no_engine: true, ..Options::default() });
    let adsb = rusty_air_sdr_core::ModeId("adsb");
    assert!(rusty_air_sdr_modes::registry::info(adsb).is_some());
    // a radio: the centre and the offset stay
    app.s.source.kind = SourceType::RtlTcp;
    (app.s.center, app.s.offset) = (433.5e6, 20e3);
    app.s.mode = adsb;
    app.mode_changed();
    assert_eq!((app.s.center, app.s.offset), (433.5e6, 20e3));
    // the test signal that follows the mode is made at the frequency of its mode
    app.s.source.kind = SourceType::TestSignal;
    app.s.source.test_follows_mode = true;
    app.mode_changed();
    assert_eq!((app.s.center, app.s.offset), (default_frequency(adsb), 0.0));
}

#[test]
fn picking_a_mode_tunes_to_its_frequency_unless_told_not_to() {
    use crate::settings::{Settings, SourceType, default_frequency};
    let ctx = egui::Context::default();
    let cc = eframe::CreationContext::_new_kittest(ctx);
    let mut app = RustyAirSdrApp::new(&cc, Options { no_engine: true, ..Options::default() });
    let (adsb, ais) = (rusty_air_sdr_core::ModeId("adsb"), rusty_air_sdr_core::ModeId("ais"));
    assert_ne!(default_frequency(adsb), default_frequency(ais));
    assert!(Settings::default().mode_tunes, "tuning to the mode is the default");
    let pick = |app: &mut RustyAirSdrApp, mode, tunes, shift| {
        (app.s.center, app.s.offset, app.s.mode, app.s.mode_tunes) = (433.5e6, 20e3, mode, tunes);
        app.mode_picked(shift);
        (app.s.center, app.s.offset)
    };
    let kept = (433.5e6, 20e3);
    // a radio: the pick tunes; Shift, or the switch off, keeps the frequency
    app.s.source.kind = SourceType::RtlTcp;
    assert_eq!(pick(&mut app, adsb, true, false), (default_frequency(adsb), 0.0));
    assert_eq!(pick(&mut app, ais, true, true), kept);
    assert_eq!(pick(&mut app, adsb, false, false), kept);
    assert_eq!(pick(&mut app, ais, false, true), (default_frequency(ais), 0.0), "Shift does the opposite");
    // a file has its own frequency
    app.s.source.kind = SourceType::File;
    assert_eq!(pick(&mut app, adsb, true, false), kept);
    // an old settings file has no such key: it gets the default
    let old: Settings = serde_json::from_str(r#"{"mode":"ais"}"#).unwrap();
    assert!(old.mode_tunes);
}

#[test]
fn commands_palette_and_panel_windows() {
    use super::palette::Action;
    use super::view_menu::Cmd;
    let ctx = egui::Context::default();
    let cc = eframe::CreationContext::_new_kittest(ctx.clone());
    let mut app = RustyAirSdrApp::new(&cc, Options { no_engine: true, ..Options::default() });
    let mut frame = eframe::Frame::_new_kittest();
    let mut run = |app: &mut RustyAirSdrApp| {
        let mut out = ctx.run_ui(input(), |ui| app.ui(ui, &mut frame));
        out.textures_delta.clear();
    };
    // the view goes back to its defaults; the frequency stays
    (app.s.zoom, app.s.show_left, app.s.auto_range, app.s.center) = (8.0, false, false, 433e6);
    app.run_cmd(&ctx, Cmd::ResetView);
    assert_eq!((app.s.zoom, app.s.show_left, app.s.auto_range, app.s.center), (1.0, true, true, 433e6));
    // the palette lists commands, windows and modes, and runs them
    let items = app.palette_items();
    for kind in ["Command", "Tab", "Window", "Mode"] {
        assert!(items.iter().any(|i| i.kind == kind), "{kind}");
    }
    app.extras.palette.toggle();
    run(&mut app);
    assert!(app.extras.palette.open);
    app.run_action(&ctx, Action::Panel("audio_recorder".into()));
    app.run_action(&ctx, Action::Mode(rusty_air_sdr_core::ModeId("adsb")));
    assert_eq!(app.s.mode.0, "adsb");
    assert!(app.s.open_panels.contains("audio_recorder"));
    // the window of the panel is below the menu bar and the tab row
    run(&mut app);
    run(&mut app);
    let top = app.extras.panel_top;
    assert!(top > 40.0, "{top}");
    let r = ctx.memory(|m| m.area_rect(egui::Id::unique(("platform-panel", "audio_recorder")))).expect("the window");
    assert!(r.top() >= top - 0.5, "window {r:?}, top {top}");
}

/// B5: a gain that a panel sends (Presets > Apply) is the gain that the
/// Gain controls show.
#[test]
fn panel_gain_follows_into_settings() {
    let ctx = egui::Context::default();
    let cc = eframe::CreationContext::_new_kittest(ctx.clone());
    let mut app = RustyAirSdrApp::new(&cc, Options { no_engine: true, ..Options::default() });
    app.s.gain_auto = false;
    app.s.gain_db = 0.0;
    let req = crate::panels::Requests { commands: vec![rusty_air_sdr_engine::Command::SetGain(None)], ..Default::default() };
    app.apply_requests(req);
    assert!(app.s.gain_auto);
    assert_eq!(app.s.gain(), None);
    let req = crate::panels::Requests { commands: vec![rusty_air_sdr_engine::Command::SetGain(Some(35.0))], ..Default::default() };
    app.apply_requests(req);
    assert!(!app.s.gain_auto);
    assert_eq!(app.s.gain(), Some(35.0));
}

/// The Calls and Receiver tabs of a voice mode: the quality table goes to the
/// Receiver tab (not to Tables), the calls come from the decodes, and Tune
/// in the carrier list moves the channel.
#[test]
fn voice_tabs_draw_and_the_marker_follows_the_bandwidth() {
    let ctx = egui::Context::default();
    let cc = eframe::CreationContext::_new_kittest(ctx.clone());
    let mut app = RustyAirSdrApp::new(&cc, Options { no_engine: true, ..Options::default() });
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
            Arc::new(rusty_air_sdr_core::quality::quality_table("decoding well", vec![("TSBK", "306 good, 1 failed CRC".into())])),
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
