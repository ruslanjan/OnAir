// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::panels::PanelCtx;
use rusty_air_sdr_core::{ModeId, Station};
use rusty_air_sdr_engine::Snapshot;
use rusty_air_sdr_videogen::dvb_modes::{DvbSystem, mode_name};
use rusty_air_sdr_videogen::generator::{AudioSource, Source};
use rusty_air_sdr_videogen::overlay::{Block, BlockKind};
use rusty_air_sdr_videogen::params::FrameTypes;
use rusty_air_sdr_videogen::picture::{Fit, Pattern};

fn temp_dir(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!(
        "rusty-air-sdr-videogen-panel-{}-{name}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).unwrap();
    d
}

/// Draws the window `frames` times, with `tick` before each.
fn draw(p: &mut VideoGenPanel, frames: usize) {
    let snap = Snapshot::default();
    let st = Station::default();
    let mut r = crate::panels::Requests::default();
    let mut cx = PanelCtx {
        snapshot: &snap,
        new_decodes: &[],
        new_text: &[],
        mode: ModeId("fm"),
        center: 100e6,
        offset: 0.0,
        station: &st,
        identify: None,
        identify_all: false,
        whole_span: false,
        follow_calls: false,
        muted: false,
        source: None,
        new_memories: &[],
        requests: &mut r,
    };
    let ctx = egui::Context::default();
    for _ in 0..frames {
        p.tick(&mut cx);
        let mut out = ctx.run_ui(egui::RawInput::default(), |ui| p.ui(ui, &mut cx));
        out.textures_delta.clear();
    }
}

#[test]
fn the_settings_text_round_trips() {
    let mut c = GenConfig {
        source: Source::Picture,
        path: "/pictures/a b=c.png".into(),
        repeat: false,
        slide_seconds: 4.5,
        ..Default::default()
    };
    c.pattern = Pattern::GreyRamp;
    c.audio = AudioSource::Silence;
    c.tone_hz = 440.0;
    c.output = Output::Rtp;
    c.ts_path = "/tmp/x.ts".into();
    c.host = "239.1.1.1".into();
    c.port = 1234;
    c.ttl = 1;
    c.seconds = 12.0;
    c.fit = Fit::Crop;
    c.enc.frames = FrameTypes::IOnly;
    c.enc.width = 1280;
    let text = persist::config_text(&c, true);
    let (mut back, mut advanced) = (GenConfig::default(), false);
    persist::config_from_text(&text, &mut back, &mut advanced);
    assert!(advanced);
    assert_eq!(persist::config_text(&back, true), text);
    assert_eq!(
        (back.source, back.pattern, back.output, back.fit),
        (Source::Picture, Pattern::GreyRamp, Output::Rtp, Fit::Crop)
    );
    assert_eq!(
        (back.path.as_str(), back.port, back.enc.width),
        ("/pictures/a b=c.png", 1234, 1280)
    );
    // bad text changes nothing and does not panic
    let before = persist::config_text(&back, true);
    persist::config_from_text(
        "rs.port=abc\nrs.pattern=99\nrs.host=\nnonsense\nrs.seconds=-5\n",
        &mut back,
        &mut advanced,
    );
    assert_eq!(
        (back.port, back.pattern, back.host.as_str(), back.seconds),
        (1, Pattern::GreyRamp, "239.1.1.1", 1.0)
    );
    assert_ne!(persist::config_text(&back, true), before);
}

#[test]
fn the_mode_selector_keeps_its_text_and_finds_the_best_mode() {
    let mut s = modes_tab::Sel::default();
    s.load_text("gen=0\nmbps=19\nbw=8\ncn=20\nf.DVB-T=-1,-1,-1,-1,-1\nf.DVB-T2=4,3,0,6,1,0,0,1\nf.DVB-S2=1,2,0,1,2\nx=1\n");
    assert!(!s.from_generator && s.mbps == 19.0);
    assert_eq!(
        s.filter[DvbSystem::T2.index()],
        [4, 3, 0, 6, 1, 0, 0, 1, -1]
    );
    let text = s.save_text();
    assert!(text.starts_with("gen=0\nmbps=19.000000\nbw=8.000000\ncn=20.000\nf.DVB-T=-1,-1,-1,-1,-1\nf.DVB-T2=4,3,0,6,1,0,0,1,-1\n"), "{text}");
    let mut again = modes_tab::Sel::default();
    again.load_text(&text);
    assert_eq!(again.save_text(), text);
    // DVB-T alone: the known answer of the C++ tests
    for sys in [
        DvbSystem::T2,
        DvbSystem::T2Narrow,
        DvbSystem::S,
        DvbSystem::S2,
        DvbSystem::S2X,
    ] {
        s.filter[sys.index()][0] = 0;
        s.filter[sys.index()][1] = 0;
    }
    s.filter[DvbSystem::T2.index()][2] = 1; // 1K extended carriers: no such mode
    s.filter[DvbSystem::T2Narrow.index()][2] = 1;
    s.filter[DvbSystem::S.index()] = [0, -1, -1, -1, -1, -1, -1, -1, -1];
    s.bw_mhz = 7.0; // DVB-S QPSK 1/2 would need 27.8 MHz, the S2 and S2X filters QPSK 1/4 and BPSK more
    s.refresh();
    let best = s.best().unwrap();
    assert_eq!(mode_name(best.mode), "T-6MHz-8K-GI1/32-64-QAM-3/4");
    s.cn_db = -30.0;
    s.refresh();
    assert!(s.best().is_none());
}

#[test]
fn the_window_draws_previews_encodes_and_saves() {
    let dir = temp_dir("ui");
    std::fs::write(
        dir.join(persist::SETTINGS_FILE),
        "w=320\nh=240\nfps=25\nrs.advanced=1\nrs.output=0\nrs.seconds=1\n",
    )
    .unwrap();
    std::fs::write(
        dir.join(persist::OVERLAY_FILE),
        "[block]\nkind=2\ntext=Hello\n[block]\nkind=1\nparam=2\ntext=Size\n",
    )
    .unwrap();
    let mut p = VideoGenPanel::new(dir.clone());
    assert_eq!(
        (p.cfg.enc.width, p.cfg.enc.height, p.cfg.output, p.advanced),
        (320, 240, Output::File, true)
    );
    assert_eq!(p.cfg.overlay.blocks.len(), 2);
    assert!(
        p.cfg.font.is_some(),
        "the font of the interface is there for the overlay"
    );
    assert_eq!(
        (p.id(), p.group()),
        ("videogen_generator", PanelGroup::Tools)
    );
    // every tab, stopped: the grey card with the overlay
    for tab in [Tab::Encode, Tab::Preview, Tab::Modes] {
        p.tab = tab;
        p.selected = Some(1);
        draw(&mut p, 2);
    }
    assert!(p.tex.is_some() && !p.generator.running());
    // the text of the block is wider than its padding: the font draws
    let r = p
        .renderer
        .block_rect(&p.cfg.overlay.blocks[1], &p.cfg.enc, 320, 240);
    assert!(r.w > 100.0 && r.h > 20.0, "{r:?}");
    // a preview runs, and starts again when the resolution changes
    p.start(true);
    assert!(p.previewing && p.error.is_empty(), "{}", p.error);
    p.tab = Tab::Preview;
    std::thread::sleep(Duration::from_millis(250));
    draw(&mut p, 2);
    assert!(p.tex_serial > 0);
    p.cfg.enc.width = 352;
    p.cfg.enc.height = 288;
    draw(&mut p, 1);
    assert!(p.previewing && p.run_key.contains("w=352"));
    // no file name: Start says why, and nothing runs
    p.start(false);
    assert!(
        !p.generator.running() && p.error.contains("file"),
        "{}",
        p.error
    );
    // a file of 1 s
    let ts = dir.join("out.ts");
    p.cfg.ts_path = ts.to_string_lossy().to_string();
    p.cfg.overlay.blocks.push(Block {
        kind: BlockKind::Rolling,
        text: "rolling".into(),
        y: 0.8,
        w: 0.9,
        ..Default::default()
    });
    p.start(false);
    assert!(p.encoding(), "{}", p.error);
    assert!(p.generator.wait(Duration::from_secs(60)));
    draw(&mut p, 2);
    assert!(p.stats.finished && p.stats.error.is_empty() && p.stats.frames == 25);
    let len = std::fs::metadata(&ts).unwrap().len();
    assert!(len > 100_000 && len.is_multiple_of(188), "{len}");
    // the settings files are written (at most once a second)
    p.last_save = Instant::now() - Duration::from_secs(2);
    draw(&mut p, 1);
    let saved = std::fs::read_to_string(dir.join(persist::SETTINGS_FILE)).unwrap();
    assert!(saved.contains("w=352\n") && saved.contains("rs.ts="));
    assert!(
        std::fs::read_to_string(dir.join(persist::OVERLAY_FILE))
            .unwrap()
            .contains("text=rolling")
    );
    assert!(
        std::fs::read_to_string(dir.join(persist::MODES_FILE))
            .unwrap()
            .contains("f.DVB-S2X=")
    );
    let _ = std::fs::remove_dir_all(dir);
}
