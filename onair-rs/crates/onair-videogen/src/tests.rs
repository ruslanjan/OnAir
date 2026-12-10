// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Settings, estimate, pictures and overlay. The estimate figures are worked out by hand from the formulas of the
//! C++ app (`estimate` in `core/src/tv/videogen_params.cpp`).
use crate::output::{Output, is_multicast, stream_url, vlc_open_url};
use crate::overlay::*;
use crate::overlay_draw::OverlayRenderer;
use crate::params::*;
use crate::picture::*;

#[test]
fn estimate_of_the_defaults() {
    let s = Settings::default();
    // 0.32 x 1.15 bit per pixel x 720 x 576 x 15 = 2289.4 -> 2290 kbit/s
    assert_eq!(suggest_video_kbps(&s), 2290);
    assert_eq!(min_video_kbps(&s), 260); // 1620 macroblocks x 160 bit/s
    let b = estimate(&s);
    assert_eq!((b.video, b.audio), (2290.0, 96.0));
    // TS headers 2386 x 4 / 184 = 51.870; picture PES 15 x 111 x 8 = 13.320; audio PES 4.096 x 106 x 8 = 3.473; PCR 1.6
    assert!((b.pes_ts - 70.263).abs() < 0.01, "{}", b.pes_ts);
    assert!((b.psi_si - 33.088).abs() < 1e-9);
    assert!((b.total - 2489.351).abs() < 0.01, "{}", b.total);
    assert_eq!((b.suggested_mux, b.mux), (2570, 2570));
    assert!(check_settings(&s, &b).is_empty());
    let own = Settings {
        auto_mux: false,
        mux_kbps: 1500,
        ..s.clone()
    };
    assert_eq!(check_settings(&own, &estimate(&own)).len(), 1);
    let i_only = Settings {
        frames: FrameTypes::IOnly,
        ..s.clone()
    };
    assert_eq!(suggest_video_kbps(&i_only), 4980);
    let odd = Settings {
        width: 721,
        fps: 7.0,
        auto_bitrate: false,
        video_kbps: 100,
        ..s
    };
    assert_eq!(check_settings(&odd, &estimate(&odd)).len(), 3);
    assert_eq!(effective_video_kbps(&odd), min_video_kbps(&odd));
}

#[test]
fn frame_rates_and_audio() {
    for f in FRAME_RATES {
        assert!((mpeg2_frame_rate(f).3 - f).abs() < 1e-9, "{f}");
    }
    assert_eq!(mpeg2_frame_rate(15.0), (5, 0, 1, 15.0));
    assert_eq!(mpeg2_frame_rate(25.0), (3, 0, 0, 25.0));
    assert!((mpeg2_frame_rate(7.0).3 - 7.0).abs() < 0.2);
    let mut s = Settings::default();
    assert_eq!((audio_track_count(&s), effective_audio_kbps(&s)), (1, 96));
    s.channels = 2;
    assert_eq!(effective_audio_kbps(&s), 128);
    s.content = TsContent::VideoMultiAudio;
    s.audio_tracks = 9;
    assert_eq!(audio_track_count(&s), 4);
    s.content = TsContent::VideoOnly;
    assert_eq!((audio_track_count(&s), estimate(&s).audio), (0, 0.0));
    assert_eq!(param_value(Param::AudioCodec, &s), "no audio");
}

#[test]
fn settings_text_round_trip() {
    let s = Settings {
        content: TsContent::VideoMultiAudio,
        frames: FrameTypes::IOnly,
        fps: 12.5,
        width: 1280,
        height: 720,
        auto_pids: false,
        video_pid: 0x200,
        service_name: "Test = 1".into(),
        ..Default::default()
    };
    let text = save_settings(&s);
    let mut back = Settings::default();
    load_settings(&text, &mut back);
    assert_eq!(back, s);
    // a file of the C++ app: its own encoders and I/P/B are read as what this port has
    let mut old = Settings::default();
    load_settings(
        "venc=libx264\nframes=0\nw=99999\nh=7\nfps=0\nunknown=1\nno equals sign\nsid=70000\n",
        &mut old,
    );
    assert_eq!(
        (old.frames, old.width, old.height, old.fps, old.service_id),
        (FrameTypes::Ip, 1920, 16, 1.0, 65535)
    );
    assert_eq!(param_value(Param::Resolution, &s), "1280x720");
    assert_eq!(param_value(Param::FrameRate, &s), "12.5 fps");
    assert_eq!(param_value(Param::Gop, &s), "all-intra");
    assert_eq!(param_value(Param::Service, &s), "Test = 1 (1)");
    assert_eq!(kbps_text(12500.0), "12.50 Mbit/s");
    for p in PARAMS {
        assert!(!param_label(p).is_empty() && !param_value(p, &s).is_empty());
    }
}

#[test]
fn test_card_patterns() {
    let mut f = Yuv::new(640, 360);
    draw_test_card(&mut f, 0, 25.0, Pattern::ColourBars);
    // white on the left, black on the right, blue before it
    assert_eq!((f.y[100 * 640 + 10], f.y[100 * 640 + 630]), (235, 16));
    assert_eq!((f.u[50 * 320 + 250], f.v[50 * 320 + 250]), (240, 110));
    draw_test_card(&mut f, 7, 25.0, Pattern::GreyRamp);
    let row = &f.y[100 * 640..101 * 640];
    assert!(row.windows(2).all(|w| w[0] <= w[1]) && row[0] == 16 && row[639] >= 234);
    // the bar along the bottom grows during a second and starts again
    let bar = |n: u32| {
        let mut f = Yuv::new(640, 360);
        draw_test_card(&mut f, n, 25.0, Pattern::TestCard);
        f.y[343 * 640..344 * 640]
            .iter()
            .filter(|v| **v == 235)
            .count()
    };
    assert!(bar(0) == 0 && bar(12) > 250 && bar(24) > bar(12) && bar(25) == 0);
    // the test card moves
    let (mut a, mut b) = (Yuv::new(320, 180), Yuv::new(320, 180));
    draw_test_card(&mut a, 3, 25.0, Pattern::TestCard);
    draw_test_card(&mut b, 4, 25.0, Pattern::TestCard);
    assert!(a != b);
    draw_test_card(&mut Yuv::new(16, 16), 1 << 31, 1.0, Pattern::TestCard); // a small picture must not panic
}

#[test]
fn fit_plans() {
    // a 4:3 source in a 16:9 picture
    let l = fit_plan(640, 480, 1280, 720, Fit::Letterbox);
    assert_eq!(
        (l.dx, l.dy, l.dw, l.dh, l.sw, l.sh),
        (160, 0, 960, 720, 640, 480)
    );
    let c = fit_plan(640, 480, 1280, 720, Fit::Crop);
    assert_eq!(
        (c.sx, c.sy, c.sw, c.sh, c.dw, c.dh),
        (0, 60, 640, 360, 1280, 720)
    );
    let s = fit_plan(641, 481, 1280, 720, Fit::Stretch);
    assert_eq!(
        (s.sw, s.sh, s.dw, s.dh, s.dx, s.dy),
        (640, 480, 1280, 720, 0, 0)
    );
    assert_eq!(fit_plan(0, 0, 100, 100, Fit::Crop).sw, 0);
    // letterbox: black bars at the sides, the picture in the middle
    let src = vec![255u8; 64 * 48 * 4];
    let mut out = Yuv::new(128, 72);
    fit_rgba(&src, 64, 48, &mut out, Fit::Letterbox);
    assert_eq!((out.y[36 * 128 + 4], out.y[36 * 128 + 64]), (16, 235));
    let (w, h, rgba) = to_rgba(&out, 64);
    assert_eq!((w, h), (64, 36));
    assert!(rgba[(18 * 64 + 32) * 4] > 250 && rgba[(18 * 64 + 1) * 4] < 5);
}

#[test]
fn overlay_layout_text_and_snap() {
    let mut l = Layout::default();
    l.blocks.push(Block {
        kind: BlockKind::Rolling,
        text: "a\\b\nc".into(),
        direction: 1,
        chars_per_sec: 2.5,
        ..Default::default()
    });
    l.blocks.push(Block {
        kind: BlockKind::Param,
        param: Param::MuxRate,
        color: 0xFF00FF00,
        background: false,
        ..Default::default()
    });
    let text = save_layout(&l);
    assert!(text.contains("text=a\\\\b\\nc\n") && text.contains("param=16\n"));
    assert_eq!(load_layout(&text), l);
    assert!(!l.is_static());
    assert_eq!(
        load_layout("kind=1\n[block]\nkind=9\nparam=99\nfont=1\n").blocks[0].font_px,
        6.0
    );
    // snapping: to the picture edge, to the centre line, to the side of another block; not when far away
    let r = Rect {
        x: 3.0,
        y: 200.0,
        w: 100.0,
        h: 20.0,
    };
    assert_eq!(snap_rect(r, &[], 640.0, 480.0, 6.0).x, 0.0);
    assert_eq!(
        snap_rect(Rect { x: 268.0, ..r }, &[], 640.0, 480.0, 6.0).x,
        270.0
    );
    let other = Rect {
        x: 300.0,
        y: 100.0,
        w: 50.0,
        h: 50.0,
    };
    assert_eq!(
        snap_rect(
            Rect {
                x: 352.0,
                y: 146.0,
                ..r
            },
            &[other],
            640.0,
            480.0,
            6.0
        ),
        Rect {
            x: 350.0,
            y: 150.0,
            ..r
        }
    );
    assert_eq!(
        snap_rect(Rect { x: 40.0, ..r }, &[], 640.0, 480.0, 6.0).x,
        40.0
    );
}

#[test]
fn overlay_without_a_font_draws_boxes_only() {
    let mut r = OverlayRenderer::new();
    assert!(!r.set_font(b"not a font") && !r.has_font());
    let s = Settings::default();
    let b = Block {
        text: "abcd".into(),
        font_px: 20.0,
        x: 0.5,
        y: 0.5,
        ..Default::default()
    };
    assert_eq!(
        OverlayRenderer::block_text(
            &Block {
                kind: BlockKind::Param,
                text: "Mux".into(),
                param: Param::MuxRate,
                ..b.clone()
            },
            &s
        ),
        "Mux: 2570 kbit/s"
    );
    let rect = r.block_rect(&b, &s, 200, 100);
    // 4 characters of 0.55 x 20 px, padding 5 px each side; one line of 1.2 x 20 px
    assert_eq!(
        rect,
        Rect {
            x: 100.0,
            y: 50.0,
            w: 54.0,
            h: 34.0
        }
    );
    let mut rgba = Vec::new();
    r.render(&Layout { blocks: vec![b] }, &s, 0.0, 200, 100, &mut rgba);
    assert_eq!(rgba[(60 * 200 + 120) * 4 + 3], 0x99);
    assert_eq!(rgba[(10 * 200 + 10) * 4 + 3], 0);
    // a logo file that does not exist draws nothing and does not fail
    let logo = Block {
        kind: BlockKind::Logo,
        text: "/nonexistent.png".into(),
        ..Default::default()
    };
    r.render(&Layout { blocks: vec![logo] }, &s, 0.0, 64, 64, &mut rgba);
    assert!(rgba.iter().all(|v| *v == 0));
}

#[test]
fn addresses() {
    assert!(
        is_multicast("239.1.1.1")
            && is_multicast("224.0.0.5")
            && !is_multicast("192.168.1.20")
            && !is_multicast("host")
    );
    assert_eq!(
        stream_url(Output::Rtp, "192.168.1.20", 5000),
        "rtp://192.168.1.20:5000"
    );
    assert_eq!(stream_url(Output::File, "x", 1), "");
    assert_eq!(
        vlc_open_url(Output::Rtp, "192.168.1.20", 5000),
        "rtp://@:5000"
    );
    assert_eq!(
        vlc_open_url(Output::Udp, "239.1.1.1", 5000),
        "udp://@239.1.1.1:5000"
    );
}
