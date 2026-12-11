// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::overlay::{Block, BlockKind};
use crate::params::{FrameTypes, TsContent, estimate};
use rusty_air_sdr_mode_tvcore::ts::{pcr_seconds, pid_of};
use std::collections::HashMap;
use std::process::Command;

fn temp(name: &str) -> std::path::PathBuf {
    let d = std::env::temp_dir().join(format!("rusty-air-sdr-videogen-gen-{}-{name}", std::process::id()));
    std::fs::create_dir_all(&d).unwrap();
    d
}

fn file_config(dir: &std::path::Path, seconds: f64) -> GenConfig {
    let mut c = GenConfig {
        output: Output::File,
        seconds,
        ..Default::default()
    };
    c.ts_path = dir.join("out.ts").to_string_lossy().to_string();
    c.enc.width = 352;
    c.enc.height = 288;
    c.enc.fps = 25.0;
    c
}

fn make(c: GenConfig) -> (Vec<u8>, GenStats) {
    let path = c.ts_path.clone();
    let mut g = VideoGenerator::new();
    g.start(c).unwrap();
    assert!(g.wait(Duration::from_secs(120)));
    let s = g.stats();
    assert!(s.finished && s.error.is_empty(), "{}", s.error);
    (std::fs::read(path).unwrap(), s)
}

/// Checks the packets: sync bytes, continuity per PID, the PCR against the place in the file. Returns packets per PID.
fn check_ts(ts: &[u8], mux_bps: f64) -> HashMap<u16, usize> {
    assert!(!ts.is_empty() && ts.len().is_multiple_of(188));
    let mut count: HashMap<u16, usize> = HashMap::new();
    let mut cc: HashMap<u16, u8> = HashMap::new();
    let mut last_pcr = -1.0;
    for (i, p) in ts.chunks_exact(188).enumerate() {
        assert_eq!(p[0], 0x47);
        let pid = pid_of(p);
        *count.entry(pid).or_default() += 1;
        if pid != 0x1FFF {
            // the counter goes up with a payload and stays without one
            let (c, step) = (p[3] & 15, (p[3] >> 4) & 1);
            if let Some(prev) = cc.insert(pid, c) {
                assert_eq!(
                    c,
                    (prev + step) & 15,
                    "continuity of PID {pid:#x} at packet {i}"
                );
            }
        }
        if let Some(pcr) = pcr_seconds(p) {
            let t = i as f64 * 1504.0 / mux_bps;
            assert!((pcr - t).abs() < 1e-6, "PCR {pcr} at {t}");
            assert!(
                pcr - last_pcr < 0.05 || last_pcr < 0.0,
                "PCR gap {}",
                pcr - last_pcr
            );
            last_pcr = pcr;
        }
    }
    count
}

#[test]
fn a_file_has_the_streams_at_the_mux_rate() {
    let dir = temp("a");
    let mut c = file_config(&dir, 3.0);
    c.enc.content = TsContent::VideoMultiAudio;
    c.enc.audio_tracks = 2;
    let bud = estimate(&c.enc);
    let (ts, s) = make(c);
    let count = check_ts(&ts, bud.mux as f64 * 1000.0);
    for pid in [0u16, 0x11, 0x1000, 0x100, 0x101, 0x102] {
        assert!(count.get(&pid).copied().unwrap_or(0) > 0, "PID {pid:#x}");
    }
    assert_eq!(s.frames, 75);
    // constant rate: 3 s and the short tail that carries the last pictures
    let secs = ts.len() as f64 * 8.0 / (bud.mux as f64 * 1000.0);
    assert!((3.0..3.8).contains(&secs), "{secs}");
    // PAT 10 times a second
    assert!((30..=40).contains(&count[&0]), "{}", count[&0]);
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn the_overlay_and_a_still_picture() {
    let dir = temp("b");
    // a still picture: red on the left, blue on the right
    let png = dir.join("in.png");
    let mut img = image::RgbaImage::new(64, 48);
    for (x, _, p) in img.enumerate_pixels_mut() {
        *p = if x < 32 {
            image::Rgba([255, 0, 0, 255])
        } else {
            image::Rgba([0, 0, 255, 255])
        };
    }
    img.save(&png).unwrap();
    let mut c = file_config(&dir, 1.0);
    c.source = Source::Picture;
    c.path = png.to_string_lossy().to_string();
    c.enc.frames = FrameTypes::Ip;
    c.overlay.blocks.push(Block {
        kind: BlockKind::Text,
        text: "no font, only the box".into(),
        ..Default::default()
    });
    let mut g = VideoGenerator::new();
    g.start(c.clone()).unwrap();
    assert!(g.start(c.clone()).is_err() || !g.running());
    assert!(g.wait(Duration::from_secs(60)));
    let p = g.preview(0).unwrap();
    let px = |x: usize, y: usize| &p.rgba[(y * p.w + x) * 4..(y * p.w + x) * 4 + 3];
    let (l, r) = (px(p.w / 8, p.h * 3 / 4), px(p.w * 7 / 8, p.h * 3 / 4));
    assert!(
        l[0] > 200 && l[2] < 60 && r[2] > 200 && r[0] < 60,
        "{l:?} {r:?}"
    );
    // the dark box of the text block at the top left
    let b = px(p.w / 10, p.h / 12);
    assert!(b[0] < 140 && b[0] > 40, "{b:?}");
    // a still picture costs little: almost all of the stream is null packets and tables
    let ts = std::fs::read(&c.ts_path).unwrap();
    let count = check_ts(&ts, estimate(&c.enc).mux as f64 * 1000.0);
    assert!(
        count[&0x100] * 3 < ts.len() / 188,
        "{} of {}",
        count[&0x100],
        ts.len() / 188
    );
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn wrong_settings_are_refused() {
    let mut g = VideoGenerator::new();
    let mut c = GenConfig {
        preview_only: true,
        ..Default::default()
    };
    c.enc.width = 721;
    assert!(g.start(c.clone()).is_err());
    c.enc.width = 720;
    c.enc.auto_pids = false;
    c.enc.audio_pid = c.enc.video_pid;
    assert!(g.start(c.clone()).is_err());
    c.enc.auto_pids = true;
    c.source = Source::Picture;
    c.path = "/nonexistent/picture.png".into();
    assert!(g.start(c.clone()).is_err());
    c.source = Source::Generator;
    c.output = Output::File;
    c.preview_only = false;
    assert!(g.start(c.clone()).is_err(), "no file name");
    c.enc.auto_mux = false;
    c.enc.mux_kbps = 100;
    c.ts_path = "x.ts".into();
    assert!(g.start(c).is_err(), "mux rate far too low");
}

#[test]
fn a_stream_goes_out_as_rtp_and_the_preview_runs() {
    let rx = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
    rx.set_read_timeout(Some(Duration::from_secs(10))).unwrap();
    let mut c = GenConfig {
        output: Output::Rtp,
        port: rx.local_addr().unwrap().port(),
        ..Default::default()
    };
    c.enc.width = 160;
    c.enc.height = 120;
    let mut g = VideoGenerator::new();
    g.start(c.clone()).unwrap();
    let mut buf = [0u8; 2000];
    let mut seq = None;
    for _ in 0..5 {
        let n = rx.recv(&mut buf).unwrap();
        assert_eq!(n, 12 + 7 * 188);
        assert_eq!(
            (buf[0], buf[1], buf[12], buf[12 + 188]),
            (0x80, 33, 0x47, 0x47)
        );
        let s = u16::from_be_bytes([buf[2], buf[3]]);
        if let Some(prev) = seq {
            assert_eq!(s, u16::wrapping_add(prev, 1));
        }
        seq = Some(s);
    }
    g.stop();
    assert!(!g.running() && g.stats().finished);
    // preview only: pictures, and nothing sent
    c.preview_only = true;
    g.start(c).unwrap();
    std::thread::sleep(Duration::from_millis(400));
    assert!(g.preview(0).is_some());
    g.stop();
    assert_eq!(g.stats().bytes, 0);
}

/// With the programs `ffprobe` and `ffmpeg` installed: they must find the streams and decode the file without a
/// complaint.
#[test]
fn ffmpeg_plays_the_file() {
    if !Command::new("ffprobe")
        .arg("-version")
        .output()
        .is_ok_and(|o| o.status.success())
    {
        return;
    }
    let dir = temp("c");
    let c = file_config(&dir, 4.0);
    let path = c.ts_path.clone();
    make(c);
    let probe = Command::new("ffprobe")
        .args([
            "-v",
            "error",
            "-show_entries",
            "stream=codec_name,width,height,sample_rate:program=program_id",
        ])
        .args(["-of", "default=nw=1", &path])
        .output()
        .unwrap();
    let text = String::from_utf8_lossy(&probe.stdout).to_string();
    for want in [
        "codec_name=mpeg2video",
        "width=352",
        "height=288",
        "codec_name=mp2",
        "sample_rate=48000",
    ] {
        assert!(text.contains(want), "{want} not in {text}");
    }
    let dec = Command::new("ffmpeg")
        .args([
            "-v", "warning", "-threads", "1", "-i", &path, "-f", "null", "-",
        ])
        .output()
        .unwrap();
    let log = String::from_utf8_lossy(&dec.stderr).to_string();
    assert!(
        dec.status.success() && log.trim().is_empty(),
        "ffmpeg: {log}"
    );
    let _ = std::fs::remove_dir_all(dir);
}

/// By hand: `RUSTYAIRSDR_FONT=<ttf> cargo test -p rusty-air-sdr-videogen sample_file -- --ignored` writes a sample to the
/// temporary folder (defaults of the window, with an overlay).
#[test]
#[ignore]
fn sample_file() {
    let dir = std::env::temp_dir().join("rusty-air-sdr-videogen-sample");
    std::fs::create_dir_all(&dir).unwrap();
    let mut c = GenConfig {
        output: Output::File,
        seconds: 6.0,
        ..Default::default()
    };
    c.ts_path = dir.join("sample.ts").to_string_lossy().to_string();
    c.font = std::env::var("RUSTYAIRSDR_FONT")
        .ok()
        .and_then(|f| std::fs::read(f).ok())
        .map(Arc::new);
    c.overlay.blocks.push(Block {
        text: "RustyAirSDR\ntest".into(),
        font_px: 40.0,
        ..Default::default()
    });
    c.overlay.blocks.push(Block {
        kind: BlockKind::Param,
        param: crate::params::Param::VideoBitrate,
        text: "Video".into(),
        y: 0.3,
        ..Default::default()
    });
    c.overlay.blocks.push(Block {
        kind: BlockKind::Rolling,
        text: "Rolling text goes through this band".into(),
        y: 0.85,
        w: 0.9,
        chars_per_sec: 6.0,
        color: 0xFF00FFFF,
        ..Default::default()
    });
    let t = Instant::now();
    let (ts, s) = make(c);
    eprintln!(
        "{} bytes, {:?}, {:.0} kbit/s, level {}, repeated {}",
        ts.len(),
        t.elapsed(),
        s.kbps,
        s.level,
        s.repeated_frames
    );
}
