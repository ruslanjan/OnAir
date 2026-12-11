// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests across the modules: the test multiplex through the front end.

use crate::frontend::TvFrontEnd;
use crate::ts::TsSink;
use crate::tsgen::{TsGen, TsGenConfig};
use rusty_air_sdr_core::{ModeId, RxOutput};

/// Run `seconds` of the test multiplex through a front end, in steps of `step` packets; collect everything.
fn run(fe: &mut TvFrontEnd, g: &mut TsGen, seconds: f64, step: usize) -> RxOutput {
    let pk = g.packets_for(seconds);
    let mut all = RxOutput::default();
    let dt = seconds * step as f64 / pk.len().max(1) as f64;
    for c in pk.chunks(step) {
        for p in c {
            fe.push_packet(p);
        }
        fe.advance(dt);
        let mut out = RxOutput::default();
        fe.output(&mut out);
        all.decodes.append(&mut out.decodes);
        all.images.append(&mut out.images);
        all.text.append(&mut out.text);
        all.tables.append(&mut out.tables);
        if let Some(a) = out.audio {
            match &mut all.audio {
                Some(b) => b.samples.extend_from_slice(&a.samples),
                None => all.audio = Some(a),
            }
        }
    }
    all
}

#[test]
fn front_end_plays_the_test_multiplex() {
    let mut fe = TvFrontEnd::new(ModeId("test"));
    let mut g = TsGen::new(TsGenConfig::default());
    let out = run(&mut fe, &mut g, 8.0, 50);
    let names: Vec<&str> = out.decodes.iter().map(|d| d.summary.as_str()).collect();
    assert_eq!(
        names,
        ["Service 1: RustyAirSDR One (TV)", "Service 2: RustyAirSDR Two (radio)"]
    );
    let a = out.audio.expect("sound");
    assert_eq!((a.rate, a.channels), (48000, 1));
    assert!(a.samples.len() > 48000 * 6, "{}", a.samples.len());
    let tail = &a.samples[a.samples.len() - 24000..];
    let amp = rusty_air_sdr_dsp::goertzel::tone_amplitude(tail, 48000.0, 400.0);
    assert!(amp > 0.02, "{amp}");
    let services = out
        .tables
        .iter()
        .rev()
        .find(|t| t.key == "services")
        .unwrap();
    assert_eq!(services.rows.len(), 2);
    assert_eq!(services.rows[0][2], "RustyAirSDR One");
    let epg = out.tables.iter().rev().find(|t| t.key == "epg").unwrap();
    assert!(epg.rows.len() >= 8, "{epg:?}");
    let txt = |ch: &str| {
        out.text
            .iter()
            .filter(|t| t.channel == ch)
            .map(|t| t.text.clone())
            .collect::<Vec<_>>()
    };
    let captions = txt("captions");
    assert!(
        captions.iter().any(|c| c.starts_with("CAPTION 2")),
        "{captions:?}"
    );
    let ttx = txt("teletext");
    assert!(
        ttx.iter().any(|t| t.contains("RustyAirSDR test teletext")),
        "{ttx:?}"
    );
    let subs: Vec<_> = out.images.iter().filter(|i| i.key == "subtitles").collect();
    assert!(
        subs.iter().any(|i| i.width == 720 && i.is_valid()),
        "{subs:?}"
    );
    assert!(
        subs.iter().any(|i| i.width == 1),
        "the subtitles are cleared"
    );
    assert!(fe.status().locked, "{:?}", fe.status());
    assert!(
        fe.status().text.contains("RustyAirSDR One"),
        "{}",
        fe.status().text
    );
}

#[test]
fn teletext_subtitles_and_service_choice() {
    let mut fe = TvFrontEnd::new(ModeId("test"));
    fe.set_param("subtitles", "2").unwrap(); // the teletext track (DVB first)
    let mut g = TsGen::new(TsGenConfig::default());
    let out = run(&mut fe, &mut g, 3.0, 37);
    let subs: Vec<_> = out
        .text
        .iter()
        .filter(|t| t.channel == "subtitles")
        .collect();
    assert!(
        subs.iter().any(|t| t.text.starts_with("Teletext subtitle")),
        "{subs:?}"
    );
    fe.set_param("service", "2").unwrap();
    let out = run(&mut fe, &mut g, 2.0, 1);
    assert!(out.audio.is_some());
    assert_eq!(fe.player().service(), Some(2));
    assert!(fe.set_param("service", "x").is_err());
    assert!(fe.set_param("nope", "1").is_err());
}

#[test]
fn front_end_survives_junk() {
    let mut fe = TvFrontEnd::new(ModeId("test"));
    let mut x = 99u64;
    let mut rnd = || {
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        x
    };
    let mut g = TsGen::new(TsGenConfig::default());
    for (k, mut p) in g.packets_for(3.0).into_iter().enumerate() {
        // damage one packet in five
        if k % 5 == 0 {
            for _ in 0..8 {
                let i = 1 + (rnd() % 187) as usize;
                p[i] = rnd() as u8;
            }
        }
        fe.push_packet(&p);
        if k % 100 == 0 {
            fe.advance(0.01);
            fe.output(&mut RxOutput::default());
        }
    }
    for _ in 0..2000 {
        let mut p = [0u8; 188];
        for b in p.iter_mut() {
            *b = rnd() as u8;
        }
        p[0] = 0x47;
        fe.push_packet(&p);
    }
    fe.mark_loss();
    fe.advance(f64::NAN);
    fe.output(&mut RxOutput::default());
    let _ = fe.status();
}

/// With the `video` feature: the H.264 colour bars of the test multiplex come out as pictures.
#[cfg(feature = "video")]
#[test]
fn h264_pictures() {
    let mut fe = TvFrontEnd::new(ModeId("test"));
    let mut g = TsGen::new(TsGenConfig::default());
    let out = run(&mut fe, &mut g, 3.0, 50);
    let pics: Vec<_> = out.images.iter().filter(|i| i.key == "video").collect();
    assert!(!pics.is_empty(), "no pictures");
    let p = pics.last().unwrap();
    assert_eq!((p.width, p.height), (320, 240));
    assert!(p.is_valid());
    // the first bar is white-ish, the last black-ish (the bars move; look at a whole row's spread)
    let row: Vec<u8> = p.rgba[(120 * 320) * 4..(121 * 320) * 4]
        .chunks(4)
        .map(|c| c[1])
        .collect();
    assert!(
        row.iter().any(|&v| v > 200) && row.iter().any(|&v| v < 50),
        "{row:?}"
    );
    // about 10 pictures a second at most
    assert!(pics.len() <= 35, "{}", pics.len());
}
