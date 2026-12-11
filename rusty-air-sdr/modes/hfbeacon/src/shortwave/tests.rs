// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Shortwave through the real path (port of tests/shortwave/test_shortwave_path.cpp, the parts whose decoders exist
//! here): the synthetic HF slice into the receiver, the decoders switched on by their settings, text out.

use super::signal::*;
use super::*;
use crate::common::abuse;

struct Rig {
    rx: ShortwaveReceiver,
    g: SwGen,
    conj: bool,
    text: std::collections::BTreeMap<String, String>,
    decodes: Vec<String>,
    audio: Vec<f32>,
}

impl Rig {
    fn new(cfg: SwGenConfig) -> Rig {
        let mut rx = ShortwaveReceiver::new();
        rx.set_tuning(10.0e6, 0.0);
        Rig {
            rx,
            g: SwGen::new(RATE, cfg),
            conj: false,
            text: Default::default(),
            decodes: Vec::new(),
            audio: Vec::new(),
        }
    }
    fn set(&mut self, k: &str, v: &str) {
        self.rx.set_param(k, v).unwrap();
    }
    fn run(&mut self, sec: f64, block: usize) {
        let mut x = vec![Complex32::default(); block];
        let mut out = RxOutput::default();
        let n = (sec * RATE) as usize / block;
        for _ in 0..n {
            self.g.fill(&mut x);
            if self.conj {
                x.iter_mut().for_each(|z| *z = z.conj());
            }
            out.clear();
            self.rx.process(&x, &mut out);
            for t in &out.text {
                self.text
                    .entry(t.channel.clone())
                    .or_default()
                    .push_str(&t.text);
            }
            self.decodes
                .extend(out.decodes.iter().map(|d| d.summary.clone()));
            if let Some(a) = &out.audio {
                self.audio.extend_from_slice(&a.samples);
            }
        }
    }
    fn all_text(&self, prefix: &str) -> String {
        self.text
            .iter()
            .filter(|(k, _)| k.starts_with(prefix))
            .map(|(_, v)| v.as_str())
            .collect()
    }
}

/// The decoder's text: each signal's on a line of its own.
fn dt(r: &Rig, d: Dec) -> String {
    r.rx.decoder_text(d)
        .into_iter()
        .map(|(k, v)| format!("[{k}] {v}\n"))
        .collect()
}

fn cfg(am: bool, rtty: bool, cw: bool, psk: bool) -> SwGenConfig {
    SwGenConfig {
        am,
        rtty,
        cw,
        psk,
        ..Default::default()
    }
}

#[test]
fn am_station_heard() {
    let mut r = Rig::new(cfg(true, true, true, true));
    r.set("channel", "5000");
    r.run(2.0, 4096);
    let a = &r.audio[r.audio.len() / 2..];
    let tone = rusty_air_sdr_dsp::goertzel::tone_amplitude(a, AUDIO_RATE as f32, 1000.0);
    let other = rusty_air_sdr_dsp::goertzel::tone_amplitude(a, AUDIO_RATE as f32, 1700.0);
    assert!(
        tone > 0.2 && tone > 20.0 * other,
        "1 kHz {tone}, 1.7 kHz {other}"
    );
    assert!(
        r.rx.listener().level_db > -25.0,
        "{}",
        r.rx.listener().level_db
    );
    // AM is not shifted by a running decoder
    r.set("rtty", "true");
    assert_eq!(r.rx.listener().channel(), 5000.0);
}

#[test]
fn three_decoders_in_parallel() {
    let mut r = Rig::new(cfg(true, true, true, true));
    r.set("demod", "usb");
    r.set("channel", "31360");
    for k in ["rtty", "cw", "psk"] {
        r.set(k, "true");
    }
    assert_eq!(r.rx.router().running(), vec![Dec::Rtty, Dec::Cw, Dec::Psk]);
    // USB listening follows the newest decoder's pitch (PSK31: 1500 Hz)
    assert_eq!(r.rx.listener().channel(), 31360.0 - 1500.0);
    r.run(24.0, 4096);
    let rt = dt(&r, Dec::Rtty);
    let cw = dt(&r, Dec::Cw);
    let ps = dt(&r, Dec::Psk);
    assert!(rt.contains("CQ CQ DE ONAIR"), "RTTY: {rt:?}");
    assert!(cw.contains("DE ONAIR"), "CW: {cw:?}");
    assert!(ps.contains("LY2ABC"), "PSK: {ps:?}");
    assert!(r.all_text("RTTY").contains("CQ CQ DE ONAIR"));
    // stopping one leaves the others
    assert_eq!(r.rx.running(), vec![Dec::Rtty, Dec::Cw, Dec::Psk]);
    r.set("cw", "false");
    let before = dt(&r, Dec::Psk).len();
    r.run(2.0, 4096);
    assert_eq!(r.rx.running(), vec![Dec::Rtty, Dec::Psk]);
    assert!(dt(&r, Dec::Psk).len() >= before);
    assert!(r.rx.status().text.contains("PSK31"));
}

#[test]
fn rtty_with_offset_and_noise_follows_retune() {
    // RTTY alone at 15 dB in 3 kHz, the whole slice 140 Hz off
    let mut r = Rig::new(SwGenConfig {
        snr_db: 15.0,
        cfo_hz: 140.0,
        ..cfg(false, true, false, false)
    });
    r.set("channel", "31360");
    r.set("rtty", "true");
    r.run(16.0, 4096);
    let before = dt(&r, Dec::Rtty);
    assert!(before.contains("CQ CQ DE ONAIR"), "{before:?}");
    // a small move keeps decoding and keeps the text
    r.set("channel", "31420");
    r.run(8.0, 4096);
    let small = dt(&r, Dec::Rtty);
    assert!(
        small.len() > before.len() && small.starts_with(&before[..12.min(before.len())]),
        "{small:?}"
    );
    // tuned away: nothing new; back: decoding again
    r.set("channel", "36000");
    r.run(1.0, 4096);
    let away = dt(&r, Dec::Rtty).len();
    r.run(8.0, 4096);
    let away2 = dt(&r, Dec::Rtty).len();
    assert!(away2 <= away + 3, "{away} -> {away2}");
    r.set("channel", "31360");
    r.run(12.0, 4096);
    let back = dt(&r, Dec::Rtty).len();
    assert!(back > away2 + 20, "{away2} -> {back}");
}

#[test]
fn lower_sideband_decoder_on_a_mirrored_capture() {
    let mut r = Rig::new(cfg(false, false, false, true));
    r.conj = true;
    r.set("channel", "-31360");
    r.set("decoder_sideband", "lower");
    r.set("psk", "true");
    r.run(14.0, 4096);
    let t = dt(&r, Dec::Psk);
    assert!(t.contains("CQ CQ DE LY2ABC"), "{t:?}");
}

#[test]
fn schedule_lookup() {
    let dir = std::env::temp_dir().join(format!("rusty-air-sdr-sw-test-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("eibi.csv");
    std::fs::write(
        &path,
        "kHz:75;Time(UTC):93;Days:59;ITU:49;Station:201;Lng:49;Target:62;Remarks:135;P:35;Start:60;Stop:60;\n\
         9420;2200-0200;Mo-Fr;GRC;Voice of Greece;GR;Eu;;1;;\n\
         9422;0000-2400;;HOL;Other station;E;Eu;;1;;\n\
         9435;0000-2400;;HOL;Too far;E;Eu;;1;;\n",
    )
    .unwrap();
    let mut rx = ShortwaveReceiver::new();
    rx.set_param("schedule_file", path.to_str().unwrap())
        .unwrap();
    let t = 1_796_772_600.0; // 2026-12-08 23:30:00 UTC
    rx.set_time(Some(t));
    rx.set_tuning(9.42e6, 0.0);
    let mut out = RxOutput::default();
    let x = vec![Complex32::default(); 9600];
    let mut decodes = Vec::new();
    let mut tables = Vec::new();
    for _ in 0..12 {
        out.clear();
        rx.process(&x, &mut out);
        decodes.extend(out.decodes.iter().map(|d| d.summary.clone()));
        tables.extend(
            out.tables
                .iter()
                .filter(|t| t.key == "sw-schedule")
                .cloned(),
        );
    }
    assert_eq!(
        decodes,
        vec!["Probably Voice of Greece (schedule, estimated)".to_string()],
        "{decodes:?}"
    );
    let last = tables.last().unwrap();
    assert_eq!(last.rows.len(), 2, "{:?}", last.rows);
    assert!(last.title.contains("31 m"));
    // the channel marker moves the lookup: 9435 kHz
    rx.set_param("channel", "15000").unwrap();
    for _ in 0..12 {
        out.clear();
        rx.process(&x, &mut out);
        decodes.extend(out.decodes.iter().map(|d| d.summary.clone()));
    }
    assert_eq!(
        decodes.last().map(|s| s.as_str()),
        Some("Probably Too far (schedule, estimated)")
    );
    // a missing file and a file that is no schedule are errors, the list is then empty
    assert!(
        rx.set_param("schedule_file", dir.join("none.csv").to_str().unwrap())
            .is_err()
    );
    std::fs::write(dir.join("junk.csv"), [0u8, 159, 146, 150, 59, 10]).unwrap();
    assert!(
        rx.set_param("schedule_file", dir.join("junk.csv").to_str().unwrap())
            .is_err()
    );
    assert!(rx.set_param("learn_interval", "x").is_err());
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn block_sizes_give_the_same_text() {
    let run = |block: usize| {
        let mut r = Rig::new(cfg(false, false, true, false));
        r.set("channel", "31360");
        r.set("cw", "true");
        r.run(10.0, block);
        (r.all_text(""), r.decodes)
    };
    let a = run(4096);
    assert!(a.0.contains("DE ONAIR"), "{a:?}");
    assert_eq!(a, run(37));
    assert_eq!(a, run(1));
}

#[test]
fn survives_abuse() {
    let mut rx = ShortwaveReceiver::new();
    for k in ["rtty", "cw", "psk", "hfid"] {
        rx.set_param(k, "true").unwrap();
    }
    rx.set_param("demod", "lsb").unwrap();
    abuse(&mut rx);
    assert!(rx.set_param("channel", "NaN").is_err() || rx.listener().channel().is_finite());
}
