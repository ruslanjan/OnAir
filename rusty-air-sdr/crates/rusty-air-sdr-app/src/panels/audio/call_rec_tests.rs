// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! "Record each call" from the decodes and the sound of a receiver.

use super::call_rec::CallRecorder;
use rusty_air_sdr_audio::read_wav;
use rusty_air_sdr_core::{AudioBlock, Decode, ModeId};
use rusty_air_sdr_engine::Snapshot;
use std::path::PathBuf;
use std::time::Duration;

fn tmp(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("rusty-call-rec-{}-{name}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    d
}

fn snap() -> Snapshot {
    Snapshot { running: true, mode: Some(ModeId("dmr")), center: 403_700_000.0, offset: 74_000.0, ..Default::default() }
}

fn dmr(src: u32, tg: u32) -> Decode {
    Decode::new(ModeId("dmr"), "group call").field("slot", 1).field("kind", "group").field("source", src).field("destination", tg)
}

fn voice(rec: &CallRecorder, secs: f64) {
    let samples = (0..(secs * 8000.0) as usize).map(|i| 0.4 * (i as f32 * 0.2).sin()).collect();
    rec.feed(&AudioBlock { rate: 8000, channels: 1, samples });
}

fn wavs(dir: &PathBuf) -> Vec<PathBuf> {
    let mut v: Vec<PathBuf> = walk(dir).into_iter().filter(|p| p.extension().is_some_and(|e| e == "wav")).collect();
    v.sort();
    v
}

fn walk(dir: &PathBuf) -> Vec<PathBuf> {
    let Ok(rd) = std::fs::read_dir(dir) else { return Vec::new() };
    rd.flatten().flat_map(|e| if e.path().is_dir() { walk(&e.path()) } else { vec![e.path()] }).collect()
}

#[test]
fn each_call_gets_its_own_file_with_its_details() {
    let dir = tmp("two");
    let d = dir.to_string_lossy().into_owned();
    let mut rec = CallRecorder::default();
    let s = snap();
    rec.tick(true, &d, &s, &[dmr(2620001, 9)]);
    let (mode, path) = rec.current().expect("the call records");
    assert_eq!(mode, ModeId("dmr"));
    let name = path.file_name().unwrap().to_string_lossy().into_owned();
    assert!(name.ends_with("_dmr_403.774MHz_TG9_from_2620001.wav"), "{name}");
    assert_eq!(path.parent().unwrap().parent().unwrap().file_name().unwrap(), "Calls");
    voice(&rec, 1.5);
    // the end of the call; the file closes a moment later, with the sound still in the pipeline
    rec.tick(true, &d, &s, &[dmr(2620001, 9).field("voice_frames", 25).field("duration_s", "1.50").field("errors_pct", "0.4")]);
    assert!(rec.busy());
    std::thread::sleep(Duration::from_millis(600));
    rec.tick(true, &d, &s, &[]);
    assert!(!rec.busy());
    // a text message on the other slot is no call to record
    let msg = Decode::new(ModeId("dmr"), "message").field("slot", 2).field("source", 7).field("destination", 91).field("format", "short data").field("text", "hi");
    rec.tick(true, &d, &s, &[msg]);
    assert!(!rec.busy());
    // the next call, another talkgroup
    rec.tick(true, &d, &s, &[dmr(2620002, 262)]);
    voice(&rec, 0.5);
    rec.tick(true, &d, &s, &[dmr(2620002, 262).field("voice_frames", 8).field("duration_s", "0.50")]);
    std::thread::sleep(Duration::from_millis(600));
    rec.tick(true, &d, &s, &[]);
    rec.flush();
    let w = wavs(&dir);
    assert_eq!(w.len(), 2, "{w:?}");
    let first = w.iter().find(|p| p.to_string_lossy().contains("TG9_")).unwrap();
    let a = read_wav(first).unwrap();
    assert!((a.frames() as f64 / 8000.0 - 1.5).abs() < 0.01, "{} s", a.frames() as f64 / 8000.0);
    let j = std::fs::read_to_string(first.with_extension("json")).unwrap();
    for want in ["\"mode\": \"dmr\"", "\"frequency_hz\": 403774000", "\"to\": \"9\"", "\"from\": \"2620001\"", "\"group\": true", "\"slot\": \"1\"", "\"errors_pct\": 0.4", "\"audio_s\": 1.50"] {
        assert!(j.contains(want), "{want} not in {j}");
    }
    assert_eq!(rec.status().0, 2);
}

#[test]
fn encrypted_and_silent_calls_leave_no_file_and_off_records_nothing() {
    let dir = tmp("none");
    let d = dir.to_string_lossy().into_owned();
    let mut rec = CallRecorder::default();
    let s = snap();
    // off: the call is seen, nothing is recorded
    rec.tick(false, &d, &s, &[dmr(1, 2)]);
    assert!(!rec.busy());
    // encrypted from the start: never recorded
    rec.tick(true, &d, &s, &[dmr(1, 2).field("encrypted", "yes").field("slot", 2)]);
    assert!(rec.current().is_none_or(|c| !c.1.to_string_lossy().contains("TG2_")));
    // a call with no sound (no codec): its file goes at the end
    let mut stop = s.clone();
    stop.running = false;
    rec.tick(true, &d, &stop, &[]);
    rec.tick(true, &d, &s, &[dmr(5, 6)]);
    assert!(rec.busy());
    rec.tick(true, &d, &s, &[dmr(5, 6).field("voice_frames", 8).field("duration_s", "0.50")]);
    std::thread::sleep(Duration::from_millis(600));
    rec.tick(true, &d, &s, &[]);
    rec.flush();
    assert!(wavs(&dir).is_empty(), "{:?}", wavs(&dir));
}

/// A real recording (or the test signal), paced as the radio would give it:
/// `CALLREC_FILE=x.sigmf-data CALLREC_OFFSET=<Hz> CALLREC_CODECS=<folder of rusty-air-sdr-codec-ambe2>
/// RUSTYAIRSDR_CODEC_HOST=<rusty-air-sdr-codec-host> cargo test -p rusty-air-sdr-app --lib on_a_recording -- --ignored --nocapture`
#[test]
#[ignore = "needs a recording and a codec"]
fn on_a_recording() {
    use rusty_air_sdr_core::SourceKind;
    use rusty_air_sdr_engine::{Engine, EngineConfig};
    // no file: the built-in DMR test signal (a clear call, an encrypted call, messages), 20 s
    let file = std::env::var("CALLREC_FILE").ok();
    let offset: f64 = std::env::var("CALLREC_OFFSET").ok().and_then(|v| v.parse().ok()).unwrap_or(0.0);
    let _codecs = rusty_air_sdr_codecs::install_system(std::env::var_os("CALLREC_CODECS").map(PathBuf::from));
    let dir = tmp("real");
    let d = dir.to_string_lossy().into_owned();
    let cfg = EngineConfig {
        source: match &file {
            Some(f) => SourceKind::File { path: f.clone(), rate: None, center: None, looped: false },
            None => SourceKind::TestSignal(ModeId("dmr")),
        },
        mode: ModeId("dmr"),
        offset,
        audio: false,
        unpaced: false,
        ..EngineConfig::default()
    };
    let engine = Engine::spawn(cfg, true);
    let mut rec = CallRecorder::default();
    engine.add_tap(rec.tap());
    let mut calls = 0;
    loop {
        let idle = engine.is_idle() || (file.is_none() && engine.stream_seconds() > 20.0);
        let decodes = engine.take_decodes(10_000);
        for x in decodes.iter().filter(|x| x.fields.iter().any(|f| f.0 == "source")) {
            calls += 1;
            println!("{:>6.2} s  {}", engine.stream_seconds(), x.summary);
        }
        let snap = engine.snapshot();
        let was = rec.busy();
        rec.tick(true, &d, &snap, &decodes);
        if was != rec.busy() {
            println!("{:>6.2} s  recording {}", engine.stream_seconds(), rec.status().1.unwrap_or_else(|| "ends".into()));
        }
        if idle {
            break;
        }
        std::thread::sleep(Duration::from_millis(16));
    }
    // the receiver stopped: the last call ends
    let mut s = (*engine.snapshot()).clone();
    s.running = false;
    rec.tick(true, &d, &s, &[]);
    rec.flush();
    println!("{calls} call decodes");
    for w in wavs(&dir) {
        let a = read_wav(&w).unwrap();
        println!("{}  {:.2} s", w.display(), a.frames() as f64 / f64::from(a.rate.max(1)));
        println!("{}", std::fs::read_to_string(w.with_extension("json")).unwrap_or_default());
    }
}
