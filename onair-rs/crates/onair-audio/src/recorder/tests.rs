// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::timefmt::Utc;
use crate::wav::read_wav;

fn tmp(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("onair-rec-{}-{name}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    d
}

fn tone(n: usize, amp: f32) -> Vec<f32> {
    (0..n)
        .flat_map(|i| {
            let v = amp * (i as f32 * 0.1).sin();
            [v, v]
        })
        .collect()
}

#[test]
fn ungated_mono() {
    let d = tmp("plain");
    let p = d.join("a.wav");
    let mut w = RecWriter::new(p.clone(), AudioRecOptions::default());
    for _ in 0..10 {
        w.push(8000, &tone(800, 0.5));
    }
    w.close();
    let a = read_wav(&p).unwrap();
    assert_eq!((a.rate, a.channels, a.frames()), (8000, 1, 8000));
    assert_eq!(w.stats().files, 1);
    std::fs::remove_dir_all(d).ok();
}

#[test]
fn stereo_is_kept() {
    let d = tmp("st");
    let p = d.join("a.wav");
    let mut w = RecWriter::new(p.clone(), AudioRecOptions::default());
    let st: Vec<f32> = (0..16000)
        .map(|i| if i % 2 == 0 { 0.3 } else { -0.3 })
        .collect();
    w.push(8000, &st);
    w.close();
    assert_eq!(read_wav(&p).unwrap().channels, 2);
    std::fs::remove_dir_all(d).ok();
}

#[test]
fn gate_and_split() {
    let d = tmp("split");
    let p = d.join("a.wav");
    let o = AudioRecOptions {
        gated: true,
        split: true,
        ..Default::default()
    };
    let mut w = RecWriter::new(p.clone(), o);
    let rate = 8000;
    let silence = vec![0.0f32; 2 * rate as usize * 6]; // 6 s
    for _ in 0..2 {
        w.push(rate, &silence);
        w.push(rate, &tone(rate as usize, 0.5)); // 1 s of sound
    }
    w.push(rate, &silence);
    w.close();
    let s = w.stats();
    assert_eq!(s.files, 2);
    for n in 1..=2 {
        let a = read_wav(nth_path(&p, n)).unwrap();
        // 1 s of sound + 0.3 s pre-roll + 1.5 s hang (to 20 ms blocks)
        assert!((a.seconds() - 2.8).abs() < 0.05, "{}", a.seconds());
    }
    assert!(!nth_path(&p, 3).exists());
    std::fs::remove_dir_all(d).ok();
}

#[test]
fn gate_without_split_cuts_silence() {
    let d = tmp("gate");
    let p = d.join("a.wav");
    let o = AudioRecOptions {
        gated: true,
        ..Default::default()
    };
    let mut w = RecWriter::new(p.clone(), o);
    let silence = vec![0.0f32; 2 * 8000 * 5];
    w.push(8000, &silence);
    w.push(8000, &tone(8000, 0.5));
    w.push(8000, &silence);
    w.push(8000, &tone(8000, 0.5));
    w.close();
    let a = read_wav(&p).unwrap();
    // 0.3 pre-roll + 1 s + 1.52 s hang, then 0.3 pre-roll + 1 s
    assert!((a.seconds() - 4.12).abs() < 0.05, "{}", a.seconds());
    std::fs::remove_dir_all(d).ok();
}

#[test]
fn rate_change_starts_a_new_file() {
    let d = tmp("rate");
    let p = d.join("a.wav");
    let mut w = RecWriter::new(p.clone(), AudioRecOptions::default());
    w.push(8000, &tone(8000, 0.5));
    w.push(48000, &tone(48000, 0.5));
    w.close();
    assert_eq!(read_wav(&p).unwrap().rate, 8000);
    assert_eq!(read_wav(nth_path(&p, 2)).unwrap().rate, 48000);
    std::fs::remove_dir_all(d).ok();
}

#[test]
fn through_the_tap() {
    let d = tmp("tap");
    let p = d.join("x/a.wav");
    let mut r = AudioRecorder::new();
    let mut tap = r.tap();
    r.start(&p, AudioRecOptions::default()).unwrap();
    let blk = AudioBlock {
        rate: 8000,
        channels: 1,
        samples: vec![0.25; 800],
    };
    let mut ctx = TapCtx::default();
    for _ in 0..20 {
        tap.event(&TapEvent::Audio(&blk), &mut ctx);
    }
    std::thread::sleep(Duration::from_millis(100));
    r.stop();
    let s = r.stats();
    assert!(!s.active);
    assert!((s.seconds - 2.0).abs() < 1e-9, "{s:?}");
    assert_eq!(read_wav(&p).unwrap().frames(), 16000);
    std::fs::remove_dir_all(d).ok();
}

#[test]
fn names() {
    let t = Utc::from_unix(1_792_232_100);
    assert_eq!(
        audio_file_name("fm", 93.9e6, t),
        "onair_audio_fm_93.900MHz_20261017-101500.wav"
    );
    assert_eq!(
        audio_file_name("", 0.0, t),
        "onair_audio_audio_20261017-101500.wav"
    );
}

#[test]
fn cleaned_recording_skips_silence() {
    let d = tmp("clean");
    let p = d.join("a.wav");
    let mut s = crate::AudioProfile::Nfm.preset().with_master(true);
    s.rec_cleaned = true;
    s.skip_silence = true;
    let o = AudioRecOptions::default().with_cleanup(&s);
    assert!(o.cleanup.is_some());
    assert!(
        AudioRecOptions::default()
            .with_cleanup(&CleanupSettings::default())
            .cleanup
            .is_none()
    );
    let mut w = RecWriter::new(p.clone(), o);
    // 6 s of faint noise: the clean-up gate closes, the file stays short
    let mut x = 1u32;
    for _ in 0..300 {
        let blk: Vec<f32> = (0..320)
            .flat_map(|_| {
                x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                let v = 0.002 * ((x >> 8) as f32 / (1u32 << 24) as f32 - 0.5);
                [v, v]
            })
            .collect();
        w.push(16000, &blk);
    }
    w.close();
    let frames = read_wav(&p).map(|a| a.frames()).unwrap_or(0);
    assert!(frames < 16000 * 5, "{frames}");
    std::fs::remove_dir_all(d).ok();
}

#[test]
fn mp3_recording_makes_an_mp3_file() {
    if !mp3_available() {
        return; // no LAME library on this computer
    }
    let dir = std::env::temp_dir().join(format!("onair-mp3-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let o = AudioRecOptions {
        format: AudioFormat::Mp3,
        ..Default::default()
    };
    let mut w = RecWriter::new(dir.join("a.wav"), o);
    let tone: Vec<f32> = (0..48_000)
        .flat_map(|i| [(i as f32 * 0.05).sin() * 0.5; 2])
        .collect();
    w.push(48_000, &tone);
    w.close();
    assert!(!w.failed(), "{}", w.stats().error);
    let data = std::fs::read(dir.join("a.mp3")).unwrap();
    // an MPEG audio frame starts with 11 set bits
    assert!(data.len() > 4_000 && data[0] == 0xFF && data[1] & 0xE0 == 0xE0);
    assert_eq!(w.stats().bytes, data.len() as u64);
    std::fs::remove_dir_all(&dir).ok();
}
