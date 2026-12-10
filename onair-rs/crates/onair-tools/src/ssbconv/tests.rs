// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the SSB conversations (synthetic signals only).

use super::synth::{Station, StationKind, make};
use super::*;

fn det(track: u32, t: f64, hz: f64, voice: bool, pitch: f32) -> Detection {
    Detection {
        track_id: track,
        time: t,
        dial_hz: hz,
        side: Side::Usb,
        confirmed: true,
        voice_now: voice,
        snr_db: 20.0,
        pitch_hz: pitch,
        since_t: t,
        audio: vec![0.0; 4000],
        audio_rate: 8000.0,
        ..Default::default()
    }
}

#[test]
fn bands_and_s_meter() {
    assert_eq!(band_info(7.1e6).band, "40 m");
    assert_eq!(convention_side(7.1e6), Side::Lsb);
    assert_eq!(convention_side(14.2e6), Side::Usb);
    assert_eq!(band_info(8.3e6).service, "Maritime SSB");
    assert_eq!(band_info(12.0e6).band, "HF");
    assert_eq!(s_text(24.0), "S5");
    assert_eq!(s_text(60.0), "S9+12");
    assert_eq!(fmt_time(0.0), "1970-01-01 00:00:00");
    assert_eq!(fmt_time(1_792_850_587.0), "2026-10-24 14:03:07");
}

#[test]
fn callsigns_in_text() {
    let v = find_amateur_callsigns(
        "this is whiskey one alpha bravo charlie, calling DL1XYZ and W1ABC again",
    );
    assert_eq!(v, vec!["W1ABC", "DL1XYZ"]);
    assert!(find_amateur_callsigns("hello there 123").is_empty());
}

/// Two stations on one frequency that alternate: one QSO with 2 voices.
#[test]
fn book_overs_speakers_and_end() {
    let mut b = ConversationBook::new(BookOptions::default());
    let mut ev = Vec::new();
    let mut t = 0.0;
    for over in 0..4 {
        let pitch = if over % 2 == 0 { 110.0 } else { 200.0 };
        for _ in 0..12 {
            t += 0.5;
            ev.extend(b.update(t, &[det(1, t, 14.2e6, true, pitch)]));
        }
        for _ in 0..6 {
            t += 0.5;
            ev.extend(b.update(t, &[det(1, t, 14.2e6, false, 0.0)]));
        }
    }
    let l = b.list(&Filter::default(), SortBy::Activity);
    assert_eq!(l.len(), 1);
    let c = &l[0];
    assert_eq!(c.overs, 4, "{c:?}");
    assert_eq!(c.speakers, 2);
    assert_eq!(c.kind, Kind::Qso);
    assert!(ev.iter().any(|e| e.kind == EventType::New));
    ev = b.tick(t + 40.0);
    assert!(ev.iter().any(|e| e.kind == EventType::Ended));
    assert!(b.find(c.id).unwrap().ended);
    // filters, export, timeline
    assert!(
        b.list(
            &Filter {
                hide_ended: true,
                ..Filter::default()
            },
            SortBy::Start
        )
        .is_empty()
    );
    assert!(b.to_csv().lines().count() == 2);
    let j: serde_json::Value = serde_json::from_str(&b.to_json()).unwrap();
    assert_eq!(j["conversations"][0]["overs"], 4);
    assert_eq!(b.timeline(t, 1.0).len(), 1);
}

#[test]
fn book_mute_favourite_and_auto_listen() {
    let mut b = ConversationBook::new(BookOptions::default());
    for i in 0..8 {
        let t = f64::from(i) * 0.5;
        b.update(
            t,
            &[det(1, t, 7.1e6, true, 120.0), det(2, t, 7.2e6, true, 150.0)],
        );
    }
    assert_eq!(b.list(&Filter::default(), SortBy::Frequency).len(), 2);
    let ids: Vec<u32> = b
        .list(&Filter::default(), SortBy::Frequency)
        .iter()
        .map(|c| c.id)
        .collect();
    b.set_favorite(ids[1], true);
    assert!(b.is_favorite_hz(7.2e6));
    assert_eq!(b.best_active(&[]), Some(ids[1]));
    let mut al = AutoListen::default();
    al.enabled = true;
    assert_eq!(al.update(&b, 4.0), Some(ids[1]));
    al.skip(ids[1]);
    assert_eq!(al.update(&b, 4.1), Some(ids[0]));
    assert!(al.gain(4.1) < 0.5 && al.gain(5.0) > 0.99);
    b.set_muted(ids[0], true);
    assert_eq!(b.list(&Filter::default(), SortBy::Frequency).len(), 1);
    assert_eq!(
        b.list(
            &Filter {
                show_muted: true,
                ..Filter::default()
            },
            SortBy::Frequency
        )
        .len(),
        2
    );
    // bad input does not panic
    b.update(f64::NAN, &[det(9, f64::NAN, f64::NAN, true, f32::NAN)]);
}

#[test]
fn sweep_plan_and_wav() {
    let mut p = SweepPlanner::new(default_sweep_ranges(), 200e3, 6.0, 40.0);
    assert!(p.steps() > 15);
    assert!(p.update(0.0, 0));
    assert!(!p.update(3.0, 0));
    assert!(p.update(6.0, 0));
    assert_eq!(p.index(), 1);
    assert!(!p.update(20.0, 1));
    let w = wav_bytes(&[0.0, 1.0], 8000);
    assert_eq!(w.len(), 48);
    assert_eq!(&w[..4], b"RIFF");
}

#[test]
fn voice_analyser_tells_voice_from_tone() {
    let rate = 8000.0;
    let st = Station {
        gain: 1.0,
        talk_sec: 100.0,
        silence_sec: 0.0,
        ..Station::default()
    };
    let x = make(rate, 6.0, &[st], 0.001, 3);
    let mut va = VoiceAnalyzer::new();
    for w in x.chunks(4000) {
        va.process(w, rate, -40.0, None);
    }
    let fv = va.features();
    assert!(fv.score > 0.4, "{fv:?}");
    assert!(fv.pitch_hz > 80.0 && fv.pitch_hz < 170.0, "{fv:?}");
    let tone = make(
        rate,
        6.0,
        &[Station {
            kind: StationKind::Tone,
            offset_hz: 1000.0,
            ..Station::default()
        }],
        0.001,
        3,
    );
    let mut va = VoiceAnalyzer::new();
    for w in tone.chunks(4000) {
        va.process(w, rate, -40.0, None);
    }
    assert!(va.features().score < 0.2, "{:?}", va.features());
    // nothing at all
    assert!(!va.process(&[], rate, -40.0, None).active);
}

/// The scanner on a 48 kHz capture: one USB voice station and an RTTY
/// decoy. The voice is found on the right side and frequency; the decoy is
/// not.
#[test]
fn scanner_finds_voice_not_rtty() {
    let rate = 48000.0;
    let st = [
        Station {
            offset_hz: 8000.0,
            gain: 0.5,
            talk_sec: 100.0,
            silence_sec: 0.0,
            seed: 5,
            ..Station::default()
        },
        Station {
            kind: StationKind::Rtty,
            offset_hz: -9000.0,
            gain: 0.5,
            talk_sec: 100.0,
            silence_sec: 0.0,
            seed: 6,
            ..Station::default()
        },
    ];
    let x = make(rate, 12.0, &st, 0.05, 9);
    let mut sc = Scanner::new(ScannerOptions::default());
    let mut dets = Vec::new();
    for (i, blk) in x.chunks(4800).enumerate() {
        dets.extend(sc.feed(blk, rate, 14.2e6, (i + 1) as f64 * 0.1));
    }
    assert!(
        !dets.is_empty(),
        "no detection; bands {:?}",
        sc.last_bands()
    );
    for d in &dets {
        assert_eq!(d.side, Side::Usb);
        assert!((d.dial_hz - 14.208e6).abs() < 250.0, "{}", d.dial_hz);
    }
    let mut b = ConversationBook::new(BookOptions::default());
    for d in &dets {
        b.update(d.time, std::slice::from_ref(d));
    }
    assert_eq!(b.list(&Filter::default(), SortBy::Activity).len(), 1);
    // bad input does not panic
    assert!(
        sc.feed(&[Cf::new(f32::NAN, 0.0); 100], f64::NAN, 0.0, 0.0)
            .is_empty()
    );
}
