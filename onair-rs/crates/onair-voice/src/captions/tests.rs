// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::transcript::TranscriptEntry;

#[test]
fn sentences() {
    assert_eq!(
        split_sentences("Hello there. It is 3.5 degrees! Really?! Yes", 84),
        ["Hello there.", "It is 3.5 degrees!", "Really?!", "Yes"]
    );
    assert_eq!(split_sentences("  ", 84), Vec::<String>::new());
    assert_eq!(
        split_sentences("今日は。元気ですか？", 84),
        ["今日は。", "元気ですか？"]
    );
    let long = "one two three four five, six seven eight nine ten eleven twelve";
    let v = split_sentences(long, 30);
    assert_eq!(v[0], "one two three four five,");
    assert!(v.iter().all(|s| s.len() <= 30), "{v:?}");
    assert_eq!(v.join(" "), long);
    // a long run with no space is cut on a character boundary
    let v = split_sentences(&"ž".repeat(30), 20);
    assert!(v.len() >= 3 && v.iter().all(|s| s.len() <= 20));
}

#[test]
fn source_style_and_standards() {
    assert!(CaptionSource::Auto.show_generated(false));
    assert!(!CaptionSource::Auto.show_generated(true));
    assert!(CaptionSource::Both.show_generated(true));
    assert!(!CaptionSource::Broadcast.show_generated(false));
    assert!(!CaptionSource::Generated.show_broadcast());
    assert!(CaptionSource::Auto.show_broadcast());
    let s = CaptionStyle {
        size_pct: 10,
        bg_alpha: 300,
        top: true,
        lines: 9,
    }
    .clamped();
    assert_eq!((s.size_pct, s.bg_alpha, s.lines, s.top), (60, 100, 4, true));
    assert_eq!(CAPTION_STANDARDS.len(), 23);
    assert_eq!(
        caption_standard_of("lsb").unwrap().name,
        "Amateur voice (SSB, FM)"
    );
    assert!(caption_standard_of("dvb").unwrap().tv);
    assert!(caption_standard_of("airband").is_none());
    assert!(caption_standard_of("marine_vhf").is_none());
    let mut keys: Vec<&str> = CAPTION_STANDARDS.iter().map(|s| s.key).collect();
    keys.sort_unstable();
    keys.dedup();
    assert_eq!(keys.len(), 23, "the keys are unique");
    assert_eq!(cue_timestamp(3723.4567, false), "01:02:03,457");
    assert_eq!(cue_timestamp(-1.0, true), "00:00:00.000");
}

fn entry(start_ms: i64, dur: f64, text: &str, tr: &str) -> TranscriptEntry {
    TranscriptEntry {
        start_ms,
        wall: start_ms / 1000,
        dur_sec: dur,
        text: text.into(),
        translation: tr.into(),
        lang: "de".into(),
        ..Default::default()
    }
}

#[test]
fn track_cues_and_exports() {
    let t = CaptionTrack::new();
    // 10 s of audio played; the last sample at the wall time 110 s
    t.on_audio(480_000, 48_000, 110_000);
    assert_eq!(t.clock(), 10.0);
    assert_eq!(t.clock_at(105_000), 5.0);
    // speech that started at the wall time 104 s is at the clock 4 s
    assert_eq!(
        t.add(&entry(
            104_000,
            4.0,
            "Guten Tag. Wie geht es?",
            "Good day. How are you?"
        )),
        2
    );
    assert_eq!(t.add(&entry(0, 1.0, "", "")), 0);
    let c = t.cues();
    assert_eq!(c.len(), 2);
    assert_eq!(c[0].start, 4.0);
    assert!((c[1].start - c[0].end).abs() < 1e-9, "no overlap");
    assert!((c[1].end - 8.0).abs() < 1e-9);
    assert_eq!(c[1].translation, "How are you?");
    assert_eq!(t.visible(4).len(), 2);
    assert_eq!(t.visible(1)[0].text, "Wie geht es?");
    let srt = t.srt(0.0, 0.0, CaptionText::AsSpoken);
    assert!(srt.starts_with("1\n00:00:04,000 --> "));
    assert!(srt.contains("\nGuten Tag.\n\n2\n"));
    let vtt = t.vtt(4.0, 0.0, CaptionText::Both);
    assert!(vtt.starts_with("WEBVTT\n\n00:00:00.000 --> "));
    assert!(vtt.contains("Wie geht es?\nHow are you?\n"));
    assert!(
        t.srt(0.0, 0.0, CaptionText::Translation)
            .contains("\nGood day.\n")
    );
    // a recording that starts now does not have the earlier cues
    t.mark_origin();
    assert_eq!(t.srt(t.origin(), 0.0, CaptionText::AsSpoken), "");
    // 9 s later the cues left the screen
    t.on_audio(9 * 48_000, 48_000, 119_000);
    assert!(t.visible(4).is_empty());
    t.reset();
    assert!(t.is_empty());
    assert_eq!(t.clock(), 0.0);
}

#[test]
fn translation_with_another_sentence_count() {
    let t = CaptionTrack::new();
    t.on_audio(16_000, 16_000, 1000);
    t.add(&entry(0, 2.0, "Eins. Zwei.", "One. Two. Three. Four."));
    let c = t.cues();
    assert_eq!(c[0].translation, "One. Two.");
    assert_eq!(c[1].translation, "Three. Four.");
}
