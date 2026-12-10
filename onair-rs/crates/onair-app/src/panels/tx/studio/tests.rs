// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the TX studio: the test signals, a mode's signal through its own receiver, the IQ file and the
//! dummy load. Nothing opens a radio.

use super::*;
use onair_tx::studio::TestKind;

#[test]
fn every_test_signal_is_made_and_measured() {
    for k in TestKind::ALL {
        let mut s = StudioSaved {
            seconds: 0.2,
            ..StudioSaved::default()
        };
        s.test.kind = k;
        let (sig, p) = make(&s).unwrap_or_else(|e| panic!("{}: {e}", k.name()));
        assert!(!sig.iq.is_empty(), "{}", k.name());
        assert_eq!(sig.rate, 48_000.0);
        assert!(
            p.peak_dbfs <= 0.5 && p.peak_dbfs > -30.0,
            "{}: peak {}",
            k.name(),
            p.peak_dbfs
        );
        assert!(
            !p.spectrum.is_empty() && !p.waterfall.is_empty(),
            "{}",
            k.name()
        );
    }
}

#[test]
fn a_tone_has_a_narrow_band_and_noise_a_wide_one() {
    let mut s = StudioSaved {
        seconds: 0.5,
        ..StudioSaved::default()
    };
    let (_, tone) = make(&s).unwrap();
    s.test.kind = TestKind::Noise;
    let (_, noise) = make(&s).unwrap();
    assert!(tone.obw_hz < 500.0, "tone obw {}", tone.obw_hz);
    assert!(noise.obw_hz > 3_000.0, "noise obw {}", noise.obw_hz);
    assert!(
        (tone.centre_hz - 1000.0).abs() < 100.0,
        "tone centre {}",
        tone.centre_hz
    );
}

#[test]
fn a_mode_message_is_decoded_by_its_own_receiver() {
    let mut s = StudioSaved {
        source: Source::Mode,
        mode: "cw".into(),
        seconds: 30.0,
        ..StudioSaved::default()
    };
    let f = msg::form("cw").expect("cw has a message form");
    let mut v = f.defaults();
    v.insert("text".into(), "TEST DE N0CALL".into());
    s.msg.insert("cw".into(), v);
    let (sig, _) = make(&s).unwrap();
    let lines = decoder_check(ModeId("cw"), &sig.iq).join("\n");
    assert!(
        lines.contains("N0CALL") || lines.contains("TEST"),
        "cw decode: {lines:?}"
    );
}

#[test]
fn an_unknown_mode_is_refused() {
    let s = StudioSaved {
        source: Source::Mode,
        mode: "nope".into(),
        ..StudioSaved::default()
    };
    assert!(make(&s).is_err());
}

#[test]
fn save_writes_an_iq_file_and_play_uses_the_dummy_load() {
    let dir = std::env::temp_dir().join(format!("txstudio-test-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let mut p = StudioPanel::default();
    p.s.seconds = 0.1;
    p.s.folder = Some(dir.clone());
    p.s.format = FileFormat::RawCf32;
    let (sig, prev) = make(&p.s).unwrap();
    let n = sig.iq.len();
    p.signal = Some(sig);
    p.shown = Some(prev);
    p.save_iq();
    assert!(p.file_msg.starts_with("Saved"), "{}", p.file_msg);
    let len: u64 = std::fs::read_dir(&dir)
        .unwrap()
        .flatten()
        .filter_map(|e| e.metadata().ok())
        .map(|m| m.len())
        .max()
        .unwrap();
    assert_eq!(len, n as u64 * 8);
    p.play_dummy();
    let play = p.play.as_mut().unwrap();
    assert!(
        play.wait(Duration::from_secs(10)),
        "the dummy-load play did not end"
    );
    assert!(play.stats().seconds > 0.05, "{:?}", play.stats());
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn settings_round_trip() {
    let mut p = StudioPanel::default();
    p.s.test.kind = TestKind::Sweep;
    p.s.source = Source::Mode;
    let t = Panel::save(&p).unwrap();
    let mut q = StudioPanel::default();
    q.load(&t);
    assert_eq!(q.s.test.kind, TestKind::Sweep);
    assert_eq!(q.s.source, Source::Mode);
}
