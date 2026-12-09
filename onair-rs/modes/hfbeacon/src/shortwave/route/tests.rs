// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn table() {
    for (i, r) in TABLE.iter().enumerate() {
        assert_eq!(r.id as usize, i);
        assert!(!r.key.is_empty() && !r.name.is_empty() && !r.blurb.is_empty());
        assert_eq!(from_key(r.key), Some(r.id));
        for s in &TABLE[i + 1..] {
            assert_ne!(r.key, s.key);
        }
    }
    assert_eq!(from_key("nope"), None);
    assert!(info(Dec::FreeDv).needs.is_some() && info(Dec::Rtty).needs.is_none());
}

#[test]
fn router() {
    let mut r = Router::default();
    r.set_channel(-20000.0 + 51360.0);
    assert!(r.count() == 0 && r.plans().is_empty());
    let rev0 = r.revision();
    assert!(r.start(Dec::Rtty) && !r.start(Dec::Rtty));
    assert_ne!(r.revision(), rev0);
    let p = r.plan(Dec::Rtty);
    assert!(p.active && !p.mirror && p.pitch_hz == 1500.0 && p.dial_offset_hz == 31360.0 - 1500.0);
    assert!(r.start(Dec::Cw));
    assert_eq!(r.plan(Dec::Cw).dial_offset_hz, 31360.0);
    assert_eq!(r.running(), vec![Dec::Rtty, Dec::Cw]);
    let (rev1, mv1) = (r.revision(), r.moves());
    r.set_channel(-20000.0 + 51360.0 + 1000.0);
    assert!(r.revision() == rev1 && r.moves() != mv1);
    assert_eq!(r.plan(Dec::Rtty).dial_offset_hz, 32360.0 - 1500.0);
    assert_eq!(r.plan(Dec::Cw).dial_offset_hz, 32360.0);
    let mv2 = r.moves();
    r.set_channel(32360.0);
    assert_eq!(r.moves(), mv2);
    r.set_channel(-480_000.0);
    assert_eq!(r.plan(Dec::Rtty).dial_offset_hz, -481_500.0);
    assert!(r.stop(Dec::Rtty) && !r.stop(Dec::Rtty));
    assert!(!r.active(Dec::Rtty) && r.active(Dec::Cw) && !r.plan(Dec::Rtty).active);
    assert!(r.toggle(Dec::Rtty) && !r.toggle(Dec::Rtty));
    r.start(Dec::Rtty);
    r.stop_all();
    assert_eq!(r.count(), 0);
    let rev2 = r.revision();
    r.stop_all();
    assert_eq!(r.revision(), rev2);
    // a lower sideband decoder: mirrored capture and dial
    r.set_channel(40000.0);
    r.set_opts(
        Dec::Psk,
        Opts {
            sideband: -1,
            pitch_hz: -1.0,
        },
    );
    r.start(Dec::Psk);
    let p = r.plan(Dec::Psk);
    assert!(p.mirror && p.dial_offset_hz == -41_500.0);
    assert!(r.effective_sideband(Dec::Psk) == -1 && r.effective_sideband(Dec::Rtty) == 1);
    r.set_opts(
        Dec::Psk,
        Opts {
            sideband: 0,
            pitch_hz: 1000.0,
        },
    );
    let p = r.plan(Dec::Psk);
    assert!(!p.mirror && p.dial_offset_hz == 39_000.0);
    r.set_opts(
        Dec::Psk,
        Opts {
            sideband: -1,
            pitch_hz: -1.0,
        },
    );
    for ch in [-300000.0, -1234.5, 0.0, 777.0, 250000.0] {
        r.set_channel(ch);
        let p = r.plan(Dec::Psk);
        assert!((p.dial_offset_hz + p.pitch_hz + ch).abs() < 1e-9);
        let u = r.plan(Dec::Rtty);
        assert!((u.dial_offset_hz + u.pitch_hz - ch).abs() < 1e-9);
    }
    // the listening follows the newest decoder
    let mut a = Router::default();
    assert!(a.audio_shift_hz(true, false) == 0.0 && a.wanted_sideband() == 0);
    a.start(Dec::Rtty);
    assert!(a.audio_shift_hz(true, false) == -1500.0 && a.audio_shift_hz(false, true) == 1500.0);
    assert_eq!(a.audio_shift_hz(false, false), 0.0);
    a.start(Dec::Cw);
    assert_eq!(a.audio_shift_hz(true, false), 0.0);
    a.stop(Dec::Cw);
    assert!(a.audio_shift_hz(true, false) == -1500.0 && a.wanted_sideband() == 1);
    // the identifier hook
    assert_eq!(for_signal_id("hfdig", "rtty"), Some(Dec::Rtty));
    assert_eq!(for_signal_id("psk", ""), Some(Dec::Psk));
    assert_eq!(for_signal_id("hfdig", "ft8"), Some(Dec::Ft8));
    assert_eq!(for_signal_id("milhf", ""), Some(Dec::HfId));
    assert_eq!(for_signal_id("dmr", ""), None);
    assert_eq!(for_signal_id("", ""), None);
    a.set_detected(Some(Dec::Psk), 0.8);
    assert!(
        a.detected() == Some(Dec::Psk) && a.detected_confidence() > 0.79 && !a.active(Dec::Psk)
    );
    // every decoder can run at once with a finite plan
    let mut all_r = Router::default();
    all_r.set_channel(12345.6);
    for d in all() {
        assert!(all_r.start(d));
    }
    assert_eq!(all_r.count(), DEC_COUNT);
    assert!(
        all_r
            .plans()
            .iter()
            .all(|p| p.dial_offset_hz.is_finite() && p.active)
    );
}

#[test]
fn delta() {
    assert_eq!(text_delta("", "HELLO"), "HELLO");
    assert_eq!(text_delta("HELLO", "HELLO WORLD"), " WORLD");
    assert_eq!(text_delta("HELLO WORLD", "HELLO WORLD"), "");
    assert_eq!(
        text_delta("0123456789ABCDEFGHIJ", "56789ABCDEFGHIJKLM"),
        "KLM"
    );
    assert_eq!(text_delta("abc", "xyz123"), "xyz123");
    assert_eq!(text_delta("ééééééééé", "éé€"), "éé€");
}
