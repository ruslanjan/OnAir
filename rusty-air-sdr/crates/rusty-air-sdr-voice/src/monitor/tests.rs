// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};

fn clocked(dir: &Path) -> (Monitor, Arc<AtomicU64>) {
    let m = Monitor::new("dmr", dir);
    let t = Arc::new(AtomicU64::new(0));
    let t2 = t.clone();
    let t3 = t.clone();
    m.set_clock(
        Box::new(move || t2.load(Ordering::Relaxed) as f64 / 1000.0),
        Some(Box::new(move || {
            1_792_232_100 + (t3.load(Ordering::Relaxed) / 1000) as i64
        })),
    );
    (m, t)
}

fn call(src: u32, dst: u32, slot: i32) -> CallInfo {
    CallInfo {
        src,
        dst,
        slot,
        ..Default::default()
    }
}

#[test]
fn id_lists() {
    let l = IdList::parse("TG 91, 100-199;LY*  3120123\nTG2350");
    assert!(l.match_id(91) && l.match_id(150) && l.match_id(2350) && l.match_id(3120123));
    assert!(!l.match_id(0) && !l.match_id(200));
    assert!(l.match_text("ly1abc") && !l.match_text("SP1ABC"));
    assert!(l.matches(&call(5, 91, 1)));
    assert!(IdList::parse("*").match_target(&call(0, 1, 0)));
    assert!(IdList::parse("").is_empty());
    assert!(IdList::parse("99999999999").match_id(u32::MAX));
}

#[test]
fn one_call_at_a_time_and_priority() {
    let d = std::env::temp_dir();
    let (m, t) = clocked(&d);
    let s = MonitorSettings {
        priority: "TG 9".into(),
        ..Default::default()
    };
    m.set_settings(s);
    assert_eq!(m.offer(&call(1, 91, 1)), Verdict::Play);
    t.store(100, Ordering::Relaxed);
    assert_eq!(m.offer(&call(2, 92, 2)), Verdict::Busy);
    assert_eq!(m.offer(&call(1, 91, 1)), Verdict::Play);
    assert_eq!(m.offer(&call(3, 9, 2)), Verdict::Play); // priority takes over
    assert_eq!(m.offer(&call(1, 91, 1)), Verdict::LowerPriority);
    assert_eq!(m.calls().len(), 3);
    assert_eq!(m.now_talking().unwrap().info.dst, 9);
    // after the hang the calls end and go to the history
    t.store(5000, Ordering::Relaxed);
    m.housekeep();
    assert!(m.calls().is_empty());
    assert_eq!(m.history("", 10).len(), 3);
    assert_eq!(m.history("tg 92", 10).len(), 1);
    assert_eq!(m.offer(&call(2, 92, 2)), Verdict::Play);
}

#[test]
fn rules() {
    let d = std::env::temp_dir();
    let (m, _t) = clocked(&d);
    let s = MonitorSettings {
        mute: "92".into(),
        allow_only: true,
        allow: "91, 92, 93".into(),
        squelch_pct: 5.0,
        ..Default::default()
    };
    m.set_settings(s);
    assert_eq!(m.offer(&call(1, 92, 1)), Verdict::Muted);
    assert_eq!(m.offer(&call(1, 94, 2)), Verdict::Filtered);
    assert_eq!(
        m.offer(&CallInfo {
            error_rate: 0.1,
            ..call(1, 93, 3)
        }),
        Verdict::Squelched
    );
    assert_eq!(
        m.offer(&CallInfo {
            encrypted: true,
            ..call(1, 91, 4)
        }),
        Verdict::Encrypted
    );
    assert_eq!(
        m.offer(&CallInfo {
            codec_missing: true,
            ..call(1, 91, 5)
        }),
        Verdict::NoCodec
    );
    m.hold_target("93");
    assert_eq!(m.offer(&call(1, 91, 6)), Verdict::NotHeld);
    assert_eq!(m.offer(&call(1, 93, 7)), Verdict::Play);
    m.release_hold();
    m.mute_token("91");
    m.mute_token("91");
    assert_eq!(m.settings().mute, "92, 91");
    assert!(m.since(Verdict::Muted).is_some());
}

#[test]
fn hold_lets_go_by_itself() {
    let d = std::env::temp_dir();
    let (m, t) = clocked(&d);
    m.set_settings(MonitorSettings {
        hold: "91".into(),
        hold_sec: 10.0,
        ..Default::default()
    });
    assert_eq!(m.offer(&call(1, 92, 1)), Verdict::NotHeld);
    t.store(11_000, Ordering::Relaxed);
    m.housekeep();
    assert_eq!(m.settings().hold, "");
    assert_eq!(m.offer(&call(1, 92, 1)), Verdict::Play);
}

#[test]
fn target_found_later_and_new_talker() {
    let d = std::env::temp_dir();
    let (m, _t) = clocked(&d);
    assert_eq!(m.offer(&call(0, 0, 1)), Verdict::Play);
    assert_eq!(m.offer(&call(7, 91, 1)), Verdict::Play);
    assert_eq!(m.calls().len(), 1);
    assert_eq!(m.calls()[0].info.src, 7);
    m.offer(&call(8, 91, 1)); // another talker: a new call
    assert_eq!(m.calls().len(), 1);
    assert_eq!(m.history("", 10).len(), 2);
    m.end_call(&call(0, 0, 1));
    assert!(m.calls().is_empty());
}

#[test]
fn records_played_calls_with_details() {
    let d = std::env::temp_dir().join(format!("rusty-air-sdr-vm-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    let (m, t) = clocked(&d);
    m.set_settings(MonitorSettings {
        record: true,
        labels: "91=Worldwide\nRID 7=LY1ABC Jonas".into(),
        ..Default::default()
    });
    let c = call(7, 91, 1);
    assert_eq!(m.offer(&c), Verdict::Play);
    m.audio(&c, &vec![0.25; 8000], 1, 8000);
    t.store(1000, Ordering::Relaxed);
    m.offer(&c);
    m.audio(&c, &vec![0.25; 16000], 2, 8000);
    m.end_call(&c);
    let h = &m.history("worldwide", 1)[0];
    assert_eq!(h.label, "Worldwide");
    assert_eq!(h.src_label, "LY1ABC Jonas");
    let a = rusty_air_sdr_audio::read_wav(&h.file).unwrap();
    assert_eq!((a.rate, a.channels, a.frames()), (8000, 1, 16000));
    assert!(h.file.to_string_lossy().contains("2026-10-17"));
    let js: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(h.file.with_extension("json")).unwrap())
            .unwrap();
    assert_eq!(js["target"], "TG 91");
    assert_eq!(js["audio_seconds"], 2.0);
    let heard = m.heard(10);
    assert_eq!(heard[0].key, "id:7");
    assert_eq!(heard[0].name, "LY1ABC Jonas");
    // encrypted: never recorded
    m.audio(
        &CallInfo {
            encrypted: true,
            ..c
        },
        &[0.5; 100],
        1,
        8000,
    );
    std::fs::remove_dir_all(d).ok();
}

#[test]
fn label_import_and_merge() {
    let csv = "\u{feff}RADIO_ID,CALLSIGN,FIRST_NAME,LAST_NAME,CITY\n3120123,LY1ABC,Jonas,\"Pav=ard\",Vilnius\nbad,x\n";
    let (t, n) = import_labels(csv, ListKind::Auto);
    assert_eq!(n, 1);
    assert_eq!(t, "RID 3120123=LY1ABC Jonas Pav ard\n");
    let (t, n) = import_labels("TG91;Worldwide\n2350;\"UK, Wide\"\n", ListKind::Auto);
    assert_eq!((t.as_str(), n), ("91=Worldwide\n2350=UK, Wide\n", 2));
    assert_eq!(import_labels("", ListKind::Auto).1, 0);
    let m = merge_labels("91=Old\n92=Keep\n", "91=New\n93=Add\n");
    assert_eq!(m, "92=Keep\n91=New\n93=Add\n");
}

#[test]
fn settings_round_trip() {
    let m = Monitor::new("p25", &std::env::temp_dir());
    m.set_settings(MonitorSettings {
        volume: 9.0,
        mute: "1".into(),
        ..Default::default()
    });
    let s = m.save_settings();
    let m2 = Monitor::new("p25", &std::env::temp_dir());
    m2.load_settings(&s);
    assert_eq!(m2.settings().volume, 1.0);
    assert_eq!(m2.settings().mute, "1");
    m2.load_settings("{bad");
    assert_eq!(m2.settings(), MonitorSettings::default());
}
