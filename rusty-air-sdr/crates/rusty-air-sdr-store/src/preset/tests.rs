// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn validation() {
    assert!(validate("freqMhz", &PValue::Num(100.0)).is_ok());
    assert!(validate("freqMhz", &PValue::Num(0.0)).is_err());
    assert!(validate("freqMhz", &PValue::Flag(true)).is_err());
    assert!(validate("freqMhz", &PValue::Num(f64::NAN)).is_err());
    assert!(validate("opt.width", &PValue::Text("x".into())).is_ok());
    assert!(validate("opt.apiKey", &PValue::Text("x".into())).is_err());
    assert!(validate("nonsense", &PValue::Num(1.0)).is_err());
    for p in builtin_presets() {
        for (k, v) in &p.values {
            assert!(validate(k, v).is_ok(), "{} {k}", p.id);
        }
    }
}

#[test]
fn file_round_trip_keeps_unknown_and_hides_location() {
    let text = r#"{"format":"rusty-air-sdr-preset","version":3,"name":"Mine","mode":"fm",
            "future":{"a":1},"apiToken":"s3cret",
            "values":{"freqMhz":99.5,"gainDb":500,"autoGain":true,"loc.lat":54.6,
                      "newSetting":"x","password":"p","opt.deemph":75,"antenna":5}}"#;
    let (p, notes) = import_text(text).unwrap();
    assert_eq!(p.version, 3);
    assert_eq!(p.values.len(), 4, "{:?}", p.values);
    assert!(notes.contains("gainDb") && notes.contains("password") && notes.contains("antenna"));
    assert!(p.extra.contains_key("future") && !p.extra.contains_key("apiToken"));
    assert!(p.extra_values.contains_key("newSetting"));
    let out = export_text(&p, false);
    assert!(out.contains("newSetting") && out.contains("future"));
    assert!(!out.contains("loc.lat") && !out.contains("s3cret"));
    assert!(export_text(&p, true).contains("loc.lat"));
    let (back, _) = import_text(&export_text(&p, true)).unwrap();
    assert_eq!(back, p);
    assert!(import_text("{\"format\":\"x\"}").is_err());
    assert!(import_text("{\"format\":\"rusty-air-sdr-preset\",\"name\":\"\",\"mode\":\"fm\"}").is_err());
    assert!(import_text("[").is_err());
    assert_eq!(suggested_file_name(&p), "Mine.onairpreset");
}

#[test]
fn apply_against_radio() {
    let p = builtin_presets()
        .iter()
        .find(|p| p.id == "builtin:adsb-1090")
        .unwrap();
    let caps = RadioCaps {
        max_mhz: 1000.0,
        ..Default::default()
    };
    let r = apply_preset(p, &caps);
    assert!(!r.apply.contains_key("freqMhz"));
    assert_eq!(r.skipped, 1);
    assert!(r.apply.contains_key("gainDb"));
    let mut q = p.clone();
    q.values
        .insert("antenna".into(), PValue::Text("RX2".into()));
    q.values.insert("gainDb".into(), PValue::Num(999.0));
    let r = apply_preset(&q, &RadioCaps::default());
    assert_eq!((r.rejected, r.skipped), (1, 1));
}

#[test]
fn store_model_and_file() {
    let mut s = Store::default();
    let p = Preset {
        name: "FM broadcast".into(),
        mode: "fm".into(),
        values: [("freqMhz".to_string(), PValue::Num(99.0))].into(),
        ..Default::default()
    };
    let id = s.add(p.clone());
    assert_eq!(id, "user:1");
    assert_eq!(s.user[0].name, "FM broadcast 2"); // the built-in has the name
    let id2 = s.add(p);
    assert_eq!(s.find(&id2).unwrap().name, "FM broadcast 3");
    assert!(!s.rename(&id2, "FM broadcast 2"));
    assert!(s.rename(&id2, "Local"));
    assert!(s.set_favourite(&id2, true));
    assert_eq!(s.for_mode("fm")[0].id, id2);
    assert!(s.set_default("fm", "builtin:fm-broadcast"));
    assert!(!s.set_default("adsb", "builtin:fm-broadcast"));
    s.touch(&id);
    s.touch(&id2);
    assert_eq!(s.recent, [id2.clone(), id.clone()]);
    let d = crate::util::TempDir::new("preset");
    let path = d.path().join("presets.json");
    s.save(&path).unwrap();
    let (t, notes) = Store::load(&path).unwrap();
    assert!(notes.is_empty());
    assert_eq!(t.user, s.user);
    assert_eq!(t.recent, s.recent);
    assert_eq!(t.default_for, s.default_for);
    assert!(s.remove(&id2));
    assert!(!s.remove("builtin:fm-broadcast"));
    assert!(s.favourite.is_empty() && s.recent == [id]);
    assert!(
        Store::load(&d.path().join("none.json"))
            .unwrap()
            .0
            .user
            .is_empty()
    );
}

#[test]
fn files_saved_before_the_rename_still_read() {
    let one = r#"{"format":"onair-preset","version":3,"name":"Old","mode":"fm","values":{"freqMhz":99.5}}"#;
    assert_eq!(import_text(one).unwrap().0.name, "Old");
    let mut j = Store::default().to_json();
    j["format"] = "onair-presets".into();
    assert!(Store::from_json(&j).is_ok());
}
