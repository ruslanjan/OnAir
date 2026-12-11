// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn builtin_plans_are_valid() {
    let v = serde_json::from_str::<Value>(BUILTIN_TEXT).unwrap();
    let n = v["plans"].as_array().unwrap().len();
    let plans = builtin_plans();
    assert_eq!(plans.len(), n, "every built-in plan passes the validation");
    let de = plans.iter().find(|p| p.id == "de").unwrap();
    let uhf = de.bands.iter().find(|b| b.name == "UHF TV").unwrap();
    assert_eq!(uhf.channel_centre(21), Some(474e6));
    assert_eq!(uhf.channel_at(482.1e6, None).unwrap().number, Some(22));
    assert_eq!(uhf.count(), 28);
    assert!(uhf.channel_at(800e6, None).is_none());
    assert!(!de.bands_for("tv", "DVB-T2").is_empty());
    for p in plans {
        // every plan survives a JSON and a CSV round trip
        let mut a = parse_json(&to_json(p)).unwrap();
        a.id = p.id.clone();
        a.builtin = true;
        assert_eq!(&a, p, "json {}", p.id);
        let mut c = parse_csv(&to_csv(p)).unwrap();
        c.id = p.id.clone();
        c.builtin = true;
        assert_eq!(&c, p, "csv {}", p.id);
    }
}

#[test]
fn validation_messages() {
    let bad = |json: &str| parse_json(json).unwrap_err();
    assert!(bad("{}").contains("no \"bands\""));
    assert!(bad("[]").contains("JSON object"));
    assert!(bad("{\"name\":\"x\",\"bands\":[]}").contains("no bands"));
    let e = bad(r#"{"name":"x","bands":[{"name":"b","start_hz":100,"end_hz":50}]}"#);
    assert!(e.contains("band 1") && e.contains("end_hz"), "{e}");
    let e = bad(r#"{"name":"x","bands":[{"name":"b","service":"warp","start_hz":1,"end_hz":5}]}"#);
    assert!(e.contains("unknown service"), "{e}");
    let e = bad(r#"{"name":"x","bands":[{"name":"b","start_hz":1e6,"end_hz":2e6,"step_hz":1}]}"#);
    assert!(e.contains("200000"), "{e}");
    let e = bad(
        r#"{"name":"x","countries":["Germany"],"bands":[{"name":"b","start_hz":1,"end_hz":5}]}"#,
    );
    assert!(e.contains("country"), "{e}");
    let e = bad(
        r#"{"name":"x","bands":[{"name":"b","start_hz":1e6,"end_hz":2e6,"channels":[{"label":"a","centre_hz":5e6}]}]}"#,
    );
    assert!(e.contains("outside the band"), "{e}");
    let e = bad(r#"{"name":"x","bands":[{"name":"b","start_hz":"1","end_hz":5}]}"#);
    assert!(e.contains("must be a number"), "{e}");
    assert!(bad("{nonsense").contains("not valid JSON"));
}

#[test]
fn csv_units_and_channels() {
    let text = "# name: Test plan\n# countries: de; at\n# itu_region: 1\n\
                    band,service,start_mhz,end_mhz,step_khz,bw_khz,first_channel,modes,channels\n\
                    PMR,pmr,446.0,446.2,12.5,12.5,1,PMR446;NFM,\n\
                    Marine,marine,156,162.1,,25,,,\"16=156800000;70=156525000\"\n";
    let p = parse_csv(text).unwrap();
    assert_eq!(p.countries, ["DE", "AT"]);
    assert_eq!(p.bands[0].channel_centre(1), Some(446.00625e6));
    assert_eq!(p.bands[0].count(), 16);
    assert_eq!(p.bands[0].modes, ["PMR446", "NFM"]);
    let ch = p.bands[1].channel_at(156.801e6, None).unwrap();
    assert_eq!(ch.label, "16");
    assert!(parse_csv("band,x\n").unwrap_err().contains("start_hz"));
    assert!(
        parse_csv("band,start_hz,end_hz\nb,abc,5\n")
            .unwrap_err()
            .contains("not a number")
    );
    assert!(
        parse_csv("band,start_hz,end_hz\n\"b,1,2\n")
            .unwrap_err()
            .contains("not closed")
    );
}

#[test]
fn registry() {
    let d = crate::util::TempDir::new("bp");
    let mut r = Registry::with_user_dir(d.path());
    let n0 = r.plans().len();
    let text = r#"{"name":"My Plan (DE)","bands":[{"name":"b","start_hz":1e6,"end_hz":2e6}]}"#;
    let (id, replaced) = r.import_text(text).unwrap();
    assert_eq!((id.as_str(), replaced), ("user-my-plan-de", false));
    let (_, replaced) = r.import_text(text).unwrap();
    assert!(replaced);
    std::fs::write(d.path().join("user-broken.json"), "{").unwrap();
    let mut r2 = Registry::with_user_dir(d.path());
    assert_eq!(r2.plans().len(), n0 + 1);
    assert_eq!(r2.log.len(), 1);
    assert!(r2.remove("de").is_err());
    r2.remove("user-my-plan-de").unwrap();
    assert_eq!(Registry::with_user_dir(d.path()).plans().len(), n0);
    assert_eq!(r.default_for("de", ""), Some("de".into()));
    assert!(r.default_for("en", "en_GB.UTF-8").is_some());
    assert_eq!(r.default_for("en", "C"), None);
    assert_eq!(slug("My plan (DE)"), "my-plan-de");
    assert_eq!(slug("!!"), "plan");
}
