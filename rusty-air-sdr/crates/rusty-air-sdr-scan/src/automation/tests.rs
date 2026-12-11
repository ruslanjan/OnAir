// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[derive(Default)]
struct Rec(Vec<(String, BTreeMap<String, String>)>);
impl ActionSink for Rec {
    fn perform(
        &mut self,
        k: &str,
        p: &BTreeMap<String, String>,
        _w: Option<&WebRequest>,
    ) -> Result<String, String> {
        self.0.push((k.into(), p.clone()));
        Ok("ok".into())
    }
}

fn plane(hex: &str, sq: &str, lat: f64) -> Event {
    Event::new("adsb.decode")
        .at(1000.0, "adsb", 1090e6)
        .str("hex", hex)
        .str("squawk", sq)
        .num("lat", lat)
        .num("lon", 25.0)
}

fn rule() -> Rule {
    Rule {
        id: "sq".into(),
        name: "Emergency".into(),
        trigger: "adsb.*".into(),
        conds: vec![Cond {
            field: "squawk".into(),
            op: "in".into(),
            value: "7500,7600,7700".into(),
        }],
        cooldown_s: 60.0,
        cooldown_key: "hex".into(),
        actions: vec![ActionSpec::new(
            "notify",
            &[("title", "{{hex}} squawks {{squawk}}")],
        )],
        ..Rule::default()
    }
}

#[test]
fn fires_with_cooldown_per_key() {
    let mut e = RuleEngine::default();
    e.set_rules(vec![rule()]);
    let mut s = Rec::default();
    assert_eq!(e.process(&plane("a1", "7700", 54.0), 0.0, &mut s).len(), 1);
    assert_eq!(s.0[0].1["title"], "a1 squawks 7700");
    assert!(
        e.process(&plane("a1", "7700", 54.0), 10.0, &mut s)
            .is_empty()
    );
    assert_eq!(e.process(&plane("b2", "7700", 54.0), 10.0, &mut s).len(), 1);
    assert!(
        e.process(&plane("c3", "1200", 54.0), 10.0, &mut s)
            .is_empty()
    );
    assert_eq!(e.process(&plane("a1", "7700", 54.0), 61.0, &mut s).len(), 1);
    let (st, _) = e.stats("sq");
    assert_eq!((st.matched, st.fired, st.suppressed), (4, 3, 1));
    assert_eq!(e.firings().len(), 3);
}

#[test]
fn geofence_enter_only_and_window() {
    let mut r = rule();
    r.conds.clear();
    r.cooldown_s = 0.0;
    r.geo = Geo::Circle;
    r.geo_home = true;
    r.geo_radius_km = 50.0;
    r.geo_enter_only = true;
    let mut e = RuleEngine {
        station: Some((54.0, 25.0)),
        ..RuleEngine::default()
    };
    e.set_rules(vec![r.clone()]);
    let mut s = Rec::default();
    assert!(
        e.process(&plane("a", "1", 56.0), 0.0, &mut s).is_empty(),
        "outside"
    );
    assert_eq!(
        e.process(&plane("a", "1", 54.1), 1.0, &mut s).len(),
        1,
        "comes in"
    );
    assert!(
        e.process(&plane("a", "1", 54.2), 2.0, &mut s).is_empty(),
        "stays in"
    );
    // the distance from the station is a field
    let mut r2 = rule();
    r2.id = "d".into();
    r2.conds.clear();
    r2.when = "distance_km < 20".into();
    r2.window_from_hour = 22;
    r2.window_to_hour = 6;
    e.set_rules(vec![r2]);
    assert!(
        e.process(&plane("a", "1", 54.1), 12.0 * 3600.0, &mut s)
            .is_empty(),
        "noon"
    );
    assert_eq!(
        e.process(&plane("a", "1", 54.1), 23.0 * 3600.0, &mut s)
            .len(),
        1
    );
}

#[test]
fn limits_per_hour_and_minute() {
    let mut r = rule();
    r.conds.clear();
    r.cooldown_s = 0.0;
    r.max_per_hour = 3;
    let mut e = RuleEngine::default();
    e.set_rules(vec![r]);
    let mut s = Rec::default();
    let n: usize = (0..10)
        .map(|i| e.process(&plane("a", "1", 0.0), f64::from(i), &mut s).len())
        .sum();
    assert_eq!(n, 3);
    assert_eq!(e.process(&plane("a", "1", 0.0), 3700.0, &mut s).len(), 1);
}

#[test]
fn condition_text_and_validation() {
    let r = Rule {
        conds: vec![
            Cond {
                field: "alt".into(),
                op: ">".into(),
                value: "10km".into(),
            },
            Cond {
                field: "name".into(),
                op: "contains".into(),
                value: "o'k".into(),
            },
            Cond {
                field: "x".into(),
                op: "has".into(),
                value: String::new(),
            },
        ],
        cond_any: true,
        when: "a == 1".into(),
        ..Rule::default()
    };
    assert_eq!(
        condition_expr(&r),
        "(alt > 10km or name contains 'o\\'k' or has('x')) and (a == 1)"
    );
    let mut ok = rule();
    assert_eq!(validate_rule(&ok), None);
    ok.actions.push(ActionSpec::new("run", &[("program", "x")]));
    assert!(validate_rule(&ok).is_some());
    let mut bad = rule();
    bad.when = "(".into();
    assert!(validate_rule(&bad).unwrap().starts_with("condition"));
    bad = rule();
    bad.window_from_hour = 3;
    assert!(validate_rule(&bad).is_some());
    bad = rule();
    bad.actions = vec![ActionSpec::new("webhook", &[("url", "ftp://x")])];
    assert!(validate_rule(&bad).is_some());
    assert_eq!(make_id("Squawk 7700!"), "squawk-7700");
    assert_eq!(make_id("!!!"), "rule");
    assert_eq!(hash_text(""), "cbf29ce484222325");
}

#[test]
fn templates_and_webhooks() {
    let e = plane("a\"1", "7700", 54.0);
    assert_eq!(
        render_template("{{hex}}/{{ mode }}/{{freq_mhz}}/{{nope}}", &e, "R", false),
        "a\"1/adsb/1090.0000/"
    );
    assert_eq!(render_template("{{hex}}", &e, "R", true), "a\\\"1");
    assert_eq!(
        render_template("{{time_iso}}", &e, "R", false),
        "1970-01-01T00:16:40Z"
    );
    let w = build_webhook(
        &ActionSpec::new("webhook", &[("url", "https://example.org/h")]),
        &e,
        "R",
    )
    .unwrap();
    let j: serde_json::Value = serde_json::from_str(&w.body).unwrap();
    assert_eq!(j["fields"]["hex"], "a\"1");
    let w = build_webhook(
        &ActionSpec::new("webhook", &[("preset", "ntfy"), ("topic", "t1")]),
        &e,
        "R",
    )
    .unwrap();
    assert_eq!(w.url, "https://ntfy.sh/t1");
    assert!(
        build_webhook(
            &ActionSpec::new("webhook", &[("preset", "ntfy"), ("topic", "a/b")]),
            &e,
            "R"
        )
        .is_err()
    );
    let w = build_webhook(
        &ActionSpec::new(
            "webhook",
            &[
                ("preset", "slack"),
                ("url", "https://h.example/x"),
                ("text", "{{hex}}"),
            ],
        ),
        &e,
        "R",
    )
    .unwrap();
    assert!(serde_json::from_str::<serde_json::Value>(&w.body).is_ok());
}

#[test]
fn log_action_writes_csv() {
    let dir = std::env::temp_dir().join(format!("rusty-air-sdr-rules-{}", std::process::id()));
    let mut e = RuleEngine::default();
    e.settings.log_dir = dir.to_string_lossy().into();
    let mut r = rule();
    r.actions = vec![ActionSpec::new(
        "log",
        &[("file", "../planes"), ("text", "=cmd")],
    )];
    e.set_rules(vec![r]);
    let f = e.process(&plane("a", "7700", 1.0), 0.0, &mut Rec::default());
    assert!(f[0].ok, "{:?}", f[0]);
    let text = std::fs::read_to_string(dir.join("_planes.csv")).unwrap();
    assert!(text.contains(",'=cmd\n"), "{text}");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn runner_thread() {
    let r = AutoRunner::spawn();
    r.send(AutoCmd::Rules(vec![rule()]));
    std::thread::sleep(std::time::Duration::from_millis(50));
    r.submit(plane("a", "7700", 1.0));
    let mut got = Vec::new();
    for _ in 0..100 {
        got.extend(r.take_requests());
        if !got.is_empty() {
            break;
        }
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
    assert_eq!(got[0].kind, "notify");
    assert_eq!(r.firings().0.len(), 1);
}
