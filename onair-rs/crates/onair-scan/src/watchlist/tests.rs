// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn list(kind: Kind, v: &[&str]) -> List {
    List {
        id: kind.name().into(),
        name: kind.name().into(),
        kind,
        values: v.iter().map(|s| (*s).to_owned()).collect(),
        ..List::default()
    }
}

#[test]
fn matching() {
    let plane = Event::new("adsb.decode")
        .str("hex", "3C6444")
        .str("callsign", "DLH4AB");
    assert_eq!(
        match_list(&list(Kind::Aircraft, &["3c-6444"]), &plane),
        Some(("3c-6444".into(), "3C6444".into()))
    );
    assert!(match_list(&list(Kind::Aircraft, &["DLH*"]), &plane).is_some());
    assert!(match_list(&list(Kind::Aircraft, &["BAW*"]), &plane).is_none());
    let aprs = Event::new("aprs.decode").str("from", "LY2ABC-9");
    assert!(match_list(&list(Kind::Aprs, &["ly2abc"]), &aprs).is_some());
    assert!(match_list(&list(Kind::Aprs, &["LY2ABC-9"]), &aprs).is_some());
    assert!(match_list(&list(Kind::Aprs, &["LY2ABC-7"]), &aprs).is_none());
    let f = Event::new("fm.decode").at(0.0, "fm", 162.0251e6);
    assert!(match_list(&list(Kind::Frequency, &["162.025"]), &f).is_some());
    assert!(match_list(&list(Kind::Frequency, &["162-163"]), &f).is_some());
    assert!(match_list(&list(Kind::Frequency, &["162100 kHz"]), &f).is_none());
    let w = Event::new("pager.decode").str("text", "Fire at the harbour, unit 7");
    assert!(match_list(&list(Kind::Words, &["fire"]), &w).is_some());
    assert!(match_list(&list(Kind::Words, &["harb*"]), &w).is_some());
    assert!(match_list(&list(Kind::Words, &["harb"]), &w).is_none());
    assert!(match_list(&list(Kind::Words, &["at the"]), &w).is_some());
    assert_eq!(freq_range("144-146", 0.0), Some((144e6, 146e6)));
    assert_eq!(freq_range("x", 0.0), None);
}

#[test]
fn cooldown_rate_and_quiet() {
    let mut w = Watcher::new(
        vec![list(Kind::Aircraft, &["DLH*"])],
        Settings {
            max_per_hour: 2,
            cooldown_s: 100.0,
            ..Settings::default()
        },
    );
    let p = |c: &str| Event::new("adsb.decode").str("callsign", c);
    assert_eq!(w.process(&p("DLH1"), 0.0).len(), 1);
    assert_eq!(w.process(&p("DLH1"), 50.0).len(), 0, "repeat");
    assert_eq!(w.process(&p("DLH2"), 60.0).len(), 1);
    assert_eq!(w.process(&p("DLH3"), 70.0).len(), 0, "rate limit");
    assert_eq!(w.history().last().unwrap().why, "rate limit");
    assert_eq!(w.process(&p("DLH1"), 3700.0).len(), 1);
    let s = Settings {
        quiet_on: true,
        tz_offset_s: 3600,
        ..Settings::default()
    };
    assert!(in_quiet_hours(&s, 22.5 * 3600.0));
    assert!(!in_quiet_hours(&s, 12.0 * 3600.0));
    assert!(in_quiet_hours(&s, 5.0 * 3600.0));
}

#[test]
fn push_requests_keep_tokens_out_of_the_text() {
    let ch = Channels {
        ntfy: true,
        ntfy_topic: "alerts".into(),
        ntfy_token: "tk_secret".into(),
        telegram: true,
        telegram_token: "123:abc".into(),
        telegram_chat: "@chan".into(),
        webhook: true,
        webhook_url: "bad".into(),
        ..Channels::default()
    };
    let mut w = Watcher::new(
        vec![list(Kind::Aircraft, &["X"])],
        Settings {
            ch,
            ..Settings::default()
        },
    );
    let a = w.process(&Event::new("adsb.decode").str("hex", "x"), 0.0);
    assert_eq!(a[0].requests.len(), 2);
    assert_eq!(a[0].requests[0].url, "https://ntfy.sh/alerts");
    assert!(
        a[0].requests[0]
            .headers
            .contains(&"Authorization: Bearer tk_secret".into())
    );
    assert_eq!(a[0].errors.len(), 1);
    assert!(!a[0].errors[0].contains("secret"));
    assert!(!format!("{:?}", w.history()).contains("secret"));
    assert!(build_telegram(&Channels::default(), "a", "b").is_err());
}

#[test]
fn values_and_json() {
    assert_eq!(split_values("a, b;\nA\n\n c "), vec!["a", "b", "c"]);
    let l = vec![list(Kind::Ship, &["123"])];
    let (l2, s2) = from_json(&to_json(&l, &Settings::default())).unwrap();
    assert_eq!(l2, l);
    assert_eq!(s2, Settings::default());
}
