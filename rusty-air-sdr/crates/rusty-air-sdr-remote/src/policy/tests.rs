// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn token() {
    assert!(!token_usable("") && !token_usable("0123456789abcde"));
    assert!(token_usable("0123456789abcdef"));
    assert!(!token_usable("0123456789abcde f") && !token_usable(&"a".repeat(300)));
    assert!(token_equal("0123456789abcdef", "0123456789abcdef"));
    assert!(!token_equal("0123456789abcdef", "0123456789abcdeg"));
    assert!(!token_equal("0123456789abcdef", "0123456789abcde"));
    assert!(token_equal("", ""));
    assert!(!token_equal(&"a".repeat(400), &"a".repeat(400)));
    assert_eq!(extract_token("Bearer abc", ""), "abc");
    assert_eq!(extract_token("bearer   abc  ", ""), "abc");
    // never from the address; for a WebSocket of a browser, from the subprotocol list (hexadecimal)
    assert_eq!(extract_token("Basic abc", ""), "");
    assert_eq!(extract_token("", "rusty_air_sdr.v1, rusty_air_sdr.bearer.7a7A21"), "zz!");
    // the names of OnAir SDR still work
    assert_eq!(extract_token("", "onair.v1, onair.bearer.7a7A21"), "zz!");
    assert_eq!(extract_token("Bearer abc", "onair.bearer.7a7a"), "abc");
    for bad in [
        "onair.bearer.",
        "onair.bearer.7",
        "onair.bearer.zz",
        "rusty_air_sdr.bearer.",
        "rusty_air_sdr.bearer.zz",
        "onair.bearer.ff",
        "bearer.7a7a",
        "token=zz",
    ] {
        assert_eq!(extract_token("", bad), "", "{bad}");
    }
    assert!(
        query_has_token("x=1&token=zz&y=2")
            && query_has_token("Token")
            && query_has_token("access_token=1")
    );
    assert!(!query_has_token("mytoken=1") && !query_has_token("x=token") && !query_has_token(""));
    assert_eq!(extract_token("Bearer ", ""), "");
    let t = "0123456789abcdef";
    assert_eq!(authorise(true, false, "", ""), Auth::Allow);
    assert_eq!(authorise(true, true, t, t), Auth::Allow);
    assert_eq!(authorise(true, true, t, "x"), Auth::NeedToken);
    assert_eq!(authorise(true, true, "", ""), Auth::NoTokenConfigured);
    assert_eq!(authorise(false, false, t, ""), Auth::NeedToken);
    assert_eq!(
        authorise(false, false, "short", "short"),
        Auth::NoTokenConfigured
    );
    let a = new_token();
    assert_eq!(a.len(), 24);
    assert!(token_usable(&a));
    assert_ne!(a, new_token());
}

#[test]
fn rate() {
    let mut r = RateLimiter::new(2.0, 3.0);
    let ok = (0..10).filter(|_| r.allow("a", 100.0)).count();
    assert_eq!(ok, 3);
    assert!(!r.allow("a", 100.2));
    assert!(r.allow("a", 100.6));
    assert!(r.allow("b", 100.0));
    let ra = r.retry_after("a", 100.6);
    assert!(ra > 0.3 && ra <= 0.5, "{ra}");
    assert!(r.allow("a", 200.0) && r.allow("a", 200.0) && r.allow("a", 200.0));
    assert!(!r.allow("a", 200.0));
    let mut small = RateLimiter::with_keys(1.0, 1.0, 4);
    for i in 0..100 {
        small.allow(&format!("k{i}"), 1.0);
    }
    assert!(small.keys() <= 4);
    for _ in 0..3 {
        r.allow("t", 50.0);
    }
    assert!(!r.allow("t", 40.0));
}

#[test]
fn routes() {
    let r = parse_route("GET", "/api/v1/status");
    assert_eq!((r.ep, r.status), (Ep::Status, 200));
    let r = parse_route("POST", "/api/v1/status");
    assert_eq!((r.status, r.allow), (405, "GET"));
    let r = parse_route("GET", "/api/v1/gain");
    assert_eq!((r.status, r.allow), (405, "POST"));
    assert_eq!(
        parse_route("POST", "/api/v1/recording/start").ep,
        Ep::RecordStart
    );
    assert_eq!(parse_route("GET", "/").ep, Ep::Page);
    assert_eq!(parse_route("GET", "/api/v1/").ep, Ep::Index);
    let r = parse_route("GET", "/api/v2/status");
    assert!(r.status == 404 && r.msg.contains("version"));
    assert_eq!(parse_route("GET", "/api/v10/status").status, 404);
    for bad in ["/api/v1/../x", "/api//v1", "/a%20b", "/a\\b", "x"] {
        assert_eq!(parse_route("GET", bad).status, 400, "{bad}");
    }
    for p in [
        "/api/v1/keys",
        "/api/v1/x/voice_keys",
        "/api/v1/settings",
        "/api/v1/x/my-password",
        "/api/v1/apikey",
    ] {
        assert_eq!(parse_route("GET", p).status, 403, "{p}");
    }
    assert_eq!(parse_route("GET", "/api/v1/monkey").status, 403);
    assert_eq!(parse_route("GET", "/api/v1/x/server").ep, Ep::Extra);
    assert_eq!(parse_route("PUT", "/api/v1/x/server").status, 405);
    let r = parse_route("GET", "/api/v1/nothing");
    assert_eq!((r.status, r.msg.as_str()), (404, "no such endpoint"));
    assert!(endpoint_list().contains(&"POST /api/v1/frequency".to_owned()));
}

#[test]
fn lines_and_ring() {
    let e = Event {
        kind: "ais.decode".into(),
        time: 1760000000.5,
        mode: "AIS".into(),
        mode_id: "ais".into(),
        freq_hz: 162025000.0,
        summary: "a\"b".into(),
        fields: vec![("mmsi".into(), "123".into())],
        position: Some((1.5, -2.0)),
    };
    let l = event_line(&e, 7, 0);
    assert_eq!(
        l,
        "{\"v\":1,\"seq\":7,\"type\":\"ais.decode\",\"time\":1760000000.500,\"mode\":\"AIS\",\"freqHz\":162025000,\"fields\":{\"summary\":\"a\\\"b\",\"mmsi\":\"123\",\"lat\":1.5,\"lon\":-2}}"
    );
    let v: serde_json::Value = serde_json::from_str(&l).unwrap();
    assert_eq!(v["fields"]["mmsi"], "123");
    let short = event_line(&e, 0, 100);
    assert!(short.ends_with(",\"truncated\":true}") && short.len() <= 100);
    assert_eq!(event_line(&e, 0, 10), "{\"v\":1,\"truncated\":true}");
    assert_eq!(e.ident(), "123");

    let mut r = EventRing::new(3);
    let mut cur = u64::MAX;
    let mut out = Vec::new();
    assert!(!r.since(&mut cur, 10, &mut out));
    assert_eq!(cur, 0);
    for i in 0..5 {
        assert_eq!(r.push(format!("{i}")), i);
    }
    assert!(r.since(&mut cur, 10, &mut out));
    assert_eq!(out, ["2", "3", "4"]);
    assert_eq!(cur, 5);
    out.clear();
    assert!(!r.since(&mut cur, 10, &mut out) && out.is_empty());
    let mut c2 = 3;
    r.since(&mut c2, 1, &mut out);
    assert_eq!((out.as_slice(), c2), (&["3".to_owned()][..], 4));
}

#[test]
fn metrics_and_json() {
    let t = metrics_text(&Metrics {
        mode: "F\"M".into(),
        running: true,
        frequency_hz: 100e6,
        ..Metrics::default()
    });
    assert!(t.contains("rusty_air_sdr_info{mode=\"F\\\"M\",device=\"\"} 1\n"));
    assert!(t.contains("rusty_air_sdr_receiver_running 1\n"));
    assert!(t.contains("rusty_air_sdr_frequency_hertz 100000000\n"));
    assert_eq!(json_num(1.0), "1");
    assert_eq!(json_num(0.5), "0.5");
    assert_eq!(json_num(f64::NAN), "null");
    assert_eq!(json_string("a\u{1}\n"), "\"a\\u0001\\n\"");
}

struct Fake {
    f: f64,
    m: String,
}
impl RigctlRadio for Fake {
    fn freq(&self) -> Option<f64> {
        Some(self.f)
    }
    fn set_freq(&mut self, hz: f64) -> bool {
        self.f = hz;
        true
    }
    fn mode(&self) -> Option<(String, i64)> {
        Some((self.m.clone(), 12500))
    }
    fn set_mode(&mut self, m: &str, _pb: i64) -> bool {
        self.m = m.into();
        true
    }
    fn strength_db(&self) -> Option<f64> {
        Some(-40.4)
    }
}

#[test]
fn rigctl() {
    let mut r = Fake {
        f: 145e6,
        m: "FM".into(),
    };
    let mut q = false;
    let mut s = RigctlSession::default();
    let mut h = |l: &str, s: &mut RigctlSession, q: &mut bool| rigctl_handle(l, &mut r, q, s);
    assert_eq!(h("f", &mut s, &mut q), "145000000\n");
    assert_eq!(h("F 145500000", &mut s, &mut q), "RPRT 0\n");
    assert_eq!(h("+f", &mut s, &mut q), "145500000\n");
    assert_eq!(h("F x", &mut s, &mut q), "RPRT -1\n");
    assert_eq!(h("M usb 2400", &mut s, &mut q), "RPRT 0\n");
    assert_eq!(h("m", &mut s, &mut q), "USB\n12500\n");
    assert_eq!(h("M XYZ 0", &mut s, &mut q), "RPRT -1\n");
    assert_eq!(h("T 1", &mut s, &mut q), "RPRT -11\n");
    assert_eq!(h("T 0", &mut s, &mut q), "RPRT 0\n");
    assert_eq!(h("t", &mut s, &mut q), "0\n");
    assert_eq!(h("l STRENGTH", &mut s, &mut q), "-40\n");
    assert_eq!(h("s", &mut s, &mut q), "0\nVFOA\n");
    assert_eq!(h("\\chk_vfo", &mut s, &mut q), "0\n");
    assert_eq!(h("Z", &mut s, &mut q), "RPRT -4\n");
    assert_eq!(h("", &mut s, &mut q), "RPRT -1\n");
    assert_eq!(h("a\u{1}", &mut s, &mut q), "RPRT -8\n");
    assert!(h("POST / HTTP/1.1", &mut s, &mut q).is_empty() && q);
    assert!(h("Host: x", &mut s, &mut q).is_empty() && q);
    assert!(h("q", &mut s, &mut q).is_empty() && q);
    let mut s2 = RigctlSession {
        token: "0123456789abcdef".into(),
        required: true,
        ..Default::default()
    };
    assert_eq!(h("F 1000", &mut s2, &mut q), "RPRT -1\n");
    assert_eq!(h("f", &mut s2, &mut q), "145500000\n");
    assert_eq!(h("\\auth 0123456789abcdef", &mut s2, &mut q), "RPRT 0\n");
    assert_eq!(h("F 1000", &mut s2, &mut q), "RPRT 0\n");
    let mut s3 = s2.clone();
    s3.authed = false;
    h("\\auth x", &mut s3, &mut q);
    h("\\auth x", &mut s3, &mut q);
    assert!(h("\\auth x", &mut s3, &mut q).is_empty() && q);
}
