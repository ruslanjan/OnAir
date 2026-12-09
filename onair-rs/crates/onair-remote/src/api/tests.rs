// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The API on a loopback port, with a bridge and no engine.

use super::*;
use crate::bridge::default_devices;
use crate::net::http_roundtrip;
use onair_core::{Decode, ModeId};
use onair_engine::Snapshot;

fn start(cfg: ApiConfig, opt: ApiOptions) -> (ApiServer, Arc<Bridge>, u16) {
    let b = Arc::new(Bridge::new(default_devices(ModeId("fm"))));
    let mut s = ApiServer::new(b.clone(), opt);
    s.configure(ApiConfig {
        on: true,
        port: 0,
        ..cfg
    })
    .unwrap();
    let p = s.port().unwrap();
    (s, b, p)
}

fn get(port: u16, path: &str, extra: &str) -> (u16, String, String) {
    let r = format!("GET {path} HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\n{extra}\r\n");
    let (c, h, b) = http_roundtrip(port, r.as_bytes()).unwrap();
    (c, h, String::from_utf8_lossy(&b).into_owned())
}

fn post(port: u16, path: &str, body: &str, ctype: &str) -> (u16, String) {
    let r = format!(
        "POST {path} HTTP/1.1\r\nHost: localhost\r\nContent-Type: {ctype}\r\nContent-Length: {}\r\n\r\n{body}",
        body.len()
    );
    let (c, _, b) = http_roundtrip(port, r.as_bytes()).unwrap();
    (c, String::from_utf8_lossy(&b).into_owned())
}

fn json(s: &str) -> serde_json::Value {
    serde_json::from_str(s).unwrap_or_else(|e| panic!("{e}: {s}"))
}

#[test]
fn routes_and_controls() {
    let (srv, b, port) = start(
        ApiConfig::default(),
        ApiOptions {
            page: Some("<!doctype html>x".into()),
            ..ApiOptions::default()
        },
    );
    let (c, _, body) = get(port, "/api/v1", "");
    assert_eq!(c, 200);
    assert!(json(&body)["endpoints"].as_array().unwrap().len() > 20);
    let (c, h, body) = get(port, "/", "");
    assert!(c == 200 && body.starts_with("<!doctype") && h.contains("Content-Security-Policy"));
    assert!(!h.to_ascii_lowercase().contains("access-control"));
    assert_eq!(json(&get(port, "/api/v1/status", "").2)["running"], false);
    assert_eq!(json(&get(port, "/api/v1/devices", "").2)[0]["kind"], "test");
    assert!(
        json(&get(port, "/api/v1/modes", "").2)
            .as_array()
            .unwrap()
            .len()
            > 10
    );
    let (c, _, body) = get(port, "/api/v1/spectrum?bins=5", "");
    assert_eq!((c, json(&body)["running"].clone()), (200, false.into()));
    assert_eq!(get(port, "/api/v1/nothing", "").0, 404);
    assert_eq!(get(port, "/api/v1/keys", "").0, 403);
    assert_eq!(get(port, "/api/v2/status", "").0, 404);
    assert_eq!(get(port, "/api/v1/gain", "").0, 405);
    assert_eq!(get(port, "/api/v1/ws", "").0, 426);
    assert_eq!(get(port, "/api/v1/memories", "").0, 501);
    assert_eq!(get(port, "/mcp", "").0, 404);
    let (c, _, m) = get(port, "/api/v1/metrics", "");
    assert!(c == 200 && m.contains("onair_receiver_running 0"));

    // POST: content type, flat JSON, checks, then the control waits in the bridge
    assert_eq!(
        post(port, "/api/v1/frequency", "{\"mhz\":162.55}", "text/plain").0,
        415
    );
    assert_eq!(
        post(port, "/api/v1/frequency", "{\"a\":{}}", "application/json").0,
        400
    );
    assert_eq!(
        post(
            port,
            "/api/v1/frequency",
            "{\"mhz\":-1}",
            "application/json"
        )
        .0,
        400
    );
    let (c, body) = post(
        port,
        "/api/v1/frequency",
        "{\"mhz\":162.55}",
        "application/json",
    );
    assert_eq!((c, body.as_str()), (200, "{\"ok\":true}"));
    assert_eq!(
        post(port, "/api/v1/mode", "{\"id\":\"ais\"}", "application/json").0,
        200
    );
    let n = crate::bridge::mode_number(ModeId("pocsag")).unwrap();
    assert_eq!(
        post(
            port,
            "/api/v1/mode",
            &format!("{{\"family\":{n}}}"),
            "application/json"
        )
        .0,
        200
    );
    assert_eq!(
        post(
            port,
            "/api/v1/mode",
            "{\"family\":99999}",
            "application/json"
        )
        .0,
        400
    );
    assert_eq!(
        post(port, "/api/v1/start", "{\"device\":0}", "application/json").0,
        200
    );
    assert_eq!(
        post(port, "/api/v1/start", "{\"device\":50}", "application/json").0,
        400
    );
    assert_eq!(
        post(port, "/api/v1/gain", "{\"db\":30}", "application/json").0,
        200
    );
    assert_eq!(
        post(port, "/api/v1/autogain", "{\"on\":1}", "application/json").0,
        400
    );
    assert_eq!(
        post(
            port,
            "/api/v1/volume",
            "{\"level\":0.5}",
            "application/json"
        )
        .0,
        200
    );
    assert_eq!(
        post(port, "/api/v1/mute", "{\"on\":true}", "application/json").0,
        200
    );
    assert_eq!(post(port, "/api/v1/stop", "", "application/json").0, 200);
    assert_eq!(
        post(port, "/api/v1/tx/start", "{}", "application/json").0,
        501
    );
    let c = b.take_controls(100);
    assert_eq!(
        c,
        vec![
            Control::Frequency(162.55e6),
            Control::Mode(ModeId("ais")),
            Control::Mode(ModeId("pocsag")),
            Control::Start(Some(0)),
            Control::Gain(Some(30.0)),
            Control::Volume(0.5),
            Control::Mute(true),
            Control::Stop,
        ]
    );

    // messages: the ring behind /events
    let snap = Snapshot {
        running: true,
        center: 162e6,
        ..Snapshot::default()
    };
    b.publish(Arc::new(snap.clone()), &[], 0.0);
    let (_, _, body) = get(port, "/api/v1/events", "");
    assert_eq!(json(&body)["next"], 0);
    b.publish(
        Arc::new(snap),
        &[
            Decode::new(ModeId("ais"), "a"),
            Decode::new(ModeId("ais"), "b"),
        ],
        0.0,
    );
    let v = json(&get(port, "/api/v1/events?since=0&max=1", "").2);
    assert_eq!(
        (v["next"].as_u64(), v["gap"].as_bool()),
        (Some(1), Some(false))
    );
    assert_eq!(v["events"][0]["fields"]["summary"], "a");
    assert_eq!(get(port, "/api/v1/events?since=x", "").0, 400);
    let st = srv.status();
    assert!(st.listening && st.requests > 20 && st.rejected > 5);
}

#[test]
fn guards_and_tokens() {
    let tok = "0123456789abcdef";
    let (mut srv, _b, port) = start(
        ApiConfig {
            token: tok.into(),
            require_token_local: true,
            ..ApiConfig::default()
        },
        ApiOptions::default(),
    );
    assert_eq!(get(port, "/api/v1/status", "").0, 401);
    let auth = format!("Authorization: Bearer {tok}\r\n");
    assert_eq!(get(port, "/api/v1/status", &auth).0, 200);
    assert_eq!(get(port, &format!("/api/v1/status?token={tok}"), "").0, 200);
    // DNS rebinding and other sites' pages
    let r = format!("GET /api/v1/status HTTP/1.1\r\nHost: evil.example\r\n{auth}\r\n");
    assert_eq!(http_roundtrip(port, r.as_bytes()).unwrap().0, 403);
    let o = format!("{auth}Origin: http://evil.example\r\n");
    assert_eq!(get(port, "/api/v1/status", &o).0, 403);
    let o = format!("{auth}Origin: http://127.0.0.1:{port}\r\n");
    assert_eq!(get(port, "/api/v1/status", &o).0, 200);
    let r = b"GET /api/v1/status HTTP/1.1\r\n\r\n";
    assert_eq!(http_roundtrip(port, r).unwrap().0, 400);
    // a token change alone keeps the port
    srv.configure(ApiConfig {
        on: true,
        port,
        token: "fedcba9876543210".into(),
        require_token_local: true,
        ..ApiConfig::default()
    })
    .unwrap();
    assert_eq!(srv.port(), Some(port));
    assert_eq!(get(port, "/api/v1/status", &auth).0, 401);
    // LAN needs a long token
    assert!(
        srv.configure(ApiConfig {
            on: true,
            lan: true,
            token: "short".into(),
            ..ApiConfig::default()
        })
        .is_err()
    );
    assert!(srv.port().is_none());
    srv.configure(ApiConfig::default()).unwrap();
    assert!(!srv.status().listening);
}

#[test]
fn rate_limit() {
    let (_srv, _b, port) = start(
        ApiConfig {
            rate_per_sec: 1.0,
            rate_burst: 3.0,
            ..ApiConfig::default()
        },
        ApiOptions::default(),
    );
    let codes: Vec<u16> = (0..5).map(|_| get(port, "/api/v1/status", "").0).collect();
    assert_eq!(&codes[..3], &[200, 200, 200]);
    assert_eq!(codes[4], 429);
}

struct Ex;
impl Extra for Ex {
    fn handle(&self, method: &str, path: &str, body: &Map<String, Value>) -> Option<(u16, String)> {
        match (method, path) {
            ("GET", "/api/v1/x/server") => Some((200, "{\"name\":\"t\"}".into())),
            ("POST", "/api/v1/x/autostart") => match body.get("on") {
                Some(Value::Bool(_)) => Some((200, "{\"ok\":true}".into())),
                _ => Some((400, "give on: true or false".into())),
            },
            _ => None,
        }
    }
}

struct EchoMcp;
impl McpHandler for EchoMcp {
    fn handle_http(&self, method: &str, body: &str) -> (u16, String) {
        if method == "GET" {
            return (405, String::new());
        }
        (200, body.to_owned())
    }
}

#[test]
fn extra_mcp_and_static() {
    let dir = std::env::temp_dir().join(format!("onair-remote-app-{}", std::process::id()));
    std::fs::create_dir_all(dir.join("sub")).unwrap();
    std::fs::write(dir.join("index.html"), "<p>app</p>").unwrap();
    std::fs::write(dir.join("sub/a.js"), "x=1").unwrap();
    std::fs::write(dir.join(".hidden"), "no").unwrap();
    let (_srv, _b, port) = start(
        ApiConfig::default(),
        ApiOptions {
            extra: Some(Arc::new(Ex)),
            mcp: Some(Arc::new(EchoMcp)),
            app_root: Some(dir.clone()),
            ..ApiOptions::default()
        },
    );
    assert_eq!(get(port, "/api/v1/x/server", "").2, "{\"name\":\"t\"}");
    assert_eq!(get(port, "/api/v1/x/other", "").0, 404);
    assert_eq!(
        post(
            port,
            "/api/v1/x/autostart",
            "{\"on\":true}",
            "application/json"
        )
        .0,
        200
    );
    assert_eq!(
        post(port, "/api/v1/x/autostart", "{}", "application/json").0,
        400
    );
    let (c, body) = post(port, "/mcp", "{\"jsonrpc\":\"2.0\"}", "application/json");
    assert_eq!((c, body.as_str()), (200, "{\"jsonrpc\":\"2.0\"}"));
    assert_eq!(get(port, "/mcp", "").0, 405);
    assert_eq!(post(port, "/mcp", "{}", "text/plain").0, 415);
    let (c, h, _) = get(port, "/app", "");
    assert!(c == 302 && h.contains("Location: /app/"));
    let (c, h, body) = get(port, "/app/", "");
    assert!(c == 200 && body == "<p>app</p>" && h.contains("text/html"));
    let (c, h, _) = get(port, "/app/sub/a.js", "");
    assert!(c == 200 && h.contains("text/javascript"));
    assert_eq!(get(port, "/app/.hidden", "").0, 404);
    assert_eq!(get(port, "/app/../Cargo.toml", "").0, 404);
    assert_eq!(get(port, "/app/v1/info", "").0, 501);
    let _ = std::fs::remove_dir_all(&dir);

    // an MCP-only port carries nothing else
    let b = Arc::new(Bridge::default());
    let mut m = ApiServer::new(
        b,
        ApiOptions {
            mcp: Some(Arc::new(EchoMcp)),
            ..ApiOptions::default()
        },
    );
    m.configure(ApiConfig {
        on: true,
        port: 0,
        mcp_only: true,
        ..ApiConfig::default()
    })
    .unwrap();
    let mp = m.port().unwrap();
    assert_eq!(get(mp, "/api/v1/status", "").0, 404);
    assert_eq!(post(mp, "/mcp", "{}", "application/json").0, 200);
}

// ------------------------------------------------------------------ WebSocket

fn ws_send(s: &mut TcpStream, op: u8, payload: &[u8]) {
    let mask = [1u8, 2, 3, 4];
    let mut f = vec![0x80 | op];
    if payload.len() < 126 {
        f.push(0x80 | payload.len() as u8);
    } else {
        f.push(0x80 | 126);
        f.extend_from_slice(&(payload.len() as u16).to_be_bytes());
    }
    f.extend_from_slice(&mask);
    f.extend(payload.iter().enumerate().map(|(i, b)| b ^ mask[i & 3]));
    s.write_all(&f).unwrap();
}

/// Read one server frame: (opcode, payload).
fn ws_read(s: &mut TcpStream) -> (u8, Vec<u8>) {
    let mut h = [0u8; 2];
    s.read_exact(&mut h).unwrap();
    let mut n = u64::from(h[1] & 0x7f);
    if n == 126 {
        let mut e = [0u8; 2];
        s.read_exact(&mut e).unwrap();
        n = u64::from(u16::from_be_bytes(e));
    } else if n == 127 {
        let mut e = [0u8; 8];
        s.read_exact(&mut e).unwrap();
        n = u64::from_be_bytes(e);
    }
    let mut p = vec![0u8; n as usize];
    s.read_exact(&mut p).unwrap();
    (h[0] & 0x0f, p)
}

fn ws_until(s: &mut TcpStream, pred: impl Fn(u8, &[u8]) -> bool) -> (u8, Vec<u8>) {
    for _ in 0..200 {
        let (op, p) = ws_read(s);
        if pred(op, &p) {
            return (op, p);
        }
    }
    panic!("no such frame");
}

#[test]
fn websocket() {
    let (_srv, b, port) = start(ApiConfig::default(), ApiOptions::default());
    let mut s = TcpStream::connect(("127.0.0.1", port)).unwrap();
    s.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
    s.write_all(b"GET /api/v1/ws HTTP/1.1\r\nHost: localhost\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Version: 13\r\nSec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n\r\n").unwrap();
    let mut head = Vec::new();
    while !head.ends_with(b"\r\n\r\n") {
        let mut c = [0u8; 1];
        s.read_exact(&mut c).unwrap();
        head.push(c[0]);
    }
    let head = String::from_utf8(head).unwrap();
    assert!(head.starts_with("HTTP/1.1 101"), "{head}");
    // RFC 6455's example key and answer
    assert!(
        head.contains("Sec-WebSocket-Accept: s3pPLMBiTxaQ9kYGzzhZRbK+xOo="),
        "{head}"
    );
    // telemetry comes at once
    let (op, p) = ws_read(&mut s);
    assert_eq!(op, 1);
    assert_eq!(json(std::str::from_utf8(&p).unwrap())["type"], "telemetry");
    let snap = Snapshot {
        running: true,
        center: 100e6,
        sample_rate: 2e6,
        spectrum: vec![-60.0; 1024],
        spectrum_seq: 1,
        mode: Some(ModeId("fm")),
        ..Snapshot::default()
    };
    b.publish(Arc::new(snap), &[], 0.0);
    ws_send(&mut s, 1, b"{\"spectrum\":true,\"bins\":64,\"fmt\":\"u8\",\"events\":true,\"audio\":true,\"arate\":8000}");
    let (_, p) = ws_until(&mut s, |op, p| {
        op == 1 && p.starts_with(b"{\"type\":\"subscribed\"")
    });
    let v = json(std::str::from_utf8(&p).unwrap());
    assert_eq!(
        (v["spectrum"].as_bool(), v["audio"].as_bool()),
        (Some(true), Some(true))
    );
    let (_, p) = ws_until(&mut s, |op, p| op == 2 && p.first() == Some(&1));
    assert_eq!(p.len(), 21 + 64);
    // a message and some audio
    b.publish(b.snapshot(), &[Decode::new(ModeId("fm"), "hello")], 0.0);
    let (_, p) = ws_until(&mut s, |op, p| {
        op == 1 && p.starts_with(b"{\"type\":\"event\"")
    });
    assert_eq!(
        json(std::str::from_utf8(&p).unwrap())["data"]["fields"]["summary"],
        "hello"
    );
    b.audio.push(&onair_core::AudioBlock {
        rate: 8000,
        channels: 1,
        samples: vec![0.25; 800],
    });
    let (_, p) = ws_until(&mut s, |op, p| op == 2 && p.first() == Some(&2));
    assert_eq!(p.len(), 1 + 1600);
    // bad text, ping, close
    ws_send(&mut s, 1, b"nope");
    ws_until(&mut s, |op, p| {
        op == 1 && p.starts_with(b"{\"type\":\"error\"")
    });
    ws_send(&mut s, 9, b"hi");
    let (_, p) = ws_until(&mut s, |op, _| op == 10);
    assert_eq!(p, b"hi");
    ws_send(&mut s, 8, &[0x03, 0xe8]);
    let (_, p) = ws_until(&mut s, |op, _| op == 8);
    assert_eq!(p, [0x03, 0xe8]);
    // The session ends just after the close frame.
    let t0 = std::time::Instant::now();
    while b.audio.listeners() != 0 && t0.elapsed() < Duration::from_secs(5) {
        std::thread::sleep(Duration::from_millis(5));
    }
    assert_eq!(b.audio.listeners(), 0);

    // an unmasked client frame closes with 1002
    let mut s2 = TcpStream::connect(("127.0.0.1", port)).unwrap();
    s2.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
    s2.write_all(b"GET /api/v1/ws HTTP/1.1\r\nHost: localhost\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Version: 13\r\nSec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n\r\n").unwrap();
    let mut buf = [0u8; 1];
    let mut head = Vec::new();
    while !head.ends_with(b"\r\n\r\n") {
        s2.read_exact(&mut buf).unwrap();
        head.push(buf[0]);
    }
    s2.write_all(&[0x81, 0x02, b'h', b'i']).unwrap();
    let (_, p) = ws_until(&mut s2, |op, _| op == 8);
    assert_eq!(p, 1002u16.to_be_bytes());
}
