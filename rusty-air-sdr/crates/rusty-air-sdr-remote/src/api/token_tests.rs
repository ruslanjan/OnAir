// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Where the token of a request may be: the Authorization header, and for a
//! WebSocket the subprotocol list. Never the address.

use super::tests::{get, start};
use super::*;
use std::io::{Read, Write};

#[test]
fn the_token_is_never_taken_from_the_address() {
    let tok = "0123456789abcdef";
    let (_srv, _b, port) = start(
        ApiConfig {
            token: tok.into(),
            require_token_local: true,
            ..ApiConfig::default()
        },
        ApiOptions {
            page: Some("<!doctype html>x".into()),
            ..ApiOptions::default()
        },
    );
    let auth = format!("Authorization: Bearer {tok}\r\n");
    assert_eq!(get(port, "/api/v1/status", "").0, 401);
    assert_eq!(get(port, "/api/v1/status", &auth).0, 200);
    // a token in the address is refused, also a correct one and also beside the header
    let (code, _, body) = get(port, &format!("/api/v1/status?token={tok}"), "");
    assert!(
        code == 400 && body.contains("Authorization: Bearer"),
        "{code} {body}"
    );
    assert_eq!(
        get(port, &format!("/api/v1/status?token={tok}"), &auth).0,
        400
    );
    assert_eq!(
        get(port, "/api/v1/status?x=1&access_token=zz", &auth).0,
        400
    );
    // the page is a static file: a browser opens it with no header, then the page sends the token
    assert_eq!(get(port, "/", "").0, 200);
    assert_eq!(get(port, "/?token=zz", "").0, 400);
    // the subprotocol entry is for the WebSocket only
    let hex: String = tok.bytes().map(|b| format!("{b:02x}")).collect();
    let proto = format!("Sec-WebSocket-Protocol: rusty_air_sdr.v1, rusty_air_sdr.bearer.{hex}\r\n");
    assert_eq!(get(port, "/api/v1/status", &proto).0, 401);
    let ws = |extra: &str| {
        let r = format!(
            "GET /api/v1/ws HTTP/1.1\r\nHost: localhost\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n\
             Sec-WebSocket-Version: 13\r\nSec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n{extra}\r\n"
        );
        let mut s = TcpStream::connect(("127.0.0.1", port)).unwrap();
        s.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        s.write_all(r.as_bytes()).unwrap();
        let mut head = Vec::new();
        let mut c = [0u8; 1];
        while !head.ends_with(b"\r\n\r\n") && s.read_exact(&mut c).is_ok() {
            head.push(c[0]);
        }
        String::from_utf8_lossy(&head).into_owned()
    };
    assert!(ws("").starts_with("HTTP/1.1 401"));
    assert!(
        ws("Sec-WebSocket-Protocol: rusty_air_sdr.v1, rusty_air_sdr.bearer.00\r\n").starts_with("HTTP/1.1 401")
    );
    let head = ws(&proto);
    assert!(
        head.starts_with("HTTP/1.1 101") && head.contains("Sec-WebSocket-Protocol: rusty_air_sdr.v1\r\n"),
        "{head}"
    );
    assert!(ws(&auth).starts_with("HTTP/1.1 101"));
}
