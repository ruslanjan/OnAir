// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use std::net::TcpListener;

#[test]
fn websocket_round_trip_on_loopback() {
    let l = TcpListener::bind("127.0.0.1:0").unwrap();
    let port = l.local_addr().unwrap().port();
    let t = std::thread::spawn(move || {
        let (mut s, _) = l.accept().unwrap();
        let path = testws::accept(&mut s);
        assert_eq!(path, "/x/y");
        let (op, p) = testws::recv(&mut s).unwrap();
        assert_eq!((op, p.as_slice()), (1, b"hello".as_slice()));
        testws::send(&mut s, 0x9, b"p").unwrap();
        testws::send(&mut s, 2, &vec![7u8; 70_000]).unwrap();
        testws::send(&mut s, 1, b"text").unwrap();
        let (op, p) = testws::recv(&mut s).unwrap();
        assert_eq!((op, p.as_slice()), (0xa, b"p".as_slice()));
        testws::send(&mut s, 8, b"").unwrap();
    });
    let feed = Feed::new("ws", 16);
    let mut c = WsClient::connect("127.0.0.1", port, "/x/y", &feed).unwrap();
    c.send_text("hello").unwrap();
    assert_eq!(
        c.recv(&feed, STALL).unwrap(),
        WsMsg::Binary(vec![7u8; 70_000])
    );
    assert_eq!(c.recv(&feed, STALL).unwrap(), WsMsg::Text("text".into()));
    assert!(c.recv(&feed, STALL).unwrap_err().contains("closed"));
    t.join().unwrap();
}

#[test]
fn connect_errors_and_stall() {
    assert!(connect("no-such-host.invalid", 1, Duration::from_millis(300)).is_err());
    let l = TcpListener::bind("127.0.0.1:0").unwrap();
    let port = l.local_addr().unwrap().port();
    let mut s = connect("127.0.0.1", port, CONNECT_TIMEOUT).unwrap();
    let _held = l.accept().unwrap();
    let feed = Feed::new("t", 16);
    let mut b = [0u8; 4];
    let e = read_full(&mut s, &mut b, &feed, Duration::from_millis(300)).unwrap_err();
    assert!(e.contains("no data"), "{e}");
    feed.request_stop();
    assert_eq!(
        read_full(&mut s, &mut b, &feed, STALL).unwrap_err(),
        "stopped"
    );
}

#[test]
fn reconnect_loop_gives_up_and_resets() {
    let feed = Feed::new("t", 16);
    let mut n = 0;
    reconnect_loop(&feed, 2, |_| {
        n += 1;
        Err(("down".into(), false))
    });
    assert_eq!(n, 3);
    assert_eq!(feed.down().as_deref(), Some("down"));
    let feed = Feed::new("t", 16);
    let mut n = 0;
    reconnect_loop(&feed, 1, |_| {
        n += 1;
        if n < 4 {
            Err(("x".into(), true))
        } else {
            Ok(())
        }
    });
    assert_eq!(n, 4);
    assert!(feed.down().is_none());
}
