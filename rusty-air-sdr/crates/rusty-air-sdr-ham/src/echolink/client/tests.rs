// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use std::net::TcpListener;

fn wait(mut f: impl FnMut() -> bool, ms: u64) -> bool {
    for _ in 0..ms / 10 {
        if f() {
            return true;
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    f()
}

fn cfg(call: &str) -> ClientConfig {
    ClientConfig {
        call: call.into(),
        name: "Test".into(),
        audio_port: 0,
        bind: IpAddr::V4(Ipv4Addr::LOCALHOST),
        network_enabled: true,
        ..Default::default()
    }
}

#[test]
fn off_by_default() {
    assert!(!ClientConfig::default().network_enabled);
    assert!(
        Client::open(ClientConfig {
            call: "LY1ABC".into(),
            ..Default::default()
        })
        .is_err()
    );
}

#[test]
fn two_clients_on_loopback() {
    let mut a = Client::open(cfg("LY1ABC")).unwrap();
    let b = Client::open(cfg("LY2XYZ")).unwrap();
    let bport = b.status().local_audio_port;
    assert!(a.connect(SocketAddr::new(IpAddr::V4(Ipv4Addr::LOCALHOST), bport)));
    assert!(wait(
        || a.status().qso == QsoState::Connected && b.status().qso == QsoState::Connected,
        3000
    ));
    assert_eq!(a.status().peer_call, "LY2XYZ");
    // one second of a 500 Hz tone
    let tone: Vec<i16> = (0..8000)
        .map(|i| ((i as f64 * 2.0 * std::f64::consts::PI * 500.0 / 8000.0).sin() * 8000.0) as i16)
        .collect();
    a.set_transmit(true);
    for c in tone.chunks(640) {
        a.push_tx(c);
    }
    a.set_transmit(false);
    let mut got = Vec::new();
    assert!(wait(
        || {
            got.extend(b.pull_rx(100_000));
            got.len() >= 8000
        },
        3000
    ));
    let rms = (got[1000..8000]
        .iter()
        .map(|&x| (x as f64).powi(2))
        .sum::<f64>()
        / 7000.0)
        .sqrt();
    assert!(rms > 2000.0, "rms {rms}");
    assert!(a.status().packets_out >= 12);
    a.send_chat("73");
    assert!(wait(
        || b.take_chat().iter().any(|c| c == "LY1ABC>73"),
        2000
    ));
    a.close();
    assert!(wait(|| b.status().qso == QsoState::Idle, 2000));
}

#[test]
fn directory_against_a_fake_server() {
    let ls = TcpListener::bind("127.0.0.1:0").unwrap();
    let port = ls.local_addr().unwrap().port();
    let srv = std::thread::spawn(move || {
        let mut got = Vec::new();
        for answer in [
            &b"OK2.6"[..],
            b"@@@\n1\nLY1ABC\nKris [ON 08:30]\n12345\n127.0.0.1\n+++",
        ] {
            let (mut c, _) = ls.accept().unwrap();
            let mut b = [0u8; 256];
            let n = c.read(&mut b).unwrap();
            got.push(b[..n].to_vec());
            c.write_all(answer).unwrap();
        }
        got
    });
    let t = Duration::from_secs(2);
    assert_eq!(
        directory_login(
            "127.0.0.1",
            port,
            "ly1abc",
            "secret",
            DirStatus::Online,
            "Vilnius",
            t
        )
        .as_deref(),
        Ok("OK2.6")
    );
    let l = directory_list("127.0.0.1", port, t).unwrap();
    assert_eq!(l.len(), 1);
    assert_eq!(l[0].id, 12345);
    let got = srv.join().unwrap();
    assert!(got[0].starts_with(b"lLY1ABC\xAC\xACsecret\rONLINE3.38("));
    assert_eq!(got[1], b"s");
}
