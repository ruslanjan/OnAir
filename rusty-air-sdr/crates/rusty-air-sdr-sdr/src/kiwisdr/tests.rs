// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::net::testws;
use std::net::TcpListener;

fn snd(seq: u32, iq: &[(i16, i16)]) -> Vec<u8> {
    let mut m = b"SND".to_vec();
    m.push(SND_STEREO);
    m.extend_from_slice(&seq.to_le_bytes());
    m.extend_from_slice(&1070u16.to_be_bytes());
    m.extend_from_slice(&[0u8; 10]);
    for (i, q) in iq {
        m.extend_from_slice(&i.to_be_bytes());
        m.extend_from_slice(&q.to_be_bytes());
    }
    m
}

#[test]
fn messages() {
    assert_eq!(url_decode("a%20b%zz%4"), "a b%zz%4");
    assert_eq!(url_encode("p w/é"), "p%20w%2F%C3%A9");
    let kv = parse_msg(b"MSG sample_rate=12001.135 name=My%20Kiwi flag").unwrap();
    assert_eq!(kv[1], ("name".into(), "My Kiwi".into()));
    assert_eq!(kv[2], ("flag".into(), String::new()));
    assert!(parse_msg(b"SND").is_none());
    let s = parse_snd(&snd(7, &[(16384, -16384)]), false).unwrap();
    assert_eq!((s.seq, s.samples[0]), (7, Complex32::new(0.5, -0.5)));
    assert!((s.rssi_dbm + 20.0).abs() < 1e-9);
    assert_eq!(
        parse_snd(&snd(7, &[(1, 2)]), true).unwrap().samples[0].re,
        2.0 / 32768.0
    );
    let mut audio = snd(1, &[]);
    audio[3] = 0;
    assert_eq!(parse_snd(&audio, false), Err("audio, not IQ"));
    assert_eq!(auth_cmd(""), "SET auth t=kiwi p=#");
    assert_eq!(
        tune_cmd(7_074_000.0, 5000),
        "SET mod=iq low_cut=-5000 high_cut=5000 freq=7074.000"
    );
    assert_eq!(
        agc_cmd(false, 40),
        "SET agc=0 hang=0 thresh=-100 slope=6 decay=1000 manGain=40"
    );
    assert!(refusal("badp", "0").is_none());
    assert!(refusal("badp", "1").unwrap().contains("password"));
}

#[test]
fn loopback_kiwi() {
    let l = TcpListener::bind("127.0.0.1:0").unwrap();
    let port = l.local_addr().unwrap().port();
    let (tx, rx) = std::sync::mpsc::channel();
    let server = std::thread::spawn(move || {
        let (mut s, _) = l.accept().unwrap();
        let path = testws::accept(&mut s);
        assert!(path.starts_with("/kiwi/") && path.ends_with("/SND"));
        let (_, auth) = testws::recv(&mut s).unwrap();
        assert_eq!(auth, b"SET auth t=kiwi p=se%20cret");
        testws::send(&mut s, 2, b"MSG audio_rate=12000 sample_rate=12001.135").unwrap();
        let (_, ar) = testws::recv(&mut s).unwrap();
        assert_eq!(ar, b"SET AR OK in=12000 out=44100");
        testws::send(&mut s, 2, b"MSG badp=0").unwrap();
        // the setup commands until the first keepalive
        let mut cmds = Vec::new();
        loop {
            let (_, c) = testws::recv(&mut s).unwrap();
            let c = String::from_utf8(c).unwrap();
            if c == "SET keepalive" {
                break;
            }
            cmds.push(c);
        }
        testws::send(&mut s, 2, &snd(1, &[(16384, 0), (0, 16384)])).unwrap();
        testws::send(&mut s, 2, &snd(3, &[(-16384, 0)])).unwrap();
        // the retune
        loop {
            let (_, c) = testws::recv(&mut s).unwrap();
            let c = String::from_utf8(c).unwrap();
            if c.starts_with("SET mod=iq") {
                cmds.push(c);
                break;
            }
        }
        tx.send(cmds).unwrap();
    });
    let mut k = KiwiSource::open(
        &Args::parse(&format!(
            "host=127.0.0.1:{port},password=se cret,freq=7.074M,gain=30"
        )),
        48e3,
    )
    .unwrap();
    assert!((k.sample_rate() - 12001.135).abs() < 1e-9);
    let mut got = Vec::new();
    let mut buf = vec![Complex32::default(); 16];
    let until = Instant::now() + Duration::from_secs(5);
    while got.len() < 3 && Instant::now() < until {
        let n = k.read(&mut buf).unwrap();
        got.extend_from_slice(&buf[..n]);
        std::thread::sleep(Duration::from_millis(2));
    }
    assert_eq!(
        got,
        vec![
            Complex32::new(0.5, 0.0),
            Complex32::new(0.0, 0.5),
            Complex32::new(-0.5, 0.0)
        ]
    );
    assert_eq!(k.reader.feed.lost.load(Ordering::Relaxed), 1);
    assert!((k.rssi_dbm() + 20.0).abs() < 1e-9);
    k.set_center_frequency(10e6).unwrap();
    let cmds = rx.recv_timeout(Duration::from_secs(5)).unwrap();
    assert!(cmds.contains(&"SET ident_user=RustyAirSDR".to_owned()));
    assert!(cmds.contains(&tune_cmd(7.074e6, 5000)));
    assert!(cmds.contains(&agc_cmd(false, 30)));
    assert_eq!(cmds.last().unwrap(), &tune_cmd(10e6, 5000));
    server.join().unwrap();
}

#[test]
fn busy_kiwi_is_an_error() {
    let l = TcpListener::bind("127.0.0.1:0").unwrap();
    let port = l.local_addr().unwrap().port();
    let server = std::thread::spawn(move || {
        let (mut s, _) = l.accept().unwrap();
        testws::accept(&mut s);
        let _ = testws::recv(&mut s);
        testws::send(&mut s, 2, b"MSG too_busy=4").unwrap();
    });
    let e = KiwiSource::open(&Args::parse(&format!("127.0.0.1:{port}")), 12e3)
        .err()
        .unwrap();
    assert!(e.to_string().contains("full"), "{e}");
    server.join().unwrap();
}
