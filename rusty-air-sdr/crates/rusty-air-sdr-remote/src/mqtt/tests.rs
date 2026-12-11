// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use rusty_air_sdr_core::ModeId;
use std::net::TcpListener;

#[test]
fn codec() {
    for v in [0u32, 127, 128, 16383, 16384, 268_435_455] {
        let mut o = Vec::new();
        put_var_int(&mut o, v);
        assert_eq!(get_var_int(&o), Ok(Some((v, o.len()))));
    }
    assert_eq!(get_var_int(&[0x80, 0x80]), Ok(None));
    assert_eq!(get_var_int(&[0x80, 0x80, 0x80, 0x80, 0x01]), Err(()));
    let o = ConnectOpts {
        client_id: "c".into(),
        user: "u".into(),
        password: "p".into(),
        keep_alive: 60,
        clean_session: true,
        will_topic: "w".into(),
        will_payload: "x".into(),
        will_retain: true,
    };
    let f = encode_connect(&o);
    let (p, n) = parse_packet(&f).unwrap().unwrap();
    assert_eq!((p.kind, n), (CONNECT, f.len()));
    assert_eq!(decode_connect(&p.body), Some(o));
    assert_eq!(parse_packet(&f[..f.len() - 1]), Ok(None));
    let pb = encode_publish("a/b", b"hi", 1, true, 7);
    let (p, _) = parse_packet(&pb).unwrap().unwrap();
    assert_eq!((p.kind, p.flags), (PUBLISH, 0b0011));
    assert_eq!(decode_publish(&p), Some(("a/b".into(), 7, b"hi".to_vec())));
    assert!(parse_packet(&[0xF0, 0]).is_err());
}

#[test]
fn topics() {
    assert_eq!(check_topic_template("rusty_air_sdr/{family}/{sub}/{ident}"), "");
    assert_eq!(check_topic_template("x/{field:mmsi}"), "");
    assert!(!check_topic_template("").is_empty());
    assert!(!check_topic_template("/x").is_empty());
    assert!(!check_topic_template("a/#").is_empty());
    assert!(check_topic_template("a/{nope}").contains("unknown"));
    assert!(check_topic_template("a/{mode").contains("without"));
    assert!(check_topic_template("a/}").contains("without"));
    let d = rusty_air_sdr_core::Decode::new(ModeId("ais"), "s").field("mmsi", "23/4 5#");
    let e = Event::from_decode(&d, 162.025e6);
    assert_eq!(
        expand_topic("rusty_air_sdr/{family}/{sub}/{ident}", &e),
        "rusty_air_sdr/ais/decode/23_4_5_"
    );
    assert_eq!(
        expand_topic("{freq_mhz}/{mode}/{field:none}", &e),
        "162.025/AIS/_"
    );
    let j: serde_json::Value = serde_json::from_str(&event_json(&e)).unwrap();
    assert_eq!(
        (j["source"].as_str(), j["fields"]["mmsi"].as_str()),
        (Some("RustyAirSDR"), Some("23/4 5#"))
    );
}

#[test]
fn publishes_to_a_fake_broker() {
    let l = TcpListener::bind("127.0.0.1:0").unwrap();
    let port = l.local_addr().unwrap().port();
    let broker = std::thread::spawn(move || {
        let (mut s, _) = l.accept().unwrap();
        s.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        let mut buf = Vec::new();
        let q = AtomicBool::new(false);
        let until = Instant::now() + Duration::from_secs(5);
        let c = read_packet(&mut s, &mut buf, until, &q).unwrap();
        let opts = decode_connect(&c.body).unwrap();
        s.write_all(&frame(CONNACK, 0, &[0, 0])).unwrap();
        let p = read_packet(&mut s, &mut buf, until, &q).unwrap();
        (opts, decode_publish(&p).unwrap())
    });
    let m = Mqtt::new();
    m.configure(&MqttConfig {
        on: true,
        broker: format!("127.0.0.1:{port}"),
        user: "me".into(),
        password: "pw".into(),
        ..MqttConfig::default()
    })
    .unwrap();
    let t = Instant::now();
    while !m.state().starts_with("connected") && t.elapsed() < Duration::from_secs(5) {
        std::thread::sleep(Duration::from_millis(10));
    }
    let d = rusty_air_sdr_core::Decode::new(ModeId("pocsag"), "hello").field("address", 1234);
    m.event(&Arc::new(Event::from_decode(&d, 153.35e6)), &d);
    let (opts, (topic, _, payload)) = broker.join().unwrap();
    assert_eq!((opts.user.as_str(), opts.password.as_str()), ("me", "pw"));
    assert!(opts.client_id.starts_with("rustyairsdr-"));
    assert_eq!(topic, "rustyairsdr/pocsag/decode/1234");
    let j: serde_json::Value = serde_json::from_slice(&payload).unwrap();
    assert_eq!(j["fields"]["summary"], "hello");
    assert!(
        m.configure(&MqttConfig {
            on: true,
            topic: "#".into(),
            ..MqttConfig::default()
        })
        .is_err()
    );
    m.configure(&MqttConfig::default()).unwrap();
    assert_eq!(m.state(), "off");
}
