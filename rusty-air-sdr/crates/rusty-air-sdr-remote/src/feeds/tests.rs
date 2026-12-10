// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use rusty_air_sdr_core::ModeId;

fn ev(d: Decode) -> Arc<Event> {
    Arc::new(Event::from_decode(&d, 1090e6))
}

fn recv_n(s: &mut TcpStream, n: usize) -> Vec<u8> {
    let mut o = vec![0u8; n];
    s.read_exact(&mut o).unwrap();
    o
}

fn udp_listen() -> (UdpSocket, String) {
    let u = UdpSocket::bind("127.0.0.1:0").unwrap();
    u.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
    let a = u.local_addr().unwrap().to_string();
    (u, a)
}

fn wait(f: impl Fn() -> bool) -> bool {
    let t = Instant::now();
    while t.elapsed() < Duration::from_secs(3) {
        if f() {
            return true;
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    false
}

#[test]
fn loopback_feeds() {
    let (ais_rx, ais_to) = udp_listen();
    let (acars_rx, acars_to) = udp_listen();
    let (gnss_rx, gnss_to) = udp_listen();
    let (lora_rx, lora_to) = udp_listen();
    let cfg = FeedConfig {
        sbs: true,
        beast: true,
        kiss: true,
        ais: true,
        acars: true,
        gnss: true,
        lora: true,
        aprs_is: true, // no call sign: stays idle
        sbs_port: 0,
        beast_port: 0,
        kiss_port: 0,
        ais_to,
        acars_to,
        gnss_to,
        lora_to,
        ..FeedConfig::default()
    };
    let f = Feeds::new();
    f.configure(&cfg);
    assert_eq!(f.status(FeedId::AprsIs).state, "needs a callsign");
    assert!(!f.status(FeedId::Ble).active);
    let conn = |id| {
        let s = TcpStream::connect(("127.0.0.1", f.port(id).unwrap())).unwrap();
        s.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
        s
    };
    let (mut sbs, mut beast, mut kiss) =
        (conn(FeedId::Sbs), conn(FeedId::Beast), conn(FeedId::Kiss));
    assert!(wait(
        || f.status(FeedId::Sbs).clients == 1 && f.status(FeedId::Kiss).clients == 1
    ));
    std::thread::sleep(Duration::from_millis(50));

    let adsb = Decode::new(ModeId("adsb"), "KLM1023")
        .field("icao", "4840D6")
        .field("df", 17)
        .field("tc", 4)
        .field("callsign", "KLM1023")
        .field("hex", "8D4840D6202CC371C32CE0576098");
    f.event(&ev(adsb.clone()), &adsb);
    let mut line = Vec::new();
    while !line.ends_with(b"\r\n") {
        line.extend(recv_n(&mut sbs, 1));
    }
    let line = String::from_utf8(line).unwrap();
    assert!(
        line.starts_with("MSG,1,1,1,4840D6,") && line.contains(",KLM1023,"),
        "{line}"
    );
    // The time stamp can hold an escaped 0x1A: read and undo the escapes.
    let mut be = recv_n(&mut beast, 2);
    assert_eq!((be[0], be[1]), (0x1A, b'3'));
    be.clear();
    while be.len() < 6 + 1 + 14 {
        let b = recv_n(&mut beast, 1)[0];
        if b == 0x1A {
            assert_eq!(recv_n(&mut beast, 1)[0], 0x1A);
        }
        be.push(b);
    }
    assert_eq!(be[6], 0x80);
    assert_eq!(be[7], 0x8D);

    let aprs = Decode::new(ModeId("aprs"), "N0CALL>APRS:>hi")
        .field("from", "N0CALL")
        .field("to", "APRS")
        .field("path", "")
        .field("frame", "UI");
    f.event(&ev(aprs.clone()), &aprs);
    let k = recv_n(&mut kiss, 22);
    assert_eq!((k[0], k[1], k[21]), (0xC0, 0, 0xC0));
    assert_eq!(&k[2..9], &[0x82, 0xA0, 0xA4, 0xA6, 0x40, 0x40, 0xE0]);

    let s = "!AIVDM,1,1,,B,177KQJ5000G?tO`K>RA1wUbN0TKH,0*5C";
    let ais = Decode::new(ModeId("ais"), "x").field("nmea", s);
    f.event(&ev(ais.clone()), &ais);
    let mut b = [0u8; 2048];
    let n = ais_rx.recv(&mut b).unwrap();
    assert_eq!(&b[..n], format!("{s}\r\n").as_bytes());

    let ac = Decode::new(ModeId("acars"), "x")
        .field("label", "H1")
        .field("reg", "N1");
    f.event(&ev(ac.clone()), &ac);
    let n = acars_rx.recv(&mut b).unwrap();
    assert!(String::from_utf8_lossy(&b[..n]).contains("\"label\":\"H1\""));

    let g = Decode::new(ModeId("gnss"), "fix")
        .at(1.0, 2.0)
        .field("sats", 4);
    f.event(&ev(g.clone()), &g);
    let n = gnss_rx.recv(&mut b).unwrap();
    let t = String::from_utf8_lossy(&b[..n]);
    assert!(t.starts_with("$GPRMC,") && t.contains("$GPGGA,"), "{t}");

    let l = Decode::new(ModeId("meshtastic"), "x")
        .field("hex", "AB CD")
        .field("from", "!1");
    f.event(&ev(l.clone()), &l);
    let n = lora_rx.recv(&mut b).unwrap();
    let v: serde_json::Value = serde_json::from_slice(&b[..n]).unwrap();
    assert_eq!(
        (v["type"].as_str(), v["hex"].as_str()),
        (Some("meshtastic"), Some("AB CD"))
    );

    // a client that goes away is dropped from the count
    drop(sbs);
    assert!(wait(|| f.status(FeedId::Sbs).clients == 0));
    assert!(f.status(FeedId::Sbs).sent >= 1);
    f.configure(&FeedConfig::default());
    assert_eq!(f.status(FeedId::Sbs).state, "off");
    assert!(f.port(FeedId::Sbs).is_none());
}

#[test]
fn parts_of_decodes() {
    let d = Decode::new(ModeId("adsb"), "x")
        .field("icao", "~40621D")
        .field("df", 17)
        .field("tc", 11)
        .field("altitude_ft", 38000)
        .at(52.2572, 3.91937);
    let m = mode_s_of(&Event::from_decode(&d, 0.0)).unwrap();
    assert!(m.non_icao && m.icao == 0x40621D && m.altitude_ft == Some(38000));
    assert_eq!(m.position, Some((52.2572, 3.91937)));
    assert!(mode_s_of(&Event::from_decode(&Decode::new(ModeId("adsb"), "x"), 0.0)).is_none());
    let a = Decode::new(ModeId("aprs"), "N0CALL>APRS,WIDE1-1:!x:y")
        .field("from", "N0CALL")
        .field("to", "APRS")
        .field("path", "WIDE1-1")
        .field("frame", "UI");
    let (_, _, p, info, ui) = aprs_of(&Event::from_decode(&a, 0.0)).unwrap();
    assert_eq!((p.as_str(), info.as_str(), ui), ("WIDE1-1", "!x:y", true));
}
