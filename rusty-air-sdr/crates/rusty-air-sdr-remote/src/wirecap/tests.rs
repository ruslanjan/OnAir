// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use rusty_air_sdr_core::ModeId;
use std::io::Read;

/// Read a pcapng file back: (link types, packets (interface, time, bytes)).
#[allow(clippy::type_complexity)]
fn read_pcapng(b: &[u8]) -> (Vec<u32>, Vec<(u32, u64, Vec<u8>)>) {
    let u32le = |p: usize| u32::from_le_bytes([b[p], b[p + 1], b[p + 2], b[p + 3]]);
    let (mut links, mut pk) = (Vec::new(), Vec::new());
    let mut p = 0;
    while p + 12 <= b.len() {
        let (kind, len) = (u32le(p), u32le(p + 4) as usize);
        assert!(len >= 12 && len % 4 == 0 && p + len <= b.len());
        assert_eq!(u32le(p + len - 4) as usize, len, "trailing length");
        match kind {
            0x0A0D_0D0A => assert_eq!(u32le(p + 8), 0x1A2B_3C4D),
            1 => links.push(u32::from(u16::from_le_bytes([b[p + 8], b[p + 9]]))),
            6 => {
                let t = (u64::from(u32le(p + 12)) << 32) | u64::from(u32le(p + 16));
                let n = u32le(p + 20) as usize;
                pk.push((u32le(p + 8), t, b[p + 28..p + 28 + n].to_vec()));
            }
            _ => panic!("block {kind:x}"),
        }
        p += len;
    }
    assert_eq!(p, b.len());
    (links, pk)
}

#[test]
fn formats() {
    let h = pcap_file_header(147, 65535);
    assert_eq!(h.len(), 24);
    assert_eq!(&h[..4], &[0xD4, 0xC3, 0xB2, 0xA1]);
    let mut r = Vec::new();
    pcap_record(&mut r, 1_500_000, b"ab");
    assert_eq!(&r[..8], &[1, 0, 0, 0, 0x20, 0xA1, 0x07, 0]);
    let ip = udp_in_ipv4(10110, b"x", 10110);
    assert_eq!(ip.len(), 29);
    // the IPv4 header checksum sums to 0xFFFF
    let mut s: u32 = (0..20)
        .step_by(2)
        .map(|i| u32::from(ip[i]) << 8 | u32::from(ip[i + 1]))
        .sum();
    while s >> 16 != 0 {
        s = (s & 0xFFFF) + (s >> 16);
    }
    assert_eq!(s, 0xFFFF);
    assert_eq!(&ip[20..24], &[0x27, 0x7E, 0x27, 0x7E]);
    let rt = radiotap_80211(&[1, 2], 2412, -40.0);
    assert_eq!(&rt[..8], &[0, 0, 15, 0, 0x2A, 0, 0, 0]);
    assert_eq!(rt[8..14], [0, 0, 0x6C, 0x09, 0x80, 0]);
    assert_eq!(rt[14], (-40i8) as u8);
    let lt = lora_tap(&[9], 868.1e6, 125e3, 7, 9.5, 0x34);
    assert_eq!(lt.len(), 16);
    assert_eq!((lt[8], lt[9], lt[13], lt[14]), (1, 7, 38, 0x34));
    assert_eq!(zwave_user(&[5], 2), [1, 5]);
    let g = gsmtap(2, 1, &[7], 10, 3, 5, -50, 10);
    assert_eq!(&g[..4], &[2, 4, 2, 3]);
    assert_eq!(g.len(), 17);
    let mut f = pcapng_section_header("RustyAirSDR");
    f.extend(pcapng_interface(147, "a", "b", SNAPLEN));
    f.extend(pcapng_packet(0, 0x1_0000_0002, &[1, 2, 3]));
    let (l, p) = read_pcapng(&f);
    assert_eq!(l, [147]);
    assert_eq!(p, [(0, 0x1_0000_0002, vec![1, 2, 3])]);
}

#[test]
fn packets_of_decodes() {
    let ev = |d: Decode| Event::from_decode(&d, 162e6);
    let a = ev(Decode::new(ModeId("ais"), "x")
        .field("nmea", "!A")
        .field("nmea", "!B"));
    let p = packets_of(&a);
    assert_eq!(p.len(), 2);
    assert_eq!(&p[1][28..], b"!B\r\n");
    let m = ev(Decode::new(ModeId("adsb"), "x").field("hex", "8D4840D6202CC371C32CE0576098"));
    assert_eq!(packets_of(&m)[0].len(), 14);
    assert!(packets_of(&ev(Decode::new(ModeId("adsb"), "x").field("hex", "00"))).is_empty());
    let g = ev(Decode::new(ModeId("pocsag"), "x"));
    assert!(packets_of(&g).is_empty());
    let x = ev(Decode::new(ModeId("wisun"), "x").field("hex", "01 02"));
    assert_eq!(packets_of(&x), [vec![1, 2]]);
    assert_eq!(link_type("wisun"), 230);
    assert_eq!(link_type("mystery"), LINK_USER2);
}

#[test]
fn files_and_live() {
    let dir = std::env::temp_dir().join(format!("rusty-air-sdr-wire-{}", std::process::id()));
    let w = WireCap::new();
    let cfg = WireConfig {
        modes: ["adsb".to_owned()].into(),
        folder: dir.clone(),
        live_port: 0,
        ..WireConfig::default()
    };
    w.configure(&cfg).unwrap();
    let port = w.live_port().unwrap();
    // a mode that is off
    let mut c = std::net::TcpStream::connect(("127.0.0.1", port)).unwrap();
    c.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
    c.write_all(b"RUSTYAIRSDR-WIRE 1 ais\n").unwrap();
    let mut s = String::new();
    c.read_to_string(&mut s).unwrap();
    assert_eq!(s, "OFF\n");
    let mut c = std::net::TcpStream::connect(("127.0.0.1", port)).unwrap();
    c.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
    c.write_all(b"RUSTYAIRSDR-WIRE 1 adsb\n").unwrap();
    let mut ok = [0u8; 7];
    c.read_exact(&mut ok).unwrap();
    assert_eq!(&ok, b"OK 147\n");
    std::thread::sleep(Duration::from_millis(100));
    let d = Decode::new(ModeId("adsb"), "x").field("hex", "8D4840D6202CC371C32CE0576098");
    let e = Arc::new(Event::from_decode(&d, 1090e6));
    for _ in 0..3 {
        w.event(&e, &d);
    }
    w.event(
        &Arc::new(Event::from_decode(
            &Decode::new(ModeId("ais"), "x").field("nmea", "!x"),
            0.0,
        )),
        &d,
    );
    let mut rec = [0u8; 16 + 14];
    c.read_exact(&mut rec).unwrap();
    assert_eq!(u32::from_le_bytes([rec[8], rec[9], rec[10], rec[11]]), 14);
    assert_eq!(rec[16], 0x8D);
    let t = std::time::Instant::now();
    while w.packets() < 3 && t.elapsed() < Duration::from_secs(3) {
        std::thread::sleep(Duration::from_millis(10));
    }
    w.stop();
    let files = w.files();
    assert_eq!(files.len(), 1);
    assert!(
        files[0]
            .1
            .file_name()
            .unwrap()
            .to_str()
            .unwrap()
            .starts_with("adsb-")
    );
    let b = std::fs::read(&files[0].1).unwrap();
    let (links, pk) = read_pcapng(&b);
    assert_eq!(links, [147]);
    assert_eq!(pk.len(), 3);
    assert_eq!(pk[0].2[..4], [0x8D, 0x48, 0x40, 0xD6]);
    assert!(w.live_port().is_none());
    let _ = std::fs::remove_dir_all(&dir);
}
