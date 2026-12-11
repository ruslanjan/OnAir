// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::proto::{encode_record, tests::sample, wrap_block};
use super::rx::{AsterixRx, Input, RATE, demo_block};
use crate::common::testutil::{bad_input, feed};
use rusty_air_sdr_core::{Complex32, Receiver, RxOutput};

fn field<'a>(d: &'a rusty_air_sdr_core::Decode, k: &str) -> Option<&'a str> {
    d.fields.iter().find(|f| f.0 == k).map(|f| f.1.as_str())
}

#[test]
fn demo_traffic_on_the_sample_clock() {
    let mut rx = AsterixRx::new();
    rx.set_param("demo", "yes").unwrap();
    rx.set_param("origin", "54.687, 25.28").unwrap();
    let x = vec![Complex32::default(); (RATE * 3.5) as usize];
    let mut out = RxOutput::default();
    rx.process(&x, &mut out);
    // a block of each source at 0, 1, 2 and 3 s: 5 + 6 + 5 records each
    assert_eq!(out.decodes.len(), 4 * 16);
    // every record has a position: the radar ones from the origin
    assert!(out.decodes.iter().all(|d| d.position.is_some()));
    let radar = out
        .decodes
        .iter()
        .find(|d| field(d, "callsign") == Some("RYR58NK"))
        .unwrap();
    let (la, lo) = radar.position.unwrap();
    // 45 NM at 100 degrees, FL240 taken out of the slant range
    assert!(
        (la - 54.56).abs() < 0.05 && (lo - 26.53).abs() < 0.1,
        "{la} {lo}"
    );
    let t = out
        .tables
        .iter()
        .find(|t| t.key == "asterix_tracks")
        .unwrap();
    assert_eq!(t.rows.len(), 16);
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let mk = || {
        let mut rx = AsterixRx::new();
        rx.set_param("demo", "on").unwrap();
        rx
    };
    let x = vec![Complex32::default(); (RATE * 2.2) as usize];
    let a = feed(&mut mk(), &x, 4096);
    assert_eq!(a.len(), 48);
    assert_eq!(a, feed(&mut mk(), &x, 37));
    assert_eq!(a, feed(&mut mk(), &x, 1));
}

#[test]
fn file_of_blocks_and_pcap() {
    let dir = std::env::temp_dir().join(format!("rusty-air-sdr-asterix-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    // data blocks: 300 blocks of the demo, fed in bounded steps
    let mut raw = Vec::new();
    for i in 0..100 {
        for s in 0..3 {
            raw.extend_from_slice(&demo_block(s, i as f64, 54.0, 25.0));
        }
    }
    let p = dir.join("blocks.ast");
    std::fs::write(&p, &raw).unwrap();
    let mut rx = AsterixRx::new();
    rx.set_param("file", p.to_str().unwrap()).unwrap();
    let mut n = 0;
    let mut calls = 0;
    for _ in 0..20 {
        let mut out = RxOutput::default();
        rx.process(&[Complex32::default(); 10], &mut out);
        assert!(out.decodes.len() <= 520);
        n += out.decodes.len();
        calls += 1;
        if n >= 1600 {
            break;
        }
    }
    assert_eq!(n, 1600);
    assert!(calls >= 4);
    assert!(
        rx.set_param("file", dir.join("missing").to_str().unwrap())
            .is_err()
    );
    std::fs::write(dir.join("junk"), b"hello world").unwrap();
    assert!(
        rx.set_param("file", dir.join("junk").to_str().unwrap())
            .is_err()
    );
    std::fs::remove_dir_all(&dir).ok();
}

#[test]
fn udp_on_this_computer() {
    let mut rx = AsterixRx::new();
    // a free port: bind, note it, let it go
    let port = std::net::UdpSocket::bind("127.0.0.1:0")
        .unwrap()
        .local_addr()
        .unwrap()
        .port();
    rx.set_param("udp_port", &port.to_string()).unwrap();
    let tx = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
    let b = wrap_block(21, &[encode_record(&sample(21))]);
    for _ in 0..3 {
        tx.send_to(&b, ("127.0.0.1", port)).unwrap();
    }
    let mut got = Vec::new();
    for _ in 0..200 {
        let mut out = RxOutput::default();
        rx.process(&[Complex32::default(); 48], &mut out);
        got.extend(out.decodes);
        if got.len() >= 3 {
            break;
        }
        std::thread::sleep(std::time::Duration::from_millis(5));
    }
    assert_eq!(got.len(), 3);
    assert_eq!(field(&got[0], "input"), Some("udp"));
    assert_eq!(field(&got[0], "callsign"), Some("RYR58NK"));
    assert!(got[0].position.is_some());
    rx.set_param("udp_port", "0").unwrap();
    assert!(rx.set_param("udp_group", "10.0.0.1").is_err());
}

#[test]
fn ingest_counts_and_bad_input() {
    let mut rx = AsterixRx::new();
    let mut out = RxOutput::default();
    rx.ingest(&[48, 0, 2, 0xFF], Input::Direct, &mut out);
    rx.ingest(&[], Input::Direct, &mut out);
    let mut junk = vec![62u8, 0, 40];
    junk.extend((0..37).map(|i| (i * 37 % 256) as u8));
    rx.ingest(&junk, Input::Direct, &mut out);
    assert!(rx.status().text.contains("bad blocks"));
    bad_input(&mut rx);
    assert!(rx.set_param("origin", "91, 0").is_err());
    assert!(rx.set_param("udp_port", "70000").is_err());
}
