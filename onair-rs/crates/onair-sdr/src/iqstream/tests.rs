// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use std::io::Write;
use std::net::TcpListener;

fn packet(seq: u32, bits: u32, center: u64, payload: &[u8]) -> Vec<u8> {
    let extra = if bits == 8 { 4 } else { 0 };
    let size = (HEADER + extra + payload.len()) as u32;
    let mut p = Vec::new();
    p.extend_from_slice(&size.to_le_bytes());
    p.extend_from_slice(&seq.to_le_bytes());
    p.extend_from_slice(&48_000u32.to_le_bytes());
    p.extend_from_slice(&40_000u32.to_le_bytes());
    p.extend_from_slice(&(center as u32).to_le_bytes());
    p.extend_from_slice(&123u64.to_le_bytes());
    p.extend_from_slice(&(((center >> 32) as u32) << 16).to_le_bytes());
    p.extend_from_slice(&bits.to_le_bytes());
    if bits == 8 {
        p.extend_from_slice(&64f32.to_le_bytes());
    }
    p.extend_from_slice(payload);
    p
}

#[test]
fn header_and_types() {
    let p = packet(5, 16, 5_000_000_000, &[0, 0x38, 0, 0xb8]);
    let h = decode_header(&p).unwrap();
    assert_eq!(
        (h.seq, h.rate, h.center, h.samples, h.time_ns),
        (5, 48_000, 5e9, 1, 123)
    );
    let mut v = Vec::new();
    samples(&h, &p, &mut v);
    assert_eq!(v, vec![Complex32::new(0.5, -0.5)]);
    let p = packet(1, 8, 1, &[32, 0xe0]);
    let h = decode_header(&p).unwrap();
    v.clear();
    samples(&h, &p, &mut v);
    assert_eq!(v, vec![Complex32::new(0.5, -0.5)]);
    assert!(decode_header(&packet(1, 12, 1, &[])).is_none());
    assert!(decode_header(&packet(1, 32, 1, &[0; 5])).is_none());
    assert_eq!(half(0x3c00), 1.0);
    assert_eq!(half(0x7c00), 0.0);
    assert_eq!(half(0x0001), 2f32.powi(-24));
    v.clear();
    RawType::Cs16Be.convert(&[0x40, 0, 0xc0, 0, 9], &mut v);
    assert_eq!(v, vec![Complex32::new(0.5, -0.5)]);
    assert_eq!(RawType::parse("cf32be"), Some(RawType::Cf32Be));
}

#[test]
fn tcp_stream_with_header() {
    let l = TcpListener::bind("127.0.0.1:0").unwrap();
    let port = l.local_addr().unwrap().port();
    let t = std::thread::spawn(move || {
        let (mut s, _) = l.accept().unwrap();
        s.write_all(&packet(1, 16, 100_000_000, &[0, 0x38, 0, 0xb8]))
            .unwrap();
        s.write_all(&packet(3, 16, 100_000_000, &[0, 0x3c, 0, 0]))
            .unwrap();
        std::thread::sleep(Duration::from_millis(500));
    });
    let mut src = IqStreamSource::open(&Args::parse(&format!("127.0.0.1:{port}")), 1e6).unwrap();
    assert_eq!(src.sample_rate(), 48e3);
    assert_eq!(src.center_frequency(), 100e6);
    assert_eq!(src.set_center_frequency(1.0).unwrap(), 100e6);
    let mut buf = [Complex32::default(); 4];
    let mut got = Vec::new();
    let until = Instant::now() + Duration::from_secs(5);
    while got.len() < 2 && Instant::now() < until {
        let n = src.read(&mut buf).unwrap();
        got.extend_from_slice(&buf[..n]);
    }
    assert_eq!(
        got,
        vec![Complex32::new(0.5, -0.5), Complex32::new(1.0, 0.0)]
    );
    assert_eq!(src.lost_samples(), 1);
    drop(src);
    t.join().unwrap();
}

#[test]
fn udp_raw_and_header() {
    let probe = UdpSocket::bind("127.0.0.1:0").unwrap();
    let port = probe.local_addr().unwrap().port();
    drop(probe);
    let mut src = IqStreamSource::open(
        &Args::parse(&format!(
            "host=udp:127.0.0.1:{port},raw=cs8,rate=250k,freq=433.92M"
        )),
        1e6,
    )
    .unwrap();
    assert_eq!(src.sample_rate(), 250e3);
    assert_eq!(src.set_center_frequency(434e6).unwrap(), 434e6);
    let tx = UdpSocket::bind("127.0.0.1:0").unwrap();
    tx.send_to(&[64, 192, 0], ("127.0.0.1", port)).unwrap();
    let mut buf = [Complex32::default(); 4];
    let until = Instant::now() + Duration::from_secs(5);
    let mut n = 0;
    while n == 0 && Instant::now() < until {
        n = src.read(&mut buf).unwrap();
        std::thread::sleep(Duration::from_millis(2));
    }
    assert_eq!(&buf[..n], &[Complex32::new(0.5, -0.5)]);
    drop(src);
    // with a header: the first packet sets rate and frequency
    let probe = UdpSocket::bind("127.0.0.1:0").unwrap();
    let port = probe.local_addr().unwrap().port();
    drop(probe);
    let sender = std::thread::spawn(move || {
        let tx = UdpSocket::bind("127.0.0.1:0").unwrap();
        for k in 0..20 {
            let _ = tx.send_to(
                &packet(
                    k,
                    32,
                    7_000_000,
                    &[1f32.to_le_bytes(), 0f32.to_le_bytes()].concat(),
                ),
                ("127.0.0.1", port),
            );
            std::thread::sleep(Duration::from_millis(20));
        }
    });
    let src =
        IqStreamSource::open(&Args::parse(&format!("host=127.0.0.1:{port},udp=on")), 1e6).unwrap();
    assert_eq!((src.sample_rate(), src.center_frequency()), (48e3, 7e6));
    sender.join().unwrap();
    assert!(IqStreamSource::open(&Args::parse("host=x:1,raw=cs8"), 1e6).is_err());
    assert!(IqStreamSource::open(&Args::parse("host=x:1,raw=zz,rate=1M"), 1e6).is_err());
}
