// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use rusty_air_sdr_core::Source;
use std::io::Read;

fn tmp(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("rusty-air-sdr-tx-test-{}", std::process::id()));
    std::fs::create_dir_all(&d).unwrap();
    d.join(name)
}

fn ramp(n: usize) -> Vec<Complex32> {
    (0..n)
        .map(|i| Complex32::new((i as f32 / n as f32) - 0.5, 0.25))
        .collect()
}

#[test]
fn paths() {
    let d = std::env::temp_dir();
    let p = file_path(&d, "x", FileFormat::SigmfCf32);
    assert_eq!(p, d.join("x.sigmf-data"));
    assert_eq!(
        file_path(Path::new("/a/b.sigmf-meta"), "x", FileFormat::SigmfCi16),
        PathBuf::from("/a/b.sigmf-data")
    );
    assert_eq!(
        file_path(Path::new("/a/b.wav"), "x", FileFormat::WavIq16),
        PathBuf::from("/a/b.wav")
    );
    assert_eq!(
        file_path(Path::new("/a/b"), "x", FileFormat::RawCf32),
        PathBuf::from("/a/b.cf32")
    );
    assert!(file_base_name("p/q", 145.5e6, 48e3).starts_with("rusty_air_sdr_tx_p_q_145.500MHz_48000sps_"));
}

#[test]
fn each_file_format_reads_back() {
    let x = ramp(5000);
    for f in FileFormat::ALL {
        let p = tmp(&format!("fmt{}{}", f as u8, f.extension()));
        let mut s = IqFileSink::create(&p, f, 250_000.0, 145.5e6, "test", false).unwrap();
        assert_eq!(s.write(&x).unwrap(), 5000);
        s.finish().unwrap();
        let opts = rusty_air_sdr_source::FileOptions {
            rate: Some(250_000.0),
            ..Default::default()
        };
        let mut src = rusty_air_sdr_source::IqFileSource::open(&p, &opts).unwrap();
        assert_eq!(src.sample_rate(), 250_000.0, "{f:?}");
        if f != FileFormat::RawCf32 {
            assert_eq!(src.center_frequency(), 145.5e6, "{f:?}");
        }
        let mut back = vec![Complex32::default(); 6000];
        let mut got = 0;
        while got < 6000 {
            match src.read(&mut back[got..]) {
                Ok(0) | Err(_) => break,
                Ok(n) => got += n,
            }
        }
        assert_eq!(got, 5000, "{f:?}");
        let tol = if f == FileFormat::SigmfCi8 {
            0.01
        } else {
            1e-4
        };
        for (a, b) in x.iter().zip(&back) {
            assert!((a - b).norm() < tol, "{f:?} {a} {b}");
        }
        if f.is_sigmf() {
            let m = std::fs::read_to_string(s.meta_path().unwrap()).unwrap();
            assert!(m.contains("core:sample_rate") && m.contains("145500000"));
        }
    }
}

#[test]
fn bad_file_settings() {
    assert!(IqFileSink::create(Path::new(""), FileFormat::RawCf32, 1e3, 0.0, "", false).is_err());
    assert!(
        IqFileSink::create(
            &tmp("r.cf32"),
            FileFormat::RawCf32,
            f64::NAN,
            0.0,
            "",
            false
        )
        .is_err()
    );
}

#[test]
fn packet_header() {
    let mut v = Vec::new();
    iq_packet(&ramp(3), 7, 2e6, 5.8e9, &mut v);
    assert_eq!(v.len(), 36 + 24);
    assert_eq!(
        parse_iq_packet_header(&v),
        Some((60, 7, 2_000_000, 5_800_000_000))
    );
    assert_eq!(&v[32..36], &32u32.to_le_bytes());
    assert_eq!(f32::from_le_bytes([v[36], v[37], v[38], v[39]]), -0.5);
}

#[test]
fn udp_loopback() {
    let rx = UdpSocket::bind("127.0.0.1:0").unwrap();
    rx.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
    let addr = rx.local_addr().unwrap().to_string();
    let mut s = NetSink::open(NetMode::Udp, &addr, 1e6, 100e6).unwrap();
    s.write(&ramp(2500)).unwrap();
    let mut buf = vec![0u8; 9000];
    let mut seqs = Vec::new();
    let mut pairs = 0;
    for _ in 0..3 {
        let n = rx.recv(&mut buf).unwrap();
        let (size, seq, rate, c) = parse_iq_packet_header(&buf[..n]).unwrap();
        assert_eq!((size as usize, rate, c), (n, 1_000_000, 100_000_000));
        seqs.push(seq);
        pairs += (n - 36) / 8;
    }
    assert_eq!(seqs, vec![0, 1, 2]);
    assert_eq!(pairs, 2500);
}

#[test]
fn tcp_loopback() {
    let mut s = NetSink::open(NetMode::Tcp, "127.0.0.1:0", 1e6, 100e6).unwrap();
    let a = s.local_addr().unwrap();
    let mut c = TcpStream::connect(a).unwrap();
    c.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
    // the client is taken at the next write
    s.write(&ramp(10)).unwrap();
    s.write(&ramp(20)).unwrap();
    s.finish().unwrap();
    let mut h = [0u8; 36];
    c.read_exact(&mut h).unwrap();
    let (size, _, rate, _) = parse_iq_packet_header(&h).unwrap();
    assert_eq!(rate, 1_000_000);
    assert!(size == 36 + 80 || size == 36 + 160);
    assert_eq!(s.counters.samples.load(Ordering::Relaxed), 30);
}

#[test]
fn dummy_load_paces() {
    let mut d = DummyLoad::new(100_000.0, true);
    let t = Instant::now();
    for _ in 0..10 {
        d.write(&ramp(2000)).unwrap();
    }
    let e = t.elapsed().as_secs_f64();
    assert!(e > 0.15 && e < 1.0, "{e}");
    assert_eq!(d.counters.samples.load(Ordering::Relaxed), 20_000);
}
