// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use std::io::{Read, Write};
use std::net::TcpListener;
use std::time::Instant;

fn msg(ty: u32, seq: u32, body: &[u8]) -> Vec<u8> {
    let mut m = Vec::new();
    m.extend_from_slice(&spy::PROTOCOL_VERSION.to_le_bytes());
    m.extend_from_slice(&ty.to_le_bytes());
    m.extend_from_slice(&STREAM_IQ.to_le_bytes());
    m.extend_from_slice(&seq.to_le_bytes());
    m.extend_from_slice(&(body.len() as u32).to_le_bytes());
    m.extend_from_slice(body);
    m
}

fn words(v: &[u32]) -> Vec<u8> {
    v.iter().flat_map(|w| w.to_le_bytes()).collect()
}

/// Reads one command: (type, body).
fn command(s: &mut TcpStream) -> std::io::Result<(u32, Vec<u8>)> {
    let mut h = [0u8; 8];
    s.read_exact(&mut h)?;
    let ty = u32::from_le_bytes([h[0], h[1], h[2], h[3]]);
    let n = u32::from_le_bytes([h[4], h[5], h[6], h[7]]) as usize;
    let mut b = vec![0u8; n];
    s.read_exact(&mut b)?;
    Ok((ty, b))
}

/// One fake server session: handshake, collect the settings until
/// streaming is on, send `blocks` IQ messages (uint8), then close.
fn serve(s: &mut TcpStream, blocks: &[Vec<u8>], settings: &mut Vec<(u32, u32)>) {
    let (ty, body) = command(s).unwrap();
    assert_eq!(ty, spy::CMD_HELLO);
    assert_eq!(&body[4..], b"RustyAirSDR");
    // Airspy, serial, 10 Msps, bw, 9 stages, gain stages, 21, 24 MHz .. 1.8 GHz, res, min dec 0, no forced format
    s.write_all(&msg(
        MSG_DEVICE_INFO,
        0,
        &words(&[
            1,
            0xabcd,
            10_000_000,
            9_000_000,
            9,
            1,
            21,
            24_000_000,
            1_800_000_000,
            32,
            0,
            0,
        ]),
    ))
    .unwrap();
    s.write_all(&msg(
        MSG_CLIENT_SYNC,
        0,
        &words(&[
            1,
            10,
            100_000_000,
            100_000_000,
            0,
            24_000_000,
            1_800_000_000,
            0,
            0,
        ]),
    ))
    .unwrap();
    loop {
        let (ty, b) = command(s).unwrap();
        assert_eq!(ty, spy::CMD_SET_SETTING);
        let id = u32::from_le_bytes([b[0], b[1], b[2], b[3]]);
        let v = u32::from_le_bytes([b[4], b[5], b[6], b[7]]);
        settings.push((id, v));
        if id == setting::STREAMING_ENABLED {
            break;
        }
    }
    for (k, blk) in blocks.iter().enumerate() {
        // sequence numbers skip one between the 2nd and 3rd message
        let seq = if k >= 2 { k as u32 + 1 } else { k as u32 };
        s.write_all(&msg(MSG_IQ_UINT8, seq, blk)).unwrap();
    }
}

#[test]
fn rates_and_conversion() {
    let mut i = SpyInfo::default();
    i.parse_device_info(&words(&[3, 1, 2_400_000, 0, 6, 0, 28, 0, 0, 0, 0, 0]));
    assert_eq!(i.rates().len(), 6);
    assert_eq!(i.decimation_for(1e6), (1, 1.2e6));
    assert_eq!(i.decimation_for(5e6), (0, 2.4e6));
    assert_eq!(i.decimation_for(1.0), (5, 75_000.0));
    let mut v = Vec::new();
    convert(MSG_IQ_UINT8, &[255, 0, 128], 1.0, &mut v);
    assert_eq!(v, vec![Complex32::new(127.0 / 128.0, -1.0)]);
    v.clear();
    convert(MSG_IQ_INT16, &[0, 0x40, 0, 0xc0], 0.5, &mut v);
    assert_eq!(v, vec![Complex32::new(0.25, -0.25)]);
    v.clear();
    convert(
        MSG_IQ_FLOAT,
        &[1f32.to_le_bytes(), 2f32.to_le_bytes()].concat(),
        1.0,
        &mut v,
    );
    assert_eq!(v, vec![Complex32::new(1.0, 2.0)]);
}

#[test]
fn loopback_server_stream_retune_and_reconnect() {
    let l = TcpListener::bind("127.0.0.1:0").unwrap();
    let port = l.local_addr().unwrap().port();
    let (set_tx, set_rx) = std::sync::mpsc::channel();
    let server = std::thread::spawn(move || {
        // first session: three blocks (one lost in between), a retune, then the connection drops
        let (mut s, _) = l.accept().unwrap();
        let mut st = Vec::new();
        serve(
            &mut s,
            &[vec![128, 128, 255, 0], vec![0, 255], vec![128, 0]],
            &mut st,
        );
        // the retune arrives on the open connection
        let (_, b) = command(&mut s).unwrap();
        st.push((
            u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
            u32::from_le_bytes([b[4], b[5], b[6], b[7]]),
        ));
        set_tx.send(st).unwrap();
        drop(s);
        // second session after the reconnect
        let (mut s, _) = l.accept().unwrap();
        let mut st = Vec::new();
        serve(&mut s, &[vec![255, 255]], &mut st);
        set_tx.send(st).unwrap();
        std::thread::sleep(Duration::from_millis(300));
    });
    let args = Args::parse(&format!("host=127.0.0.1:{port},gain=12,freq=433.92M"));
    let mut src = SpyServerSource::open(&args, 2e6).unwrap();
    assert_eq!(src.sample_rate(), 2.5e6);
    assert!(
        src.describe().contains("Airspy 0000ABCD"),
        "{}",
        src.describe()
    );
    let mut got = Vec::new();
    let mut buf = vec![Complex32::default(); 64];
    let until = Instant::now() + Duration::from_secs(5);
    while got.len() < 4 && Instant::now() < until {
        let n = src.read(&mut buf).unwrap();
        got.extend_from_slice(&buf[..n]);
        std::thread::sleep(Duration::from_millis(2));
    }
    assert_eq!(got.len(), 4);
    assert_eq!(got[1], Complex32::new(127.0 / 128.0, -1.0));
    assert_eq!(src.lost_messages(), 1);
    src.set_center_frequency(137.5e6).unwrap();
    let st = set_rx.recv_timeout(Duration::from_secs(5)).unwrap();
    assert!(st.contains(&(setting::STREAMING_MODE, STREAM_IQ)));
    assert!(st.contains(&(setting::IQ_FORMAT, FMT_UINT8)));
    assert!(st.contains(&(setting::IQ_DECIMATION, 2)));
    assert!(st.contains(&(setting::IQ_FREQUENCY, 433_920_000)));
    assert!(st.contains(&(setting::GAIN, 12)));
    assert_eq!(st.last(), Some(&(setting::IQ_FREQUENCY, 137_500_000)));
    // after the drop the client connects again with the new frequency
    let st = set_rx.recv_timeout(Duration::from_secs(10)).unwrap();
    assert!(st.contains(&(setting::IQ_FREQUENCY, 137_500_000)));
    let until = Instant::now() + Duration::from_secs(5);
    let mut more = Vec::new();
    while more.is_empty() && Instant::now() < until {
        let n = src.read(&mut buf).unwrap();
        more.extend_from_slice(&buf[..n]);
        std::thread::sleep(Duration::from_millis(2));
    }
    assert_eq!(more, vec![Complex32::new(127.0 / 128.0, 127.0 / 128.0)]);
    drop(src);
    server.join().unwrap();
}

#[test]
fn wrong_server_is_an_error() {
    let l = TcpListener::bind("127.0.0.1:0").unwrap();
    let port = l.local_addr().unwrap().port();
    let t = std::thread::spawn(move || {
        let (mut s, _) = l.accept().unwrap();
        let _ = s.write_all(b"HTTP/1.1 400 Bad Request\r\n\r\n");
    });
    let e = SpyServerSource::open(&Args::parse(&format!("127.0.0.1:{port}")), 1e6)
        .err()
        .unwrap();
    assert!(matches!(e, Error::Device(_)), "{e}");
    t.join().unwrap();
    assert!(SpyServerSource::open(&Args::parse(""), 1e6).is_err());
}
