// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::net::testws;
use std::net::TcpListener;
use std::time::Duration;

/// An IMA ADPCM encoder (for the test only).
fn encode(x: &[i16]) -> Vec<u8> {
    const IDX: [i32; 16] = [-1, -1, -1, -1, 2, 4, 6, 8, -1, -1, -1, -1, 2, 4, 6, 8];
    let (mut pred, mut si) = (0i32, 0i32);
    let mut out = b"SYNC".to_vec();
    out.extend_from_slice(&0i16.to_le_bytes());
    out.extend_from_slice(&0i16.to_le_bytes());
    let mut nib = Vec::new();
    for &s in x {
        let step = STEP[si as usize];
        let mut d = i32::from(s) - pred;
        let mut nb = 0u8;
        if d < 0 {
            nb = 8;
            d = -d;
        }
        let mut diff = step >> 3;
        if d >= step {
            nb |= 4;
            d -= step;
            diff += step;
        }
        if d >= step >> 1 {
            nb |= 2;
            d -= step >> 1;
            diff += step >> 1;
        }
        if d >= step >> 2 {
            nb |= 1;
            diff += step >> 2;
        }
        pred = (pred + if nb & 8 != 0 { -diff } else { diff }).clamp(-32768, 32767);
        si = (si + IDX[usize::from(nb)]).clamp(0, 88);
        nib.push(nb);
    }
    nib.resize(2002, 0);
    out.extend(nib.chunks(2).map(|p| p[0] | (p[1] << 4)));
    out
}

#[test]
fn adpcm_and_json() {
    let x: Vec<i16> = (0..2002)
        .map(|n| (8000.0 * (n as f64 * 0.05).sin()) as i16)
        .collect();
    let enc = encode(&x);
    let mut d = ImaAdpcm::default();
    let mut out = Vec::new();
    // junk before the sync word, and pieces
    d.decode(b"xxS", &mut out);
    for ch in enc.chunks(333) {
        d.decode(ch, &mut out);
    }
    assert_eq!(out.len(), 2002);
    let err = x
        .iter()
        .zip(&out)
        .skip(50)
        .map(|(a, b)| (i32::from(*a) - i32::from(*b)).abs())
        .max()
        .unwrap();
    assert!(err < 600, "{err}");
    let t = r#"{"type":"config","value":{"center_freq": 14100000,"samp_rate":2400000,"audio_compression":"adpcm","n":"a\"b"}}"#;
    assert_eq!(json_number(t, "center_freq"), Some(14.1e6));
    assert_eq!(
        json_string(t, "audio_compression").as_deref(),
        Some("adpcm")
    );
    assert_eq!(json_string(t, "n").as_deref(), Some("a\"b"));
    assert_eq!(json_number(t, "type"), None);
    assert_eq!(
        params_text(100, 3100, -5, "usb"),
        r#"{"type":"dspcontrol","params":{"low_cut":100,"high_cut":3100,"offset_freq":-5,"mod":"usb"}}"#
    );
}

#[test]
fn loopback_openwebrx() {
    let l = TcpListener::bind("127.0.0.1:0").unwrap();
    let port = l.local_addr().unwrap().port();
    let (tx, rx) = std::sync::mpsc::channel();
    let server = std::thread::spawn(move || {
        let (mut s, _) = l.accept().unwrap();
        assert_eq!(testws::accept(&mut s), "/ws/");
        assert_eq!(testws::recv(&mut s).unwrap().1, hello_text().as_bytes());
        assert_eq!(
            testws::recv(&mut s).unwrap().1,
            conn_props_text().as_bytes()
        );
        testws::send(&mut s, 1, b"CLIENT DE SERVER server=openwebrx version=1.2").unwrap();
        testws::send(&mut s, 1, br#"{"type":"config","value":{"center_freq":14100000,"samp_rate":2400000,"audio_compression":"none"}}"#).unwrap();
        assert_eq!(testws::recv(&mut s).unwrap().1, start_text().as_bytes());
        let p = String::from_utf8(testws::recv(&mut s).unwrap().1).unwrap();
        // a 1500 Hz tone, plain 16-bit audio
        let mut f = vec![FRAME_AUDIO];
        for n in 0..6000 {
            let v = (12000.0 * (2.0 * std::f64::consts::PI * 1500.0 * n as f64 / AUDIO_RATE).cos())
                as i16;
            f.extend_from_slice(&v.to_le_bytes());
        }
        testws::send(&mut s, 2, &f).unwrap();
        let p2 = String::from_utf8(testws::recv(&mut s).unwrap().1).unwrap();
        tx.send((p, p2)).unwrap();
    });
    let mut o = OpenWebRxSource::open(
        &Args::parse(&format!("127.0.0.1:{port},freq=14.074M")),
        48e3,
    )
    .unwrap();
    let mut got = Vec::new();
    let mut buf = vec![Complex32::default(); 1024];
    let until = Instant::now() + Duration::from_secs(5);
    while got.len() < 6000 && Instant::now() < until {
        let n = o.read(&mut buf).unwrap();
        got.extend_from_slice(&buf[..n]);
        std::thread::sleep(Duration::from_millis(2));
    }
    assert_eq!(got.len(), 6000);
    let mut acc = Complex32::default();
    for w in got[500..].windows(2) {
        acc += w[1] * w[0].conj();
    }
    let f = f64::from(acc.im.atan2(acc.re)) / (2.0 * std::f64::consts::PI) * AUDIO_RATE;
    assert!((f - 1500.0).abs() < 1.0, "{f}");
    o.set_center_frequency(20e6).unwrap();
    assert!(o.note().contains("outside"));
    let (p, p2) = rx.recv_timeout(Duration::from_secs(5)).unwrap();
    assert_eq!(p, params_text(100, 3100, -26_000, "usb"));
    assert_eq!(p2, params_text(100, 3100, 1_200_000, "usb"));
    server.join().unwrap();
}
