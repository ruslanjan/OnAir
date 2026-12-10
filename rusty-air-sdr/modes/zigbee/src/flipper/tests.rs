// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::proto;
use super::rx::{FlipperReceiver, find_packets};
use super::testsig::{FlipperGen, TEST_PASSWORD, script};
use crate::util::Rng;
use crate::{FLIPPER, FLIPPER_RATE};
use rusty_air_sdr_core::{Complex32, Decode, Receiver, RxOutput};

#[test]
fn gcm_matches_the_standard() {
    // NIST GCM test case 16 (AES-256, 96-bit IV, AAD)
    let h = |s: &str| {
        (0..s.len() / 2)
            .map(|i| u8::from_str_radix(&s[2 * i..2 * i + 2], 16).unwrap())
            .collect::<Vec<u8>>()
    };
    let key: [u8; 32] = h("feffe9928665731c6d6a8f9467308308feffe9928665731c6d6a8f9467308308")
        .try_into()
        .unwrap();
    let iv: [u8; 12] = h("cafebabefacedbaddecaf888").try_into().unwrap();
    let mut p = h(
        "d9313225f88406e5a55909c5aff5269a86a7a9531534f7da2e4c303d8a318a721c3c0c95956809532fcf0e2449a6b525b16aedf5aa0de657ba637b39",
    );
    let aad = h("feedfacedeadbeeffeedfacedeadbeefabaddad2");
    let t = proto::gcm_encrypt(&key, &iv, &aad, &mut p);
    assert_eq!(
        p,
        h(
            "522dc1f099567d07f47f37a32a84427d643a8cdcbfe5c0c97598a2bd2555d1aa8cb08e48590dbb3da7b08b1056828838c5f61e6393ba7a0abcc9f662"
        )
    );
    assert_eq!(t.to_vec(), h("76fc6ece0f4e1768cddf8853bb2d551b"));
}

#[test]
fn message_round_trip() {
    let k = proto::key_from_password(TEST_PASSWORD);
    let m = proto::encode_encrypted(&k, 7, 9, &[3; 12], "Flipper1: hi");
    let d = proto::decode_message(Some(&k), &m);
    assert!(d.ok && d.encrypted && d.text == "Flipper1: hi" && d.counter == 9 && d.run_id == 7);
    let d = proto::decode_message(None, &m);
    assert!(!d.ok && d.looks_encrypted);
    let d = proto::decode_message(Some(&k), &proto::encode_plain("x: y"));
    assert!(d.ok && !d.encrypted && d.text == "x: y");
    assert_eq!(proto::key_from_hex(&"ab".repeat(32)), Some([0xAB; 32]));
    // bits of a packet
    let o = proto::packet_octets(b"hello", 4);
    let bits: Vec<u8> = o
        .iter()
        .flat_map(|b| (0..8).rev().map(move |i| b >> i & 1))
        .collect();
    let f = find_packets(&bits);
    assert_eq!(f.len(), 1);
    assert!(f[0].crc_ok && f[0].payload == b"hello");
}

fn run(
    rx: &mut FlipperReceiver,
    snr: f64,
    cfo: f64,
    rate: f64,
    passes: f64,
    block: usize,
) -> Vec<Decode> {
    let mut g = FlipperGen::new(FLIPPER, rate, snr, cfo, 4);
    let secs = g.pass_sec() * passes;
    let mut d = Vec::new();
    let mut left = (secs * rate) as usize;
    let mut buf = vec![Complex32::new(0.0, 0.0); block];
    while left > 0 {
        let n = left.min(block);
        g.fill(&mut buf[..n]);
        let mut out = RxOutput::default();
        rx.process(&buf[..n], &mut out);
        d.extend(out.decodes);
        left -= n;
    }
    d
}

#[test]
fn conversation_with_key_noise_offset() {
    let mut rx = FlipperReceiver::new(FLIPPER, FLIPPER_RATE);
    rx.set_param("password", TEST_PASSWORD).unwrap();
    let d = run(&mut rx, 12.0, 8e3, FLIPPER_RATE, 2.0, 4096);
    let lines: Vec<String> = script().iter().map(|l| l.0.to_string()).collect();
    let got: Vec<&str> = d.iter().map(|x| x.summary.as_str()).collect();
    let mut want = lines.clone();
    want.extend(lines.clone());
    assert_eq!(got, want);
    assert!(
        d[3].fields
            .iter()
            .any(|(k, v)| k == "kind" && v == "decrypted")
    );
    assert!(d[4].fields.iter().any(|(k, v)| k == "packets" && v == "3"));
}

#[test]
fn without_key_and_other_rate() {
    let mut rx = FlipperReceiver::new(FLIPPER, 1e6);
    let d = run(&mut rx, 15.0, -10e3, 1e6, 1.0, 4096);
    let s: Vec<&str> = d.iter().map(|x| x.summary.as_str()).collect();
    assert_eq!(s.len(), 6, "{s:#?}");
    assert_eq!(s[3], "(an encrypted message that this key does not open)");
    assert_eq!(s[0], "Flipper1 joined chat.");
}

#[test]
fn block_sizes_same() {
    let s = |b| {
        let mut rx = FlipperReceiver::new(FLIPPER, FLIPPER_RATE);
        run(&mut rx, 15.0, 0.0, FLIPPER_RATE, 0.5, b)
            .iter()
            .map(|x| x.summary.clone())
            .collect::<Vec<_>>()
    };
    let a = s(4096);
    assert!(a.len() >= 3);
    assert_eq!(a, s(37));
    assert_eq!(a, s(1));
}

#[test]
fn garbage() {
    let mut rx = FlipperReceiver::new(FLIPPER, FLIPPER_RATE);
    let mut out = RxOutput::default();
    rx.process(&[], &mut out);
    let mut r = Rng::new(8);
    let x: Vec<Complex32> = (0..400_000).map(|_| r.noise(0.1)).collect();
    rx.process(&x, &mut out);
    rx.process(&vec![Complex32::new(f32::NAN, 1e30); 5000], &mut out);
    rx.process(&vec![Complex32::new(1e30, -1e30); 5000], &mut out);
    rx.process(&x, &mut out);
    let _ = rx.status();
    assert!(rx.set_param("key", "zz").is_err());
    for _ in 0..5000 {
        let n = (r.next_u32() % 400) as usize;
        let b: Vec<u8> = (0..n).map(|_| (r.next_u32() & 1) as u8).collect();
        let _ = find_packets(&b);
        let m: Vec<u8> = (0..n / 4).map(|_| r.next_u32() as u8).collect();
        let _ = proto::decode_message(Some(&[1; 32]), &m);
    }
}
