// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! NFC tests.

use super::proto::*;
use super::rx::{NfcReceiver, bits_to_bytes, bytes_to_bits, bytes_to_miller};
use super::*;
use rusty_air_sdr_core::{Decode, RxOutput};

fn run(cfg: GenConfig, passes: f64, block: usize) -> (Vec<Decode>, String) {
    let fs = cfg.fs;
    let mut g = NfcGen::new(cfg);
    let mut rx = NfcReceiver::new(ID, fs);
    let total = (passes * g.period() as f64) as usize;
    let mut buf = vec![Complex32::default(); block];
    let mut out = RxOutput::default();
    let mut all = Vec::new();
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        out.clear();
        rx.process(&buf[..n], &mut out);
        all.append(&mut out.decodes);
        done += n;
    }
    (all, rx.status().text)
}

fn field<'a>(d: &'a Decode, k: &str) -> &'a str {
    d.fields
        .iter()
        .find(|f| f.0 == k)
        .map_or("", |f| f.1.as_str())
}

/// The frames of one pass of every session, in order.
fn expected() -> Vec<String> {
    let h = |b: &[u8]| b.iter().map(|v| format!("{v:02X}")).collect::<String>();
    let u = TEST_UID;
    let bcc = u.iter().fold(0, |a, &v| a ^ v);
    let mut ndef = vec![0x03, 0x10, 0xD1, 0x01, 12, b'U', 0x03];
    ndef.extend_from_slice(b"nfc.example");
    ndef.push(0xFE);
    let mut inv = vec![0x00, 0x00];
    inv.extend(TEST_UID_V.iter().rev());
    vec![
        h(&[0x26]),
        h(&[0x04, 0x00]),
        h(&[0x93, 0x20]),
        h(&[u[0], u[1], u[2], u[3], bcc]),
        h(&with_crc(&[0x93, 0x70, u[0], u[1], u[2], u[3], bcc], crc_a)),
        h(&with_crc(&[0x00], crc_a)),
        h(&with_crc(&[0x30, 0x04], crc_a)),
        h(&with_crc(&ndef, crc_a)),
        h(&with_crc(&[0x26, 0x01, 0x00], crc_b)),
        h(&with_crc(&inv, crc_b)),
        h(&with_crc(&[0x05, 0x00, 0x00], crc_b)),
        h(&with_crc(
            &[0x50, 0x11, 0x22, 0x33, 0x44, 0, 0, 0, 0, 0, 0, 0],
            crc_b,
        )),
    ]
}

fn check_pass(ds: &[Decode], status: &str) {
    let got: Vec<&str> = ds.iter().map(|d| field(d, "hex")).collect();
    let want = expected();
    assert_eq!(
        got,
        want,
        "{status}\n{:#?}",
        ds.iter().map(|d| &d.summary).collect::<Vec<_>>()
    );
    let ndef = ds
        .iter()
        .find(|d| !field(d, "ndef_1_uri").is_empty())
        .expect("NDEF");
    assert_eq!(field(ndef, "ndef_1_uri"), "http://nfc.example");
    let sak = ds
        .iter()
        .find(|d| !field(d, "sak").is_empty())
        .expect("SAK");
    assert_eq!(field(sak, "uid"), "04A1B2C3");
    let v = ds
        .iter()
        .find(|d| field(d, "protocol") == "ISO 15693" && field(d, "direction") == "tag")
        .unwrap();
    assert_eq!(
        (field(v, "uid"), field(v, "manufacturer")),
        ("E004010203040506", "NXP Semiconductors")
    );
    let b = ds.iter().find(|d| !field(d, "pupi").is_empty()).unwrap();
    assert_eq!(field(b, "pupi"), "11223344");
}

#[test]
fn protocol_vectors() {
    let d = [0x93u8, 0x70, 1, 2, 3, 4, 4];
    assert!(crc_a_ok(&with_crc(&d, crc_a)));
    assert!(crc_b_ok(&with_crc(&d, crc_b)));
    assert_ne!(crc_a(&d), crc_b(&d));
    // ISO/IEC 14443-3 example: CRC_A of 0x00 0x00 is 0x1EA0
    assert_eq!(crc_a(&[0, 0]), 0x1EA0);
    for (bytes, bits) in [
        (vec![0x26u8], 7),
        (vec![0x93, 0x20], 16),
        (with_crc(&[0x30, 4], crc_a), 32),
    ] {
        let b = bytes_to_bits(&bytes, bits);
        let (back, n, par) = bits_to_bytes(&b);
        assert!(back == bytes && n == bits && par);
        assert_eq!(bytes_to_miller(&bytes, bits).len(), b.len() + 3);
    }
    let mut b = bytes_to_bits(&[0x93, 0x20], 16);
    b[3] ^= 1;
    assert!(!bits_to_bytes(&b).2);
    assert_eq!(parse_type_a(&[0x26], 7, true).kind, AKind::Reqa);
    assert_eq!(parse_type_a(&[0x52], 7, true).kind, AKind::Wupa);
    let at = parse_type_a(&[0x04, 0x00], 16, false);
    assert!(at.kind == AKind::Atqa && atqa_uid_bytes(at.atqa) == 4);
    let sk = parse_type_a(&with_crc(&[0x20], crc_a), 24, false);
    assert!(sk.kind == AKind::Sak && sk.iso14443_4 && sk.uid_complete);
    let rb = parse_type_b(&with_crc(&[0x05, 0x00, 0x08], crc_b), true);
    assert!(rb.valid && rb.is_reqb && rb.slots == 1 && rb.wup);
    let v = parse_vicinity(&with_crc(&[0, 0, 6, 5, 4, 3, 2, 1, 4, 0xE0], crc_b), false);
    assert!(v.kind == VKind::Response && v.uid[0] == 0xE0 && v.crc_ok);
    let m = parse_type2_ndef(&[
        0x03, 0x0A, 0xD1, 0x01, 0x06, b'U', 0x03, b'a', b'.', b'c', b'o', b'm', 0xFE,
    ])
    .unwrap();
    assert_eq!(m[0].uri, "http://a.com");
    let m = parse_type2_ndef(&[
        0x03, 9, 0xD1, 0x01, 5, b'T', 0x02, b'e', b'n', b'H', b'i', 0xFE,
    ])
    .unwrap();
    assert_eq!((m[0].lang.as_str(), m[0].text.as_str()), ("en", "Hi"));
    assert!(parse_type2_ndef(&[0x01, 0x03, 0, 0, 0, 0xFE]).is_none());
}

#[test]
fn every_session_snr42() {
    // 42 dB in 100 kHz is 26 dB over the whole 4 MHz band
    let c = GenConfig {
        snr_db: 42.0,
        ..GenConfig::default()
    };
    let (ds, st) = run(c, 1.0, 4096);
    check_pass(&ds, &st);
}

#[test]
fn frequency_offset_and_rate() {
    // a 12 kHz carrier error, and a 2 Msps capture (the lower tag sideband aliases to 305 kHz there: some 10 dB worse)
    for (fs, cfo, snr) in [(4e6, 12e3, 45.0), (4e6, -12e3, 45.0), (2e6, 0.0, 55.0)] {
        let c = GenConfig {
            fs,
            snr_db: snr,
            cfo_hz: cfo,
            ..GenConfig::default()
        };
        let (ds, st) = run(c, 1.0, 4096);
        check_pass(&ds, &format!("{fs} Hz, carrier {cfo} Hz: {st}"));
    }
}

#[test]
fn clock_offset() {
    // the tag and reader clocks are the carrier: a sample clock 100 ppm off is the receiver's whole timing error
    let c = GenConfig {
        fs: 4e6 * (1.0 + 100e-6),
        snr_db: 45.0,
        ..GenConfig::default()
    };
    let mut g = NfcGen::new(c);
    let mut rx = NfcReceiver::new(ID, 4e6);
    let mut buf = vec![Complex32::default(); g.period()];
    g.generate(&mut buf);
    let mut out = RxOutput::default();
    rx.process(&buf, &mut out);
    check_pass(&out.decodes, &rx.status().text);
}

#[test]
fn block_sizes_agree() {
    let key = |b: usize| -> Vec<String> {
        let c = GenConfig {
            snr_db: 42.0,
            ..GenConfig::default()
        };
        run(c, 1.0, b)
            .0
            .iter()
            .map(|d| format!("{} {}", field(d, "hex"), field(d, "time_s")))
            .collect()
    };
    let a = key(4096);
    assert_eq!(a.len(), 12);
    assert_eq!(a, key(37));
    assert_eq!(a, key(1));
}

#[test]
fn noise_and_bad_input() {
    // a bare carrier with noise: nothing
    let mut rx = NfcReceiver::new(ID, RATE);
    let mut out = RxOutput::default();
    let mut rng = crate::util::Rng::new(3);
    let x: Vec<Complex32> = (0..800_000)
        .map(|_| Complex32::new(0.3, 0.0) + rng.noise(0.03))
        .collect();
    rx.process(&x, &mut out);
    assert!(out.decodes.is_empty());
    let y: Vec<Complex32> = (0..200_000)
        .map(|i| match i % 13 {
            0 => Complex32::new(f32::NAN, 0.0),
            1 => Complex32::new(f32::INFINITY, 1.0),
            _ => rng.noise(1.0),
        })
        .collect();
    rx.process(&y, &mut out);
    rx.process(&[], &mut out);
    rx.reset();
    rx.process(&y[..7], &mut out);
    assert!(rx.set_param("clear", "true").is_ok());
    assert!(rx.set_param("x", "1").is_err());
    let mut slow = NfcReceiver::new(ID, 1e6);
    slow.process(&y[..100], &mut out);
    assert!(slow.status().text.contains("2 Msps"));
}

/// SNR sweep (run with --ignored --nocapture).
#[test]
#[ignore]
fn snr_sweep() {
    for snr in [30.0, 34.0, 38.0, 42.0, 46.0, 99.0] {
        let mut ok = 0;
        for seed in 0..5 {
            let c = GenConfig {
                snr_db: snr,
                seed,
                ..GenConfig::default()
            };
            let (ds, _) = run(c, 1.0, 4096);
            let want = expected();
            ok += ds
                .iter()
                .filter(|d| want.contains(&field(d, "hex").to_string()))
                .count();
        }
        println!("{snr} dB: {ok} of 60 frames");
    }
}
