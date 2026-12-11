// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Wireless M-Bus tests.

use super::proto::*;
use super::rx::WmbusReceiver;
use super::*;
use rusty_air_sdr_core::{Decode, RxOutput};
use std::collections::BTreeSet;

struct Run {
    decodes: Vec<Decode>,
    sent: Vec<(usize, Phy)>,
    tables: usize,
}

fn run(cfg: GenConfig, secs: f64, block: usize) -> Run {
    let rate = cfg.rate;
    let centre = cfg.centre_hz;
    let mut g = WmbusGen::new(cfg);
    let mut rx = WmbusReceiver::new(ID, rate);
    rx.set_tuning(centre, 0.0);
    let mut buf = vec![Complex32::default(); block];
    let mut out = RxOutput::default();
    let mut r = Run {
        decodes: Vec::new(),
        sent: Vec::new(),
        tables: 0,
    };
    let total = (secs * rate) as usize;
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        out.clear();
        rx.process(&buf[..n], &mut out);
        r.decodes.append(&mut out.decodes);
        r.tables += out.tables.len();
        done += n;
    }
    r.sent = g.sent;
    r
}

fn field<'a>(d: &'a Decode, k: &str) -> &'a str {
    d.fields
        .iter()
        .find(|f| f.0 == k)
        .map_or("", |f| f.1.as_str())
}

/// Every decode is a frame that was sent (by its hex), and the meters decoded.
fn check(r: &Run, encrypted: bool) -> BTreeSet<String> {
    let mut want = BTreeSet::new();
    for mi in 0..meter_count() {
        for n in 0..64 {
            let (air, _) = meter_frame(mi, n, encrypted);
            let (f, ok) = parse_frame(&air, air.len() != air_length(air[0], false));
            assert!(ok);
            want.insert(f.hex());
        }
    }
    let mut ids = BTreeSet::new();
    for d in &r.decodes {
        assert!(
            want.contains(field(d, "hex")),
            "unknown frame {}",
            d.summary
        );
        ids.insert(format!("{} {}", field(d, "manufacturer"), field(d, "id")));
    }
    ids
}

#[test]
fn protocol_vectors() {
    assert_eq!(crc16(b"123456789"), 0xC2B7);
    for n in 0..16 {
        let s = encode36(n);
        assert_eq!(decode36(s as u32), Some(n));
        assert_eq!(s.count_ones(), 3);
    }
    assert_eq!(decode36(0x3F), None);
    assert_eq!(decode36(0x38), None);
    assert_eq!(mfr_code("KAM"), 0x2C2D);
    assert_eq!(mfr_to_string(0x2C2D), "KAM");
    // C1 headers
    for (p, v) in [(Phy::C1A, 0x543D54CDu32), (Phy::C1B, 0x543D543D)] {
        let c = encode_chips(p, &[], 0, 0);
        let got = c[..32].iter().fold(0u32, |a, &b| (a << 1) | b as u32);
        assert_eq!(got, v);
    }
    // hand-made records: types, extension bytes, negative BCD, date, variable length, special DIFs
    let d = [
        0x01, 0x13, 0x7F, 0x82, 0x01, 0x13, 0x10, 0x00, 0x0A, 0x5A, 0x34, 0x12, 0x0B, 0x2D, 0x99,
        0x99, 0xF9, 0x02, 0x6C, 0x21, 0x3A, 0x0D, 0x78, 0x03, b'A', b'B', b'C', 0x2F, 0x2F, 0x0F,
        0x01, 0x02,
    ];
    let (mut r, mut m) = (Vec::new(), false);
    assert!(parse_records(&d, &mut r, &mut m) && m);
    assert_eq!(r.len(), 6);
    assert_eq!(r[0].value, "0.127 m3");
    assert_eq!((r[1].storage, r[1].value.as_str()), (2, "0.016 m3"));
    assert_eq!(r[2].value, "123.4 C");
    assert!(r[3].number.unwrap() < 0.0);
    assert_eq!(r[4].value, "2025-10-01");
    assert_eq!(r[5].value, "CBA");
    // long DIFE chains keep every storage bit
    let d9 = [
        0x84, 0x8F, 0x8F, 0x8F, 0x8F, 0x8F, 0x8F, 0x8F, 0x8F, 0x0F, 0x13, 0x01, 0, 0, 0,
    ];
    r.clear();
    assert!(parse_records(&d9, &mut r, &mut m));
    assert_eq!((r.len(), r[0].storage), (1, 0x1FFFFFFFFE));
    assert_eq!(r[0].note, "storage 137438953470");
    let d10 = [
        0xC4, 0x8F, 0x8F, 0x8F, 0x8F, 0x8F, 0x8F, 0x8F, 0x8F, 0x8F, 0x0F, 0x13, 0x01, 0, 0, 0,
    ];
    r.clear();
    assert!(parse_records(&d10, &mut r, &mut m));
    assert_eq!(r[0].storage, 0x1FFFFFFFFFF);
    // ELL: the encryption mode is bits 29-31 of the session number
    let mut body = vec![
        0x44, 0x2D, 0x2C, 0x78, 0x56, 0x34, 0x12, 0x01, 0x07, 0x8D, 0x20, 0x01, 0xE0, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x7A, 0x01, 0x00, 0x00, 0x00, 0x04, 0x13, 0x10, 0x27, 0x00, 0x00,
    ];
    let (f, ok) = parse_frame(&build_frame(&body, false), false);
    assert!(ok && !f.encrypted && !f.records.is_empty());
    body[12] = 0;
    body[15] = 0x20;
    let (f, ok) = parse_frame(&build_frame(&body, false), false);
    assert!(ok && f.encrypted && f.records.is_empty());
    // every meter frame of the test signal
    for mi in 0..meter_count() {
        let (air, ph) = meter_frame(mi, 3, true);
        let fb = ph == Phy::C1B || meter_is_wize(mi);
        assert_eq!(air_length(air[0], fb), air.len());
        let (f, ok) = parse_frame(&air, fb);
        assert!(
            ok && f.crc_ok && f.mfr.len() == 3 && f.id.len() == 8,
            "meter {mi}"
        );
        if meter_is_wize(mi) {
            assert!(f.wize.is_some() && f.records.is_empty());
        } else if mi == 2 {
            assert!(f.encrypted && f.records.is_empty());
        } else {
            assert!(!f.encrypted && !f.records.is_empty(), "meter {mi}");
        }
        let mut bad = air.clone();
        let k = bad.len() / 2;
        bad[k] ^= 0x10;
        assert!(!parse_frame(&bad, fb).1, "meter {mi}: damaged frame passes");
        if mi == 0 {
            assert_eq!(
                (f.mfr.as_str(), f.id.as_str(), f.type_name),
                ("KAM", "12345678", "water")
            );
            assert!(f.records.iter().any(|r| r.value == "123.465 m3"));
        }
        if ph == Phy::C1B {
            assert!(air.len() > 128 && f.records.len() > 20);
        }
    }
}

const ALL_868: [&str; 6] = [
    "KAM 12345678",
    "ELV 40112233",
    "EMH 50667788",
    "GWF 61000042",
    "SEN 72004711",
    "QDS 83001234",
];

fn at(snr: f64, cfo: f64, ppm: f64) -> GenConfig {
    GenConfig {
        snr_db: snr,
        cfo_hz: cfo,
        clock_ppm: ppm,
        seed: 3,
        ..GenConfig::default()
    }
}

fn all_868(r: &Run) {
    let ids = check(r, true);
    for w in ALL_868 {
        assert!(ids.contains(w), "{w} not decoded: {ids:?}");
    }
    let modes: BTreeSet<&str> = r.decodes.iter().map(|d| field(d, "mode")).collect();
    assert_eq!(modes.len(), 5, "{modes:?}");
}

#[test]
fn every_868_mode_snr18() {
    let r = run(at(18.0, 0.0, 0.0), 2.2, 4096);
    all_868(&r);
    assert!(r.tables > 0);
    let kam = r
        .decodes
        .iter()
        .find(|d| field(d, "manufacturer") == "KAM")
        .expect("water meter");
    assert_eq!(field(kam, "type"), "water");
    assert_eq!(field(kam, "1. Volume"), "123.456 m3");
    assert_eq!(field(kam, "frequency_mhz"), "868.3000");
    let emh = r
        .decodes
        .iter()
        .find(|d| field(d, "manufacturer") == "EMH")
        .expect("encrypted meter");
    assert_eq!(field(emh, "encrypted"), "true");
}

#[test]
fn frequency_and_clock_offset() {
    for (cfo, ppm) in [(-15e3, 0.0), (12e3, 0.0), (0.0, 300.0), (0.0, -300.0)] {
        eprintln!("cfo {cfo} Hz, clock {ppm} ppm");
        let r = run(at(25.0, cfo, ppm), 2.2, 4096);
        all_868(&r);
    }
}

#[test]
fn plan_169_and_wize() {
    let c = GenConfig {
        plan_169: true,
        centre_hz: HZ_169,
        snr_db: 25.0,
        ..GenConfig::default()
    };
    let r = run(c, 3.0, 4096);
    let ids = check(&r, true);
    for w in ["ITW 94005566", "SAG 21436587", "ITW 13572468"] {
        assert!(ids.contains(w), "{w} not decoded: {ids:?}");
    }
    let wize = r
        .decodes
        .iter()
        .find(|d| field(d, "manufacturer") == "SAG")
        .expect("Wize");
    assert_eq!(field(wize, "wize_key_selector"), "1");
}

#[test]
fn block_sizes_agree() {
    let hex = |b: usize| -> Vec<String> {
        run(at(20.0, 0.0, 0.0), 0.7, b)
            .decodes
            .iter()
            .map(|d| format!("{} {}", field(d, "hex"), field(d, "time_s")))
            .collect()
    };
    let a = hex(4096);
    assert!(a.len() >= 4, "{a:?}");
    assert_eq!(a, hex(37));
    assert_eq!(a, hex(1));
}

#[test]
fn noise_and_bad_input() {
    let c = GenConfig {
        silent: true,
        snr_db: 10.0,
        ..GenConfig::default()
    };
    let r = run(c, 3.0, 4096);
    assert!(r.decodes.is_empty());
    let mut rx = WmbusReceiver::new(ID, RATE);
    let mut out = RxOutput::default();
    let mut rng = Rng::new(9);
    let x: Vec<Complex32> = (0..300_000)
        .map(|i| match i % 7 {
            0 => Complex32::new(f32::NAN, 1.0),
            1 => Complex32::new(f32::INFINITY, f32::NEG_INFINITY),
            _ => rng.noise(1e3),
        })
        .collect();
    rx.process(&x, &mut out);
    rx.process(&[], &mut out);
    rx.reset();
    rx.process(&x[..7], &mut out);
    assert!(rx.set_param("clear", "true").is_ok());
    assert!(rx.set_param("clear", "maybe").is_err());
    assert!(rx.set_param("nope", "1").is_err());
    rx.set_tuning(f64::NAN, 0.0);
    rx.set_tuning(100e6, 0.0);
    rx.process(&x[..1000], &mut out);
    let _ = rx.status();
    let mut slow = WmbusReceiver::new(ID, 1000.0);
    slow.process(&x[..100], &mut out);
}

/// SNR sweep (run with --ignored --nocapture).
#[test]
#[ignore]
fn snr_sweep() {
    for snr in [8.0, 10.0, 12.0, 14.0, 16.0, 18.0] {
        let r = run(at(snr, 0.0, 0.0), 6.0, 4096);
        let ids = check(&r, true);
        let mut per: std::collections::BTreeMap<&str, usize> = Default::default();
        for d in &r.decodes {
            *per.entry(field(d, "mode")).or_default() += 1;
        }
        let sent: std::collections::BTreeMap<String, usize> =
            r.sent.iter().fold(Default::default(), |mut m, (_, p)| {
                *m.entry(phy_name(*p).to_string()).or_default() += 1;
                m
            });
        println!(
            "{snr} dB: meters {} decoded {per:?} sent {sent:?}",
            ids.len()
        );
    }
}
