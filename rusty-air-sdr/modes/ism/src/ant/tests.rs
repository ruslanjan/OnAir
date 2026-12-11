// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ANT+ tests.

use super::proto::*;
use super::rx::AntReceiver;
use super::*;
use rusty_air_sdr_core::{Decode, RxOutput};

struct Run {
    decodes: Vec<Decode>,
    sent: Vec<(u16, f64)>,
    status: String,
}

fn run_with(cfg: GenConfig, secs: f64, block: usize, rx: &mut AntReceiver) -> Run {
    let rate = cfg.rate;
    let mut g = AntGen::new(cfg);
    let mut buf = vec![Complex32::default(); block];
    let mut out = RxOutput::default();
    let mut decodes = Vec::new();
    let total = (secs * rate) as usize;
    let mut done = 0;
    while done < total {
        let n = block.min(total - done);
        g.generate(&mut buf[..n]);
        out.clear();
        rx.process(&buf[..n], &mut out);
        decodes.append(&mut out.decodes);
        done += n;
    }
    Run {
        decodes,
        sent: g.sent,
        status: rx.status().text,
    }
}

fn run(cfg: GenConfig, secs: f64, block: usize) -> Run {
    let mut rx = AntReceiver::new(ID, cfg.rate);
    run_with(cfg, secs, block, &mut rx)
}

fn field<'a>(d: &'a Decode, k: &str) -> &'a str {
    d.fields
        .iter()
        .find(|f| f.0 == k)
        .map_or("", |f| f.1.as_str())
}

fn count(r: &Run, id: u16) -> (usize, usize) {
    let got = r
        .decodes
        .iter()
        .filter(|d| field(d, "id") == id.to_string())
        .count();
    let sent = r.sent.iter().filter(|s| s.0 == id).count();
    (got, sent)
}

fn from_hex(h: &str) -> [u8; FRAME_BYTES] {
    let mut b = [0u8; FRAME_BYTES];
    for (i, v) in b.iter_mut().enumerate() {
        *v = u8::from_str_radix(&h[2 * i..2 * i + 2], 16).unwrap();
    }
    b
}

#[test]
fn protocol_vectors() {
    // frames sent by an nRF52 with the ANT+ key and with a private key (rtl_433 issue 1990): the last two bytes are the CRC
    for c in [
        "A6C5310078010AB9A521FBBD72C3459471",
        "5B25310078010AFDFEFF00010203044D10",
        "5B25310078010A010203040506070864F9",
        "5B25310078010A05060708090A0B0C1862",
    ] {
        let b = from_hex(c);
        let (f, len_ok) = parse_frame(&b);
        assert!(len_ok && f.crc_ok, "{c}");
        assert_eq!((f.device_number, f.typ(), f.trans_type), (0x31, 0x78, 1));
        assert_eq!(build_frame(&f), b);
    }
    let (f, _) = parse_frame(&from_hex("A6C5310078010AB9A521FBBD72C3459471"));
    assert!(f.ant_plus());
    assert_eq!(device_type_name(f.typ()), "Heart rate monitor");
    let mut b = from_hex("A6C5310078010AB9A521FBBD72C3459471");
    b[9] ^= 0x10;
    assert!(!parse_frame(&b).0.crc_ok);
    let mut f = Frame {
        marker: ANT_PLUS_MARKER,
        device_number: 0x6941,
        device_type: 120,
        trans_type: 1,
        ..Frame::default()
    };
    let bits = frame_bits(&f);
    assert_eq!(bits.len(), 8 + 17 * 8);
    assert_eq!(crate::util::pack(&bits[..8]), vec![0xAA]);
    f.marker = 0x5B25;
    assert_eq!(crate::util::pack(&frame_bits(&f)[..8]), vec![0x55]);
    // heart rate pages
    let r = decode_payload(HEART_RATE, &[0x80, 0xFF, 0xFF, 0xFF, 0x34, 0x12, 0x8F, 72]);
    assert_eq!(
        (r.page, r.toggle, r.heart_rate, r.beat_count),
        (Some(0), true, Some(72), Some(143))
    );
    assert!((r.beat_time_sec.unwrap() - 0x1234 as f64 / 1024.0).abs() < 1e-9);
    let r = decode_payload(HEART_RATE, &[0x02, 1, 0x39, 0x30, 0, 0, 0, 65]);
    assert!(r.manufacturer == Some(1) && r.serial == Some(0x3039) && r.text.contains("Garmin"));
    let r = decode_payload(HEART_RATE, &[0x04, 0xFF, 0x00, 0x10, 0x00, 0x12, 10, 60]);
    assert!((r.rr_interval_sec.unwrap() - 0.5).abs() < 1e-6);
    let r = decode_payload(HEART_RATE, &[0x07, 85, 0x80, 2 << 4 | 2, 0, 0, 1, 70]);
    assert!(
        r.battery_pct == Some(85)
            && r.battery_status == Some(2)
            && (r.battery_v.unwrap() - 2.5).abs() < 1e-6
    );
    let r = decode_payload(HEART_RATE, &[0, 0xFF, 0xFF, 0xFF, 0, 0, 0, 0]);
    assert!(r.heart_rate == Some(0) && r.text.contains("no heart rate"));
    let r = decode_payload(BIKE_POWER, &[0x10, 3, 0x80 | 52, 85, 0, 0, 180, 0]);
    assert_eq!((r.inst_power_w, r.inst_cadence_rpm), (Some(180), Some(85)));
    let r = decode_payload(ENVIRONMENT, &[1, 0, 0, 0, 0, 0, 0xC4, 0x09]);
    assert_eq!(r.temperature_c, Some(25.0));
}

#[test]
fn three_sensors_snr35() {
    // the strap at 35 dB, the power meter 3 dB and the speed sensor 6 dB below it
    let c = GenConfig {
        snr_db: 35.0,
        ..GenConfig::default()
    };
    let r = run(c, 3.0, 4096);
    for id in [0x6941u16, 12345, 777] {
        let (got, sent) = count(&r, id);
        assert!(
            got + 1 >= sent && sent >= 11,
            "{id}: {got} of {sent}; {}",
            r.status
        );
    }
    let hr = r
        .decodes
        .iter()
        .rev()
        .find(|d| field(d, "id") == "26945")
        .unwrap();
    let bpm: i32 = field(hr, "heart_rate_bpm").parse().unwrap();
    assert!((60..=99).contains(&bpm));
    let pw = r
        .decodes
        .iter()
        .rev()
        .find(|d| field(d, "id") == "12345")
        .unwrap();
    let w: i32 = field(pw, "power_w").parse().unwrap();
    assert!(w > 150 && w < 210 && field(pw, "cadence_rpm") == "85");
    let sc = r
        .decodes
        .iter()
        .rev()
        .find(|d| field(d, "id") == "777")
        .unwrap();
    let v: f64 = field(sc, "speed_kmh").parse().unwrap();
    let cad: i32 = field(sc, "cadence_rpm").parse().unwrap();
    assert!(
        (v - 25.0).abs() < 1.5 && (cad - 85).abs() <= 3,
        "{v} km/h {cad} rpm"
    );
    let cfo: f64 = field(sc, "cfo_khz").parse().unwrap();
    assert!((cfo + 20.0).abs() < 6.0, "cfo {cfo}");
}

#[test]
fn background_pages_bad_crc_and_other_networks() {
    // 65 messages of the strap: the background pages
    let c = GenConfig {
        snr_db: 30.0,
        sensors: test_sensors(false),
        ..GenConfig::default()
    };
    let r = run(c, 17.0, 65536);
    let pages: std::collections::BTreeSet<&str> =
        r.decodes.iter().map(|d| field(d, "page")).collect();
    for p in [
        "Heart rate",
        "Operating time",
        "Manufacturer",
        "Product",
        "Previous beat",
        "Battery",
    ] {
        assert!(pages.contains(p), "{p}: {pages:?}");
    }
    let last = r.decodes.last().unwrap();
    assert_eq!(
        (field(last, "manufacturer"), field(last, "serial")),
        ("Garmin", "12345")
    );
    assert!(field(last, "battery").starts_with("85%"));
    // every 4th frame damaged
    let mut s = test_sensors(false);
    s[0].bad_crc_every = 4;
    let c = GenConfig {
        snr_db: 30.0,
        sensors: s,
        ..GenConfig::default()
    };
    let r = run(c, 4.0, 4096);
    let (got, sent) = count(&r, 0x6941);
    assert!(
        got >= sent * 3 / 4 - 1 && got <= sent * 3 / 4 + 1,
        "{got} of {sent}"
    );
    assert!(
        r.status.contains(&format!("{} CRC failed", sent - got)) || r.status.contains("CRC failed")
    );
    // another network: decoded, unless only ANT+ is wanted
    let mut s = test_sensors(false);
    s[0].marker = 0x5B25;
    let c = GenConfig {
        snr_db: 30.0,
        sensors: s,
        ..GenConfig::default()
    };
    let r = run(c.clone(), 3.0, 4096);
    assert!(r.decodes.len() >= 10, "{}", r.status);
    assert!(
        r.decodes
            .iter()
            .all(|d| field(d, "network") == "marker 5B25")
    );
    let mut rx = AntReceiver::new(ID, RATE);
    rx.set_param("any_network", "false").unwrap();
    assert!(run_with(c, 3.0, 4096, &mut rx).decodes.is_empty());
}

#[test]
fn frequency_and_clock_offset() {
    for (cfo, ppm) in [(60e3, 30.0), (-60e3, -30.0), (0.0, 100.0)] {
        let c = GenConfig {
            snr_db: 30.0,
            cfo_hz: cfo,
            clock_ppm: ppm,
            sensors: test_sensors(false),
            ..GenConfig::default()
        };
        let r = run(c, 3.0, 4096);
        let (got, sent) = count(&r, 0x6941);
        assert!(got + 1 >= sent, "cfo {cfo} ppm {ppm}: {got} of {sent}");
        let k: f64 = field(&r.decodes[got - 1], "cfo_khz").parse().unwrap();
        assert!((k - cfo / 1e3).abs() < 8.0, "cfo {k} kHz");
    }
}

#[test]
fn block_sizes_agree() {
    let key = |b: usize| -> Vec<String> {
        let c = GenConfig {
            snr_db: 25.0,
            ..GenConfig::default()
        };
        run(c, 0.4, b)
            .decodes
            .iter()
            .map(|d| format!("{} {}", field(d, "hex"), field(d, "time_s")))
            .collect()
    };
    let a = key(4096);
    assert!(a.len() >= 3, "{a:?}");
    assert_eq!(a, key(37));
    assert_eq!(a, key(1));
}

#[test]
fn noise_and_bad_input() {
    let c = GenConfig {
        snr_db: 10.0,
        noise_only: true,
        ..GenConfig::default()
    };
    assert!(run(c, 3.0, 4096).decodes.is_empty());
    let mut rx = AntReceiver::new(ID, RATE);
    let mut out = RxOutput::default();
    let mut rng = Rng::new(5);
    let x: Vec<Complex32> = (0..400_000)
        .map(|i| match i % 11 {
            0 => Complex32::new(f32::NAN, 0.0),
            1 => Complex32::new(f32::INFINITY, 1.0),
            _ => rng.noise(1e4),
        })
        .collect();
    rx.process(&x, &mut out);
    rx.process(&[], &mut out);
    rx.reset();
    rx.process(&x[..7], &mut out);
    assert!(rx.set_param("wheel_mm", "abc").is_err());
    assert!(rx.set_param("wheel_mm", "2100").is_ok());
    assert!(rx.set_param("nope", "1").is_err());
    let mut odd = AntReceiver::new(ID, 3e6);
    odd.process(&x[..100], &mut out);
    assert!(odd.status().text.contains("4 Msps"));
}

/// SNR sweep (run with --ignored --nocapture).
#[test]
#[ignore]
fn snr_sweep() {
    for snr in [20.0, 24.0, 26.0, 28.0, 30.0, 35.0, 40.0] {
        let c = GenConfig {
            snr_db: snr,
            ..GenConfig::default()
        };
        let r = run(c, 5.0, 4096);
        println!(
            "{snr} dB: strap {:?} power {:?} speed {:?}",
            count(&r, 0x6941),
            count(&r, 12345),
            count(&r, 777)
        );
    }
}
