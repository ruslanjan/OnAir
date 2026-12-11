// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub fn sample() -> Traffic {
    Traffic {
        amt: AMT_FLARM,
        addr: 0xDD4711,
        time_q: 17,
        flight_state: 2,
        category: 4,
        emergency: 1,
        pos: Some((54.712345, 25.287654)),
        alt_m: Some(950),
        speed_ms: Some(31.5),
        climb_ms: Some(-1.5),
        track_deg: Some(270.0),
        h_acc: 6,
        v_acc: 2,
        vel_acc: 2,
        ..Traffic::default()
    }
}

#[test]
fn traffic_round_trip() {
    let t = sample();
    let net = traffic_net(&t, 1, 0, false);
    assert_eq!(net.len(), TRAFFIC_NET_BYTES);
    let mut n2 = net.clone();
    assert_eq!(check_parity(&mut n2), Some(0));
    let p = parse_network(&net);
    assert_eq!(p.kind, Kind::Traffic);
    let r = &p.targets[0];
    assert_eq!(
        (r.amt, r.addr, r.category, r.alt_m),
        (AMT_FLARM, 0xDD4711, 4, Some(950))
    );
    let (la, lo) = r.pos.unwrap();
    assert!((la - 54.712345).abs() < 2e-5 && (lo - 25.287654).abs() < 3e-5);
    assert_eq!(r.speed_ms, Some(31.5));
    assert_eq!(r.climb_ms, Some(-1.5));
    assert!((r.track_deg.unwrap() - 270.0).abs() < 1.0);
    // the scrambled data differs from the clear one
    let clear = traffic_net(&t, 1, 3, false);
    assert_ne!(clear[1..21], net[1..21]);
    assert_eq!(parse_network(&clear).targets[0], *r);
}

#[test]
fn crc_repair_and_rs() {
    let net = traffic_net(&sample(), 1, 0, false);
    let mut bad = net.clone();
    bad[3] ^= 0x10;
    bad[9] ^= 0x01;
    assert_eq!(check_parity(&mut bad.clone()), None);
    // the bit 3 * 8 + 3 is one of the weak ones, bit 9 * 8 + 7 the free one
    assert_eq!(correct_crc(&mut bad, &[5, 27, 40]), Some(2));
    assert_eq!(bad, net);
    let fec = traffic_net(&sample(), 1, 0, true);
    let mut b = fec.clone();
    for i in 0..16 {
        b[i * 3] ^= 0x5A;
    }
    assert_eq!(check_parity(&mut b), Some(16));
    assert_eq!(b, fec);
}

#[test]
fn exponential_fields() {
    for n in [6, 12] {
        for v in [0, 1, 63, 64, 100, 1000, 4000] {
            let r = exp_encode(v, n);
            let d = exp_decode(r, n);
            assert!(
                d <= v.max(d) && (d as f64 - v as f64).abs() <= (v as f64 * 0.07).max(1.0)
                    || v > exp_decode((4 << n) - 2, n),
                "{v} {d}"
            );
        }
    }
}

/// Vectors printed by the C++ functions (core/src/adsl/adsl_proto.cpp, flarm_proto.cpp for the XXTEA).
#[test]
fn known_vectors() {
    assert_eq!(crc24(b"123456789"), CRC24_123456789);
    assert_eq!(crc8(b"123456789"), CRC8_123456789);
    assert_eq!(traffic_net(&sample(), 1, 0, false), SAMPLE_NET.to_vec());
    assert_eq!(traffic_net(&sample(), 1, 0, true), SAMPLE_FEC.to_vec());
}

const CRC24_123456789: u32 = 0x054268;
const CRC8_123456789: u8 = 0x1F;
const SAMPLE_NET: [u8; 24] = [
    0x01, 0x92, 0x5A, 0x82, 0x85, 0xFC, 0xC3, 0x68, 0xA5, 0xDC, 0x4A, 0xD7, 0xFA, 0xB1, 0x3B, 0x7A,
    0x8F, 0x15, 0xB0, 0xB5, 0xC7, 0x07, 0xDA, 0xE5,
];
const SAMPLE_FEC: [u8; 53] = [
    0x81, 0x92, 0x5A, 0x82, 0x85, 0xFC, 0xC3, 0x68, 0xA5, 0xDC, 0x4A, 0xD7, 0xFA, 0xB1, 0x3B, 0x7A,
    0x8F, 0x15, 0xB0, 0xB5, 0xC7, 0x47, 0x12, 0x72, 0x56, 0x28, 0xFF, 0x48, 0x27, 0x50, 0x77, 0x8F,
    0xCF, 0x7A, 0x2B, 0x8E, 0x98, 0x58, 0x18, 0x42, 0x9D, 0xFC, 0xFC, 0x47, 0xC2, 0x79, 0x79, 0x86,
    0x69, 0xDB, 0x5C, 0x31, 0x1E,
];
