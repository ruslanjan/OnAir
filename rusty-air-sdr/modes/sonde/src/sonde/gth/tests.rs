// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// GTH: 2400 baud GFSK, 109 byte frames: preamble AA x5, sync 2D D4 63, 101 data bytes, bits LSB first, CRC-16 (reflected 0x1021,
// start 0) over the 97 bytes after the sync, GPS position as little endian 32 bit floats in radians. CF-06-AH: marked by AA AA
// at bytes 10 and 11, a CRC-16 (0x1021 MSB first) over bytes 12..51, int32 position. Facts from zilog80's RS (cf06ht03mod.c).
// LMS6-1680: UART 8N1 at 9616 baud, GPS subframe 24 52 54 with a CRC-16 (0x1021, start 0) over the frame before it; facts from
// rs1729/RS mk2a/mk2a_lms1680.c. Validated on simulated frames only.

use super::*;
fn truth() -> Truth {
    Truth {
        lat: 31.2,
        lon: 121.5,
        alt_m: 7000.0,
        v_speed: 5.5,
        h_speed: 9.0,
        heading_deg: 270.0,
        unix_time: 1.8e9 + 4000.5,
        temp_c: -20.5,
        humidity: 60.0,
        pressure_hpa: 400.0,
        serial: "LMS-12345".into(),
        frame: 7,
        ..Truth::default()
    }
}
#[test]
fn gth_roundtrip() {
    let t = truth();
    let mut d = Gth::new();
    let mut out = Vec::new();
    let s = gth_symbols(&gth_frame(&t, 77, 0x1234ABCD));
    let inv: Vec<u8> = s.iter().map(|b| b ^ 1).collect();
    d.push(&s, None, 0.0, &mut out);
    d.push(&inv, None, 1.0, &mut out);
    assert_eq!(out.len(), 2);
    let f = &out[1];
    assert_eq!(f.serial, "GTH-1234ABCD");
    assert!((f.pos.unwrap().0 - 31.2).abs() < 1e-4);
    assert!((f.temp_c.unwrap() + 20.5).abs() < 0.01);
    assert!((f.time.unwrap().rem_euclid(86400.0) - t.unix_time.rem_euclid(86400.0)).abs() < 0.11);
}
#[test]
fn lms6_roundtrip() {
    let t = truth();
    let mut d = Lms6::new();
    let mut out = Vec::new();
    d.push(&lms6_symbols(&lms6_frame(&t)), None, 0.0, &mut out);
    assert_eq!(out.len(), 1);
    assert_eq!(out[0].serial, "12345");
    let mut t2 = t.clone();
    t2.serial = "LMS6-77668800".into();
    d.push(&lms6_symbols(&lms6_met_frame(&t2)), None, 0.0, &mut out);
    d.push(&lms6_symbols(&lms6_frame(&t2)), None, 0.0, &mut out);
    assert_eq!(out.len(), 2);
    let f = &out[1];
    assert_eq!(f.serial, "77668800");
    let (la, lo, al) = f.pos.unwrap();
    assert!(
        (la - 31.2).abs() < 1e-5 && (lo - 121.5).abs() < 1e-5 && (al - 7000.0).abs() < 0.01,
        "{la} {lo} {al}"
    );
    assert!((f.vel.unwrap().0 - 5.5).abs() < 0.01);
    assert!((f.time.unwrap().rem_euclid(86400.0) - t.unix_time.rem_euclid(86400.0)).abs() < 0.01);
}
