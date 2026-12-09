// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Vaisala RS41: frame decoder from hard symbols, and the frame builder for the test signal.
// Facts (frame layout, whitening mask, CRC, RS code, field positions, temperature / humidity formulas) are from rs1729/RS
// (demod/mod/rs41mod.c, rs41/rs41ptu.c, demod/mod/bch_ecc_mod.c).

use super::*;
#[test]
fn frame_roundtrip_with_errors() {
    let t = Truth {
        serial: "S1234567".into(),
        frame: 77,
        lat: 54.7,
        lon: 25.3,
        alt_m: 12345.0,
        v_speed: 5.2,
        h_speed: 10.0,
        heading_deg: 90.0,
        unix_time: 1.8e9,
        temp_c: -45.0,
        humidity: 20.0,
        ..Truth::default()
    };
    let cal = make_cal(403.0e6, Some(9000));
    let mut d = Rs41::new();
    let mut out = Vec::new();
    for sub in 0..10 {
        let mut s = symbols(&frame(&t, &cal, sub), true);
        // a few bit errors (RS corrects them)
        for k in 0..8 {
            let i = 400 + k * 251;
            s[i] ^= 1;
        }
        d.push(&s, None, sub as f64, &mut out);
    }
    assert_eq!(out.len(), 10);
    let f = out.last().unwrap();
    assert!(f.crc_ok);
    assert_eq!(f.serial, "S1234567");
    let (la, lo, al) = f.pos.unwrap();
    assert!((la - 54.7).abs() < 1e-5 && (lo - 25.3).abs() < 1e-5 && (al - 12345.0).abs() < 0.1);
    assert!((f.temp_c.unwrap() + 45.0).abs() < 0.1);
    assert!((f.humidity.unwrap() - 20.0).abs() < 0.5);
    assert!((f.vel.unwrap().0 - 5.2).abs() < 0.05);
    assert!((f.time.unwrap() - 1.8e9).abs() < 0.01);
    assert_eq!(d.announced_hz(), 403.0e6);
    assert_eq!(f.burst_kill_s, Some(9000));
}
