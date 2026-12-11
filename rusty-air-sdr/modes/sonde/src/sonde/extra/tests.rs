// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Decoders and frame builders for iMet-1 / iMet-4 (Bell 202 AFSK, UART), iMet-54 (4800 baud UART, Hamming(8,4) with a block
// interleaver, soft decisions), Meisei iMS-100 (biphase-S, BCH(46,34)) and MRZ (MP3-H1, Manchester).
// Protocol knowledge from zilog80's RS demodulators (github.com/rs1729/RS, GPL-3.0); the code is our own.
// Validated on simulated signals only.

use super::*;
fn truth() -> Truth {
    Truth {
        serial: "x".into(),
        frame: 12,
        lat: 35.5,
        lon: 139.25,
        alt_m: 9876.5,
        h_speed: 7.0,
        heading_deg: 123.0,
        unix_time: 1.8e9 + 3723.0,
        temp_c: -33.25,
        humidity: 55.5,
        pressure_hpa: 300.0,
        ..Truth::default()
    }
}
fn tod(t: f64) -> f64 {
    t.rem_euclid(86400.0)
}
#[test]
fn imet_uart() {
    let t = truth();
    let mut d = Imet::new();
    let mut out = Vec::new();
    d.push(&imet_bits(&t), None, 0.0, &mut out);
    assert_eq!(out.len(), 1);
    let f = &out[0];
    assert!((f.temp_c.unwrap() + 33.25).abs() < 0.01);
    assert!((f.pos.unwrap().0 - 35.5).abs() < 1e-4);
    assert_eq!(tod(f.time.unwrap()), tod(t.unix_time));
}
#[test]
fn mrz_frames_and_empty_t() {
    let t = truth();
    for ll in [false, true] {
        let mut d = Mrz::new();
        let mut out = Vec::new();
        for sub in [0u8, 1, 2, 3, 4, 5, 0xC, 0xD, 7] {
            let s = mrz_symbols(&mrz_frame(&t, sub, ll, true));
            let inv: Vec<u8> = s.iter().map(|x| x ^ 1).collect();
            d.push(
                if sub % 2 == 0 { &s } else { &inv },
                None,
                out.len() as f64,
                &mut out,
            );
        }
        assert_eq!(out.len(), 9, "{ll}");
        let f = out.last().unwrap();
        assert_eq!(f.serial, "MRZ-11223-4455");
        let (la, lo, al) = f.pos.unwrap();
        assert!(
            (la - 35.5).abs() < 1e-5 && (lo - 139.25).abs() < 1e-5 && (al - 9876.5).abs() < 0.05
        );
        // the T word is empty: the temperature comes from the calibrated ADC reading
        assert!((f.temp_c.unwrap() + 33.25).abs() < 0.05, "{:?}", f.temp_c);
        assert!(out[0].temp_c.is_none());
    }
    let mut f = mrz_frame(&t, 1, false, false);
    assert!((mrz_parse(&f).unwrap().temp_c.unwrap() + 33.25).abs() < 1e-9);
    f[20] ^= 1;
    assert!(mrz_parse(&f).is_none());
}
#[test]
fn imet54_soft_and_hard() {
    let t = truth();
    let fr = imet54_frame(&t, 100123);
    assert!(imet54_parse(&fr).is_some());
    let mut s = imet54_symbols(&fr);
    {
        let mut d = Imet54::new();
        let mut out = Vec::new();
        d.push(&s, None, 0.0, &mut out);
        assert_eq!(out.len(), 1, "clean");
    }
    // two errors in one codeword region: the chase search repairs
    for k in [600usize, 601, 1500] {
        s[k] ^= 1;
    }
    let mut d = Imet54::new();
    let mut out = Vec::new();
    d.push(&s, None, 0.0, &mut out);
    assert_eq!(out.len(), 1);
    let f = &out[0];
    assert_eq!(f.serial, "iMet54-100123");
    assert!((f.pos.unwrap().0 - 35.5).abs() < 2e-5);
    assert!((f.temp_c.unwrap() + 33.25).abs() < 0.01);
    s.extend([1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0]);
    let soft: Vec<f32> = s.iter().map(|&b| if b == 1 { 0.8 } else { -0.8 }).collect();
    let inv: Vec<u8> = s.iter().map(|b| b ^ 1).collect();
    let isoft: Vec<f32> = soft.iter().map(|v| -v).collect();
    let mut out = Vec::new();
    d.push(&inv, Some(&isoft), 0.0, &mut out);
    assert_eq!(out.len(), 1);
    let mut bad = fr.clone();
    bad[20] ^= 0x10;
    assert!(imet54_parse(&bad).is_none());
}
#[test]
fn meisei() {
    let t = truth();
    let mut d = Meisei::new();
    let mut out = Vec::new();
    for cnt in 0..4u32 {
        let mut s = meisei_symbols(&t, cnt * 2, 12345);
        s[200] ^= 1;
        s[700] ^= 1;
        d.push(&s, None, f64::from(cnt), &mut out);
    }
    assert_eq!(out.len(), 4);
    let f = &out[3];
    assert_eq!(f.serial, "12345");
    let (la, lo, al) = f.pos.unwrap();
    assert!((la - 35.5).abs() < 1e-5 && (lo - 139.25).abs() < 1e-5 && (al - 9876.5).abs() < 0.01);
    assert_eq!(tod(f.time.unwrap()), tod(t.unix_time));
}
