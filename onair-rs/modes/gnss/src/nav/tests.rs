// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(crate) fn sample_eph() -> Ephemeris {
    Ephemeris {
        prn: 7,
        week10: 400,
        ura: 1,
        health: 0,
        iodc: 0x15A,
        iode: 0x5A,
        tgd: -1.1e-8,
        toc: 201_600.0,
        af0: 1.2e-4,
        af1: -3.4e-12,
        af2: 0.0,
        crs: 41.5,
        dn: 4.5e-9,
        m0: 1.234,
        cuc: 2.1e-6,
        e: 0.0123,
        cus: 7.4e-6,
        sqrt_a: 5153.65,
        toe: 201_600.0,
        cic: -1.1e-7,
        omega0: -2.5,
        cis: 9.0e-8,
        i0: 0.96,
        crc: 230.25,
        omega: 0.75,
        omega_dot: -8.0e-9,
        idot: 2.0e-10,
        fit_interval: false,
    }
}

#[test]
fn subframes_round_trip_with_parity() {
    let e = sample_eph();
    let w = encode_ephemeris(&e);
    let mut asm = EphAssembler::default();
    let mut got = None;
    for (k, words) in w.iter().enumerate() {
        let mut words = *words;
        tlm_how(&mut words, k as u8 + 1, 33_601 + k as u32);
        let bits = encode_subframe(&words);
        let sf = decode_subframe(&bits, false, false).expect("parity");
        assert_eq!(sf.id(), k as u8 + 1);
        assert_eq!(sf.tow_count(), 33_601 + k as u32);
        // one flipped bit breaks a word
        let mut bad = bits;
        bad[100 + k] ^= 1;
        assert!(decode_subframe(&bad, false, false).is_none());
        got = asm.push(e.prn, &sf);
    }
    let d = got.expect("ephemeris");
    assert_eq!(d.iode, e.iode);
    assert_eq!(d.iodc, e.iodc);
    assert_eq!(d.week10, 400);
    assert!((d.sqrt_a - e.sqrt_a).abs() < 1e-5);
    assert!((d.e - e.e).abs() < 1e-9);
    assert!((d.m0 - e.m0).abs() < 1e-8);
    assert!((d.omega0 - e.omega0).abs() < 1e-8);
    assert!((d.omega_dot - e.omega_dot).abs() < 1e-12);
    assert!((d.af0 - e.af0).abs() < 1e-9);
    assert!((d.crc - e.crc).abs() < 0.04);
    // positions agree to a few cm
    let (a, b) = (e.position(203_000.0), d.position(203_000.0));
    let err = ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt();
    assert!(err < 0.5, "{err}");
    let r = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
    assert!((2.6e7..2.7e7).contains(&r));
}

#[test]
fn page18_round_trip() {
    let io = Iono {
        alpha: [1.1176e-8, 7.4506e-9, -5.9605e-8, -5.9605e-8],
        beta: [90112.0, 0.0, -196_608.0, -65536.0],
    };
    let u = Utc {
        a0: 1.8e-9,
        a1: 3.5e-15,
        tot: 405_504.0,
        wnt: 144,
        dt_ls: 18,
        wn_lsf: 137,
        dn: 7,
        dt_lsf: 18,
    };
    let mut w = encode_page18(&io, &u);
    tlm_how(&mut w, 4, 100);
    let sf = decode_subframe(&encode_subframe(&w), false, false).unwrap();
    let (io2, u2) = decode_page18(&sf).unwrap();
    for i in 0..4 {
        assert!((io.alpha[i] - io2.alpha[i]).abs() <= 3e-8);
        assert_eq!(io.beta[i], io2.beta[i]);
    }
    assert_eq!(u2.dt_ls, 18);
    assert_eq!(u2.wnt, 144);
    assert!((u2.a0 - u.a0).abs() < 1e-9);
    let d = klobuchar(&io2, 54.7, 25.3, 120.0, 30.0, 50_000.0);
    assert!(d > 5e-9 && d < 1e-7, "{d}");
}

#[test]
fn coordinates_round_trip() {
    let x = lla_to_ecef(54.687, 25.28, 140.0);
    let (la, lo, h) = ecef_to_lla(&x);
    assert!((la - 54.687).abs() < 1e-9 && (lo - 25.28).abs() < 1e-9 && (h - 140.0).abs() < 1e-3);
    let up = lla_to_ecef(54.687, 25.28, 20_000_000.0);
    let (_, el) = az_el(&x, &up);
    assert!(el > 89.9);
    let t = troposphere(54.7, 140.0, 90.0);
    assert!((2.2..2.6).contains(&t), "{t}");
}
