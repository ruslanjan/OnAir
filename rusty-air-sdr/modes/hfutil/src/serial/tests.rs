// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn viterbi_round_trip() {
    let bits: Vec<u8> = (0..500).map(|i| ((i * 7 + i / 3) % 5 == 0) as u8).collect();
    let mut e = Enc::default();
    let mut v = Viterbi::default();
    let mut out = Vec::new();
    for (i, &b) in bits.iter().chain([0u8; 10].iter()).enumerate() {
        let (t1, t2) = e.bit(b);
        let a = if t1 == 0 { 1.0 } else { -1.0 };
        let c = if t2 == 0 { 1.0 } else { -1.0 };
        // two channel errors
        let a = if i == 50 || i == 200 { -a } else { a };
        v.push(a, c);
        v.take(&mut out);
    }
    v.flush(&mut out);
    assert_eq!(&out[..500], &bits[..]);
}

#[test]
fn d5066_round_trip() {
    let pdu = make_5066_non_arq(b"HELLO 5066", 0x1234, 0x5678);
    let mut p = Parser5066::default();
    let mut out = Vec::new();
    for _ in 0..20 {
        p.push_bit(1, &mut out);
    }
    for &b in &pdu {
        for i in 0..8 {
            p.push_bit((b >> i) & 1, &mut out);
        }
    }
    assert_eq!(out.len(), 1, "{out:?}");
    let d = &out[0];
    assert_eq!(
        (d.type_name, d.payload, d.data_crc_ok),
        ("NON_ARQ_DATA", 10, true)
    );
    assert_eq!((d.src.as_str(), d.dst.as_str()), ("1234", "5678"));
}

#[test]
fn interleaver_round_trip() {
    for (bps, lng) in [(2400, false), (600, true), (75, false)] {
        let (r, c) = intl_dims(bps, lng);
        let x: Vec<u8> = (0..r * c).map(|i| ((i * 31 + 7) % 3 == 0) as u8).collect();
        let y = interleave_110(&x, r, c, bps);
        let s: Vec<f32> = y.iter().map(|&b| b as f32).collect();
        let z = deinterleave_110(&s, r, c, bps);
        assert!(x.iter().zip(&z).all(|(&a, &b)| a as f32 == b));
    }
}
