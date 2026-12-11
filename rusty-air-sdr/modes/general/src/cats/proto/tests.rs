// SPDX-License-Identifier: BSD-2-Clause AND GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// CATS framing and whiskers (port of core/src/cats/cats_proto.cpp and cats_modem.cpp). The LDPC chunk choice and the circulant
// encoder follow libCATS (Cam K. VE3KCN, https://github.com/CamK06/libCATS, BSD-2-Clause: keep this notice, reproduce it in
// binaries; provided "as is" without warranty, see libCATS LICENSE.md); the framing and whisker layout are written from the CATS
// standard and libCATS.

use super::*;

fn packet(comment: &str) -> Vec<u8> {
    let mut b = Builder::default();
    assert!(b.add_id("TEST", 1, 3));
    assert!(b.add_time(1_767_225_600));
    assert!(b.add_gps(52.25, -1.5, 30123.0, 5, 90.0, 12.5));
    assert!(b.add_comment(comment));
    b.semi
}

#[test]
fn body_round_trip_hard_and_soft() {
    for comment in [
        "x",
        "RustyAirSDR test balloon",
        &"long comment ".repeat(20),
        &"very long ".repeat(70),
    ] {
        let semi = packet(comment);
        let body = encode_body(&semi);
        let p = decode_body(&body).expect("hard");
        assert_eq!(p.callsign, "TEST");
        assert_eq!(p.ssid, 1);
        assert_eq!(p.comment, comment);
        assert!((p.lat - 52.25).abs() < 1e-6 && (p.lon + 1.5).abs() < 1e-6);
        assert_eq!(p.alt_m, 30128.0); // half precision
        // soft: the length then the body, with 3 % of the body bits flipped
        let mut bits: Vec<f32> = Vec::new();
        let lb = (body.len() as u16).to_le_bytes();
        for &x in lb.iter().chain(&body) {
            for k in (0..8).rev() {
                bits.push(if (x >> k) & 1 != 0 { 1.0 } else { -1.0 });
            }
        }
        let mut r = crate::common::Rng::new(3);
        for v in bits[16..].iter_mut() {
            if r.uni() < 0.03 {
                *v = -*v * 0.3;
            }
        }
        let q = decode_soft(&bits).expect("soft");
        assert_eq!(q, p);
    }
    assert_eq!(half_to_float(float_to_half(12.5)), 12.5);
}
