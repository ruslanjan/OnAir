// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn bits_round_trip() {
    let f = BeaconFields {
        callsign: "LY2ABC/P".into(),
        grid: "KO24pq".into(),
        lat: 54.687,
        lon: 25.279,
        power_dbm: 20.0,
        link_quality: 7,
        ..BeaconFields::default()
    };
    let (g, t) = decode_bits(&encode_bits(&f, "hello")).unwrap();
    assert_eq!(
        (g.callsign.as_str(), g.grid.as_str(), t.as_str()),
        ("LY2ABC/P", "KO24pq", "hello")
    );
    assert!((g.lat - 54.687).abs() < 1e-4 && (g.lon - 25.279).abs() < 1e-4);
    assert_eq!(encode_bits(&f, "").len(), HEADER_BITS);
    assert!(
        encode_bits(
            &BeaconFields {
                grid: "XX".into(),
                ..f.clone()
            },
            ""
        )
        .is_empty()
    );
    let coded = conv_encode(&encode_bits(&f, ""));
    let soft: Vec<f32> = coded
        .iter()
        .map(|&c| if c == 0 { 1.0 } else { -1.0 })
        .collect();
    assert_eq!(
        decode_bits(&viterbi(&soft, HEADER_BITS + 6, HEADER_BITS)).map(|x| x.0),
        Some(g)
    );
}
