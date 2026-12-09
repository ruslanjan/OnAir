// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn header_round_trip() {
    let h = Header {
        callsign: "LY1/KA".into(),
        width: 1920,
        height: 1080,
        levels: 5,
        top_plane: 11,
        profile: 2,
        layers: plan_layers(2, 10.0),
        decisions: 123_456_789,
    };
    assert_eq!(h.layers.len(), 8);
    let bits = header_info_bits(&h);
    assert_eq!(bits.len(), HEADER_INFO_BITS);
    assert_eq!(parse_header_bits(&bits), Some(h));
    assert_eq!(header_symbols(&Header::default()).len(), HEADER_DATA_SYMS);
}
