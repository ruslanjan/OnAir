// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn bw1_pdus() {
    let v = tm_pdu(0, 2, (5 << 5) | 3, (17 << 5) | 3, 7);
    let p = bw1_parse(v);
    assert!(p.crc_ok && p.typ == "TM_REQUEST", "{p:?}");
    assert!(p.text.contains("LDL 64 bytes"), "{}", p.text);
    assert!(bw1_parse(hdl_ack_pdu(0b101)).crc_ok);
    assert!(bw1_parse(hdl_eom_pdu()).crc_ok);
    let mut s: Vec<f32> = bw1_encode(v)
        .iter()
        .map(|&b| if b != 0 { -1.0 } else { 1.0 })
        .collect();
    s[10] = -s[10];
    s[90] = -s[90];
    assert_eq!(bw1_decode(&s), v);
    assert!(bw3_decodable(64) && bw3_decodable(128));
}
