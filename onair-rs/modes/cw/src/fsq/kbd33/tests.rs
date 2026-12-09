// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn varicode_round_trip() {
    let text = "cq de LY2ABC: 73, test 123 [ok]";
    let tones = tone_sequence(text, 5, 0);
    let mut d = CharDecoder::default();
    let mut out = String::new();
    for w in tones.windows(2) {
        if let Some(c) = d.push((w[1] - w[0] - 1).rem_euclid(TONES))
            && c > 0
        {
            out.push(c as u8 as char);
        }
    }
    let c = d.flush();
    if c > 0 {
        out.push(c as u8 as char);
    }
    assert_eq!(out, text);
    assert_eq!(crc8hex("123456789"), "f4");
}
