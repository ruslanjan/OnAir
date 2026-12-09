// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn table_and_calls() {
    assert_eq!(decode_symbol(".-.-."), Some("<AR>"));
    assert_eq!(encode_symbol("="), Some("-...-"));
    assert_eq!(
        tokenize("cq <ar>  k"),
        vec!["C", "Q", " ", "<AR>", " ", "K"]
    );
    for c in [
        "LY2ABC",
        "K1ABC",
        "9A1AA",
        "DL1XYZ/P",
        "G4ABC",
        "OK1XX",
        "EA8/DL1XYZ",
    ] {
        assert!(is_callsign(c), "{c}");
    }
    for c in ["CQ", "599", "TEST", "NAME", "ABCDEF"] {
        assert!(!is_callsign(c), "{c}");
    }
}

#[test]
fn timing_reads_clean_keying() {
    let mut t = Timing::default();
    let dot = 60.0;
    for _ in 0..3 {
        for tok in tokenize("PARIS PARIS ") {
            if tok == " " {
                t.space(7.0 * dot);
                continue;
            }
            let code = encode_symbol(&tok).unwrap();
            for (i, c) in code.chars().enumerate() {
                if i > 0 {
                    t.space(dot);
                }
                t.mark(if c == '.' { dot } else { 3.0 * dot });
            }
            t.space(3.0 * dot);
        }
    }
    t.idle(1000.0);
    let s = t.take();
    assert!(s.contains("PARIS PARIS"), "{s}");
    assert!((t.wpm() - 20.0).abs() < 1.0);
}
