// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn pasted_bits_and_hex() {
    let v = parse_pasted("0010 1101 1101 0100\nA5F0 3c\n101\n\nxyz\n");
    assert_eq!(v.len(), 2, "short lines are ignored");
    assert_eq!(bits_to_string(&v[0]), "0010110111010100");
    assert_eq!(bits_to_hex(&v[1]), "A5F03C");
    assert!(parse_pasted("").is_empty());
    // the bits go through the stages 4 to 6
    let sync = "0010110111010100";
    let frame = format!("{sync}{}", "1100101011110000".repeat(4));
    let a = analyse_bits(&parse_pasted(&format!("{frame}\n{frame}\n{frame}\n")), 0.0);
    assert_eq!(a.raw_bits.len(), 3);
    assert!(!a.log.is_empty());
}
