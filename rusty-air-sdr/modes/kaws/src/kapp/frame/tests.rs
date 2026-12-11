// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn header_and_layer() {
    for p in &PROFILES {
        assert_eq!(
            kris::ldpc_k(BLOCK_N, p.rate),
            Some(p.info_bits()),
            "P{}",
            p.id
        );
    }
    let h = Header {
        callsign: "LY2/AB".into(),
        profile: 4,
        blocks: 3,
        seq: 9,
        flags: FLAG_FINAL,
    };
    let b = header_info_bits(&h);
    assert_eq!(parse_header_bits(&b), Some(h));
    assert_eq!(header_symbols(&Header::default()).len(), HDR_SYMS);
    let mut a = Assembly::default();
    a.add(4, true, b"efg");
    assert!(!a.complete());
    a.add(0, false, b"abcd");
    assert!(a.complete());
    assert_eq!(a.message(), b"abcdefg");
    let blk = pack_arq_block(1000, true, b"xyz", 20).unwrap();
    assert_eq!(unpack_arq_block(&blk), Some((1000, true, &b"xyz"[..])));
}
