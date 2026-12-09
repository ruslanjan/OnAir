// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Layout, CRC, masks and message meanings follow OP25 (boatbod, GPL-3) and trunk-recorder (GPL-3),
// credited in THIRD_PARTY.md.

use super::*;

#[test]
fn osw_roundtrip_and_repair() {
    let o = Osw {
        addr: 0x1230,
        group: true,
        cmd: 0x10,
    };
    let mut b = encode_payload(&o);
    assert_eq!(decode_payload(&b), Some((o, 0)));
    b[19 * 2 + 3] ^= 1; // an information bit
    let r = decode_payload(&b);
    assert!(r.is_some_and(|(x, _)| x == o));
}
