// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Message layouts follow TIA/EIA TSB-69.3 as implemented in DSD-FME's edacs-fme.c and US 7,546,135 B2
// (credited in THIRD_PARTY.md); no code of them is copied.

use super::*;

#[test]
fn roundtrip() {
    for ext in [false, true] {
        let l = Layout {
            extended: ext,
            esk: 0,
        };
        let m = Msg {
            typ: MsgType::GroupAssign,
            lcn: 3,
            gid: 777,
            lid: 4321,
            source: 4321,
            ..Msg::default()
        };
        let (a, b) = build(&m, &l);
        let p = parse(a, b, &l);
        assert_eq!(
            (p.typ, p.lcn, p.gid, p.lid),
            (MsgType::GroupAssign, 3, 777, 4321)
        );
    }
    let f = encode_frame(0x1234567, 0xABCDEF0);
    let (v, d) = vote(&f[48..168]);
    assert!(bch_ok(v) && d == 0 && (v >> 12) as u32 == 0x1234567);
}
