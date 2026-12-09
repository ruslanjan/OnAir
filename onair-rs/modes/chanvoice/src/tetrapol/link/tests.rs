// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn blocks_and_hdlc() {
    let si = SysInfo {
        country: 33,
        system_id: 7,
        loc_area: 101,
        bn_id: 2,
        bs_id: 18,
        rsw_id: 3,
        u_scramble: 5,
        ..SysInfo::default()
    };
    let t = build_sys_info(&si);
    let nb = ui_block_bytes(t.len());
    let b = build_hdlc(0, 7, 0xfff, CMD_UI, &ui_info(&t, nb), nb);
    assert!(fcs_ok(&b));
    let fr = block_frames(&b, 5, 0);
    assert_eq!(fr.len(), 4);
    let mut a = BlockAssembler::default();
    let mut got = None;
    for (i, f) in fr.iter().enumerate() {
        // lose the second frame: the parity frame repairs it
        if let Some(x) = a.push(f, i != 1) {
            got = Some(x);
        }
    }
    let got = got.unwrap();
    assert_eq!(got, b);
    let h = parse_hdlc(&got).unwrap();
    let ts = tsdu_of(&h).unwrap();
    let p = parse_sys_info(&ts).unwrap();
    assert_eq!(
        (p.country, p.system_id, p.bs_id, p.rsw_id, p.loc_area),
        (33, 7, 18, 3, 101)
    );
}
