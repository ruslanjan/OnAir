// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn frame_round_trip() {
    let mut fs = FrameSetup {
        bs: Bootstrap {
            preamble_structure: 10,
            bsr_coefficient: 2,
            ..Default::default()
        },
        l1_detail_mode: 2,
        guard_code: 5,
        num_symbols: 12,
        sbs_null_cells: 16,
        time_sec: 1_800_000_000,
        ..Default::default()
    };
    let p = FramePlp {
        id: 1,
        fec_type: 1,
        modulation: 0,
        cod: 6,
        bb_packets: Vec::new(),
    };
    let bicm = bicm_for(plp_bicm(&p).unwrap()).unwrap();
    let bytes = bicm.k_payload() / 8;
    let mut p2 = p.clone();
    p2.bb_packets = (0..2)
        .map(|k| crate::bb::make_bb_packet(bytes, &[k as u8 + 7; 100], Some(0)).0)
        .collect();
    let (x, _free) = build_frame(&fs, std::slice::from_ref(&p2)).expect("frame");
    let r = decode_frame(&x, &fs.bs);
    assert!(r.ok);
    assert_eq!(r.preamble.detail.as_ref().unwrap().time_sec, 1_800_000_000);
    let pr = &r.plps[0];
    assert_eq!(pr.ok, vec![true, true]);
    assert_eq!(pr.packets, p2.bb_packets);
    fs.num_symbols = 1; // too small: the build fails, nothing panics
    assert!(build_frame(&fs, &[p2]).is_none());
}
