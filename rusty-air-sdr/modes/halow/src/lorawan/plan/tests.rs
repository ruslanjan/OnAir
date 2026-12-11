// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn roundtrip_data_and_join() {
    let b = Build {
        mtype: 4,
        dev_addr: 0x260B1234,
        fcnt: 7,
        fport: Some(10),
        frm: noise_bytes(11, 4),
        fopts: vec![0x06, 0x4F, 0x0A, 0x02],
        mic: 0x55AA55AA,
        adr: true,
        adr_ack_req: true,
        ..Build::default()
    };
    let f = parse(&build(&b));
    assert!(f.ok);
    assert_eq!(f.dev_addr, 0x260B1234);
    assert_eq!(f.fcnt, 7);
    assert_eq!(f.fport, 10);
    assert_eq!(f.frm_len, 11);
    assert_eq!(f.mic, 0x55AA55AA);
    assert_eq!(f.mac.len(), 2);
    assert_eq!(f.mac[0].name, "DevStatusAns");
    assert_eq!(f.mac[0].detail, "battery 31 %, margin 10 dB");
    assert_eq!(f.mac[1].name, "LinkCheckReq");
    assert_eq!(f.flags, "ADR, ADRAckReq");
    assert_eq!(f.addr_type, 0);
    assert_eq!(f.nwk_id, 0x13);
    let j = parse(&build_join_request(1, 0x70B3D57ED0123456, 0x4A2B, 9));
    assert!(j.ok && j.mtype == 0 && j.dev_eui == 0x70B3D57ED0123456 && j.dev_nonce == 0x4A2B);
    assert!(parse(&build_join_accept(17, 3)).ok);
    assert!(!parse(&[0x40, 1, 2]).ok);
    assert!(!parse(&[0x44, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]).ok);
    assert_eq!(plan_channels(US915).len(), 80);
    assert_eq!(select_channels(US915, 2, false).len(), 9);
}
