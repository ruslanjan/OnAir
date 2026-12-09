// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn hex(h: &Hash32) -> String {
    h.iter().map(|b| format!("{b:02x}")).collect()
}

#[test]
fn hashes_and_messages() {
    assert_eq!(
        hex(&blake2s256(b"abc")),
        "508c5e8c327c14e2e1a72ba34eeb452f37458b209ed63a294d999b4c86675982"
    );
    assert_eq!(
        hex(&blake2s256(b"")),
        "69217a3079908094e11121d042354a7c1f55b6482ca1a51e1b250dfd1ed0eef9"
    );
    assert_eq!(
        hex(&sha256(b"abc")),
        "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
    );
    let long = vec![7u8; 200];
    assert_ne!(blake2s256(&long), blake2s256(&long[..199]));
    let o = OpenMsg {
        session: 5,
        call_tx: "ONAIR".into(),
        call_rx: "CQ".into(),
        file_name: "/tmp/a.txt".into(),
        payload_size: 9,
        ..OpenMsg::default()
    };
    let d = decode_open(&encode_open(&o)).unwrap();
    assert_eq!(d.file_name, "a.txt");
    let f = FinishMsg {
        session: 5,
        payload_size: 9,
        hash: [3; 32],
        ..FinishMsg::default()
    };
    assert_eq!(decode_finish(&encode_finish(&f)), Some(f));
    assert_eq!(safe_name("../../etc/passwd"), "passwd");
    assert_eq!(safe_name("con.txt"), "_con.txt");
    assert_eq!(safe_name("..."), "received.bin");
}
