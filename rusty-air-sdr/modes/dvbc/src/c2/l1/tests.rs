// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub fn sample() -> L1Part2 {
    L1Part2 {
        network_id: 0x3001,
        system_id: 1,
        start_frequency: 155_000 - 1704,
        bandwidth: 284,
        guard_interval: 1,
        frame_length: 448,
        slices: vec![L1DataSlice {
            id: 1,
            tune_pos: 142,
            offset_left: -142,
            offset_right: 142,
            plps: vec![L1Plp {
                id: 1,
                plp_type: 2,
                payload_type: 3,
                fec_type: 1,
                modulation: 3,
                cod: 2,
                ts_id: 1,
                on_id: 1,
                start: 1234,
                ..Default::default()
            }],
            ..Default::default()
        }],
        notches: vec![L1Notch {
            start: 70,
            width: 3,
            reserved3: 0,
        }],
        version: 1,
        ..Default::default()
    }
}

#[test]
fn l1_roundtrip() {
    let l1 = sample();
    assert_eq!(unpack_l1(&pack_l1(&l1)).as_ref(), Some(&l1));
    for ti in 0..4 {
        let c = encode_l1(&l1, ti).expect("encode");
        let n0: Vec<Vec<f32>> = c.rows.iter().map(|r| vec![0.01; r.len()]).collect();
        let d = decode_l1(&c.header, &c.rows, &n0);
        assert_eq!(d.as_ref(), Some(&l1), "ti {ti}");
    }
}
