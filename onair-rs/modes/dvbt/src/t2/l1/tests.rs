// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn sample() -> (L1Pre, L1Post) {
    let pre = L1Pre {
        s2: 1 << 1,
        guard_interval: 2,
        l1_mod: 1,
        pilot_pattern: 6,
        cell_id: 0x1234,
        network_id: 0x3085,
        system_id: 0x8001,
        num_frames: 2,
        num_data_syms: 59,
        num_rf: 1,
        version: 2,
        post_scrambled: 1,
        ..Default::default()
    };
    let post = L1Post {
        sub_slices: 1,
        num_plp: 1,
        rf: vec![(0, 522_000_000)],
        plps: vec![PlpConf {
            id: 0,
            kind: 1,
            payload_type: 3,
            cod: 2,
            modulation: 2,
            fec_type: 1,
            num_blocks_max: 40,
            frame_interval: 1,
            ..Default::default()
        }],
        dynamic: vec![PlpDyn {
            id: 0,
            start: 0,
            num_blocks: 38,
            reserved2: 0,
        }],
        ..Default::default()
    };
    (pre, post)
}

#[test]
fn l1_roundtrip() {
    for l1_mod in 0..4 {
        for n_p2 in [1usize, 2, 8] {
            let (mut pre, post) = sample();
            pre.l1_mod = l1_mod;
            let post_cells_v = encode_post(&mut pre, &post, n_p2, false);
            let pre_cells = encode_pre(&pre);
            assert_eq!(pre_cells.len(), 1840);
            let n0 = vec![0.05f32; 4000];
            let (r, got) = decode_pre(&pre_cells, &n0);
            assert!(r.ok, "{r:?}");
            let got = got.unwrap();
            assert_eq!(got, pre);
            assert_eq!(post_cells(&got, n_p2), Some(post_cells_v.len()));
            let (r, p) = decode_post(&post_cells_v, &n0, &got, n_p2, false);
            assert!(r.ok, "mod {l1_mod} p2 {n_p2} {r:?}");
            let p = p.unwrap();
            assert_eq!(p.plps, post.plps);
            assert_eq!(p.dynamic, post.dynamic);
        }
    }
}

#[test]
fn p2_roundtrip() {
    for n_p2 in [1usize, 2, 4] {
        let c_p2 = 1000;
        let stream: Vec<Complex32> = (0..n_p2 * c_p2)
            .map(|i| Complex32::new(i as f32, 0.0))
            .collect();
        let s = p2_distribute(&stream, n_p2, c_p2, 1840, 300);
        assert_eq!(p2_gather(&s, n_p2, c_p2, 1840, 300), stream);
    }
}
