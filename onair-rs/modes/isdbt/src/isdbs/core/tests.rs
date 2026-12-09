// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn tmcc_round_trip_and_rs() {
    let s = [
        StreamCfg {
            modulation: TC8PSK23,
            slots: 36,
            ts_id: 0x4010,
        },
        StreamCfg {
            modulation: QPSK34,
            slots: 8,
            ts_id: 0x4011,
        },
        StreamCfg {
            modulation: BPSK12,
            slots: 4,
            ts_id: 0x4012,
        },
    ];
    let (t, _) = tmcc_from_streams(&s, 0).unwrap();
    let bits = tmcc_pack(&t);
    assert_eq!(tmcc_unpack(&bits), Some(t));
    let mut c = tmcc_encode(&bits);
    for k in [3, 77, 200, 333, 480] {
        c[k] ^= 1;
    }
    assert_eq!(tmcc_decode(&c), Some(bits));
}

#[test]
fn frame_code_round_trip() {
    let s = [
        StreamCfg {
            modulation: TC8PSK23,
            slots: 40,
            ts_id: 1,
        },
        StreamCfg {
            modulation: QPSK34,
            slots: 4,
            ts_id: 2,
        },
        StreamCfg {
            modulation: BPSK12,
            slots: 4,
            ts_id: 3,
        },
    ];
    let (t, _) = tmcc_from_streams(&s, 0).unwrap();
    let l = Layout::build(&t);
    assert!(l.ok);
    let gb: Vec<Vec<u8>> = l
        .groups
        .iter()
        .map(|g| {
            let n = g.count / slot_unit(g.modulation) * slot_active(g.modulation) * SLOT_BYTES;
            (0..n).map(|i| (i * 37 + g.first_slot) as u8).collect()
        })
        .collect();
    let tm = tmcc_encode(&tmcc_pack(&t));
    let mut enc = FrameEncoder::default();
    let mut fr = vec![Complex32::new(0.0, 0.0); FRAME_SYMS];
    enc.encode(&l, &header_bits(&tm, 0), &gb, &mut fr, burst_sequence());
    let mut br = vec![Branch::default(); l.total_steps];
    header_branches(&fr, &mut br, HEADER_BITS);
    for g in 0..l.groups.len() {
        let s0 = l.groups[g].step0;
        group_branches(&l, g, &fr, &mut br[s0..]);
    }
    let mut bits = vec![0u8; l.total_steps];
    let mut st = vec![0u8; l.total_steps + 1];
    viterbi(&br, Some(0), None, &[], &mut bits, Some(&mut st));
    // QPSK group bytes
    let g = 1;
    let s0 = l.groups[g].step0;
    let by: Vec<u8> = (0..20)
        .map(|k| {
            bits[s0 + 8 * k..s0 + 8 * k + 8]
                .iter()
                .fold(0, |v, &b| (v << 1) | b)
        })
        .collect();
    assert_eq!(&by[..], &gb[g][..20]);
    // TC8PSK: coded bits and the uncoded ones
    let s0 = l.groups[0].step0;
    let mut w = vec![0u8; 40];
    tc8_uncoded(&l, 0, &fr, &st[s0..], &bits[s0..], 0, 40, &mut w);
    for k in 0..10 {
        let mut v = 0u32;
        for q in 0..4 {
            v = (v << 2) | ((w[4 * k + q] as u32) << 1) | bits[s0 + 4 * k + q] as u32;
        }
        assert_eq!(v as u8, gb[0][k], "byte {k}");
    }
}
