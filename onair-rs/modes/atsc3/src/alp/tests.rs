// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::bb::{make_bb_packet, parse_bb_header};

fn ip(n: usize, seed: u8) -> AlpPacket {
    AlpPacket {
        ptype: ALP_IPV4,
        data: (0..n)
            .map(|i| (i as u8).wrapping_mul(7).wrapping_add(seed))
            .collect(),
        ..Default::default()
    }
}

#[test]
fn reassembly_across_baseband_packets() {
    let pk = vec![ip(30, 1), ip(3000, 2), ip(700, 3), ip(1, 4)];
    let mut stream = Vec::new();
    let mut starts = Vec::new();
    for p in &pk {
        starts.push(stream.len());
        stream.extend(alp_single(p));
    }
    let mut seg = AlpPacket {
        ptype: ALP_SIGNALING,
        signaling_type: 1,
        ..ip(5000, 9)
    };
    seg.ptype = ALP_SIGNALING;
    for s in alp_segments(&seg, 1500) {
        starts.push(stream.len());
        stream.extend(s);
    }
    let ts: Vec<u8> = (0..188 * 3)
        .map(|i| if i % 188 == 0 { 0x47 } else { i as u8 })
        .collect();
    starts.push(stream.len());
    stream.extend(alp_ts(&ts, 0));
    let conc = vec![ip(20, 5), ip(40, 6), ip(33, 7)];
    starts.push(stream.len());
    stream.extend(alp_concatenate(&conc));
    let mut r = AlpReassembler::default();
    let mut out = Vec::new();
    let room = 400;
    let mut pos = 0;
    while pos < stream.len() {
        let ptr = starts
            .iter()
            .find(|&&s| s >= pos && s < pos + room)
            .map(|s| s - pos);
        let (bb, used) = make_bb_packet(room + 2, &stream[pos..], ptr);
        let h = parse_bb_header(&bb).unwrap();
        r.push(
            &bb[h.header_bytes..h.header_bytes + used],
            h.pointer,
            &mut out,
        );
        pos += used;
    }
    let mut want = pk.clone();
    want.push(seg);
    want.push(AlpPacket {
        ptype: ALP_TS,
        data: ts,
        ..Default::default()
    });
    want.extend(conc);
    assert_eq!(out.len(), want.len());
    for (a, b) in out.iter().zip(&want) {
        assert_eq!(a.data, b.data);
        assert_eq!(a.ptype, b.ptype);
    }
    assert_eq!(r.errors, 0);
}

#[test]
fn garbage_does_not_panic() {
    let mut r = AlpReassembler::default();
    let mut out = Vec::new();
    let mut s = 1u32;
    for _ in 0..2000 {
        let v: Vec<u8> = (0..97)
            .map(|_| {
                s = s.wrapping_mul(1103515245).wrapping_add(12345);
                (s >> 16) as u8
            })
            .collect();
        r.push(&v, (s % 120) as usize, &mut out);
        let _ = alp_parse(&v);
    }
}
