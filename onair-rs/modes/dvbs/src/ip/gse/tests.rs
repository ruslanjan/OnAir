// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Ported from `core/src/dvbs/dvbs_ip.cpp`, adapted there from DecSAT by Arclamp (CasualArclamp), GPL-3.0-or-later
// (crate decsat-gse), which credits dontlookup's parsers (MIT) for the two GSE variants. See THIRD_PARTY.md.

use super::*;
use crate::ip::build_udp_v4;

#[test]
fn encapsulate_and_decode_all_variants() {
    for (vi, v) in VARIANTS.iter().enumerate() {
        let dgs: Vec<Vec<u8>> = (0..40)
            .map(|k| {
                let pl: Vec<u8> = (0..(30 + 211 * k) % 3000)
                    .map(|i| (i * 7 + k) as u8)
                    .collect();
                build_udp_v4([10, 0, 0, 2], [239, 0, 0, k as u8], 1000, 2000, &pl, true)
            })
            .collect();
        let mut enc = GseEncapsulator::new(*v);
        for (k, d) in dgs.iter().enumerate() {
            let l = if k % 3 == 0 {
                Label::six([2, 0, 0, 0, 0, k as u8])
            } else {
                Label::default()
            };
            enc.push(0x0800, l, d.clone());
        }
        let mut g = GseIp::new();
        g.forced = Some(vi);
        let mut out = Vec::new();
        let mut fields = 0;
        while enc.queued() > 0 && fields < 1000 {
            let f = enc.fill(1500);
            g.data_field(&f, &mut out);
            fields += 1;
        }
        let got: Vec<Vec<u8>> = out.into_iter().map(|p| p.data).collect();
        assert_eq!(got, dgs, "variant {}", v.label());
        // and chosen automatically
        let mut enc = GseEncapsulator::new(*v);
        for d in &dgs {
            enc.push(0x0800, Label::default(), d.clone());
        }
        let mut g = GseIp::new();
        let mut out = Vec::new();
        while enc.queued() > 0 {
            let f = enc.fill(2000);
            g.data_field(&f, &mut out);
        }
        assert_eq!(g.chosen(), Some(vi), "variant {}", v.label());
    }
}

#[test]
fn bad_crc_dropped_and_garbage_safe() {
    let d = build_udp_v4([1, 1, 1, 1], [2, 2, 2, 2], 1, 2, &[5u8; 3000], false);
    let mut enc = GseEncapsulator::default();
    enc.push(0x0800, Label::default(), d);
    let mut f1 = enc.fill(1000);
    let f2 = enc.fill(1000);
    let f3 = enc.fill(1500);
    f1[500] ^= 1;
    let mut dec = GseDecoder::new(Variant::default());
    let mut out = Vec::new();
    for f in [&f1, &f2, &f3] {
        dec.data_field(f, false, &mut out);
    }
    assert!(out.is_empty());
    assert_eq!(dec.stats.crc_bad, 1);
    let mut s = 1u32;
    let mut g = GseIp::new();
    let mut h = HemDeframer::default();
    for len in [0usize, 1, 2, 3, 100, 7000] {
        let x: Vec<u8> = (0..len)
            .map(|_| {
                s ^= s << 13;
                s ^= s >> 17;
                s ^= s << 5;
                s as u8
            })
            .collect();
        for _ in 0..60 {
            let mut ipo = Vec::new();
            g.data_field(&x, &mut ipo);
            g.bbframe(&x, &mut ipo);
            let mut o = Vec::new();
            h.data_field(&x, (s & 0xFFFF) as u16, &mut o);
        }
    }
}
