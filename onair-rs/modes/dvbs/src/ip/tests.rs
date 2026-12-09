// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Ported from `core/src/dvbs/dvbs_ip.cpp`, which was adapted from DecSAT by Arclamp (CasualArclamp),
// <https://github.com/CasualArclamp/DecSAT>, GPL-3.0-or-later (crates decsat-gse and decsat-ip); see THIRD_PARTY.md.

use super::*;

fn dg(n: usize, seed: u8) -> Vec<u8> {
    let payload: Vec<u8> = (0..n)
        .map(|i| (i as u8).wrapping_mul(31).wrapping_add(seed))
        .collect();
    build_udp_v4([10, 0, 0, 1], [239, 1, 2, 3], 5000, 6000, &payload, true)
}

#[test]
fn udp_and_fragments() {
    let d = dg(3000, 7);
    let i = parse_ip(&d).unwrap();
    assert_eq!(udp_checksum_ok(&d, &i), Some(true));
    assert_eq!(udp_payload(&d, &i).unwrap().2.len(), 3000);
    let mut fr = fragment_ipv4(&d, 1000);
    fr.reverse();
    let mut r = Reassembler::default();
    let mut got = None;
    for f in &fr {
        let fi = parse_ip(f).unwrap();
        if let Some(x) = r.push(f, &fi) {
            got = Some(x);
        }
    }
    assert_eq!(got.unwrap(), d);
}

#[test]
fn mpe_and_ule_round_trip() {
    let dgs: Vec<Vec<u8>> = (0..20).map(|k| dg(50 + 97 * k, k as u8)).collect();
    let mut cc = 0;
    let mut ts = Vec::new();
    for d in &dgs {
        ts.extend(packetize_section(
            0x123,
            &mut cc,
            &build_mpe_section([1, 2, 3, 4, 5, 6], d),
        ));
    }
    let mut m = MpeExtractor::new();
    let mut out = Vec::new();
    for p in &ts {
        m.packet(p, &mut out);
    }
    assert_eq!(out, dgs);
    let sndus: Vec<Vec<u8>> = dgs
        .iter()
        .map(|d| build_ule_sndu(0x0800, d, None))
        .collect();
    let mut cc = 0;
    let ts = packetize_ule(0x200, &mut cc, &sndus);
    let mut u = UleExtractor::new();
    let mut out = Vec::new();
    for p in &ts {
        u.packet(p, &mut out);
    }
    assert_eq!(out, dgs[2..].to_vec());
}
