// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Port of `core/src/cubesat/cubesat_proto.cpp` and `cubesat_more.cpp`, re-implemented there after gr-satellites (Daniel Estevez EA4GPZ
// and contributors, GPL-3.0-or-later: u482c_decode, ccsds_concatenated_deframer, usp_deframer, ngham_deframer, mobitex_deframer,
// tubix20_reframer) and ngham.c of the NGHam reference code (Jon Petter Skagmo LA3JPA, LGPL-3.0).

use super::*;

fn rnd(n: usize, seed: u64) -> Vec<u8> {
    let mut s = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1;
    (0..n)
        .map(|_| {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            (s >> 32) as u8
        })
        .collect()
}

#[test]
fn ax100_and_ccsds() {
    let csp = build_csp(
        &CspHeader {
            prio: 2,
            src: 1,
            dst: 10,
            dport: 31,
            sport: 0,
            flags: 0,
        },
        b"hello",
    );
    let a = ax100_mode5_encode(&csp);
    let lf = golay_decode(u32::from_be_bytes([0, a[4], a[5], a[6]])).unwrap();
    let mut body = a[7..].to_vec();
    body[3] ^= 0x11;
    let (got, e) = ax100_mode5_decode(&body, lf & 0xF00).unwrap();
    assert_eq!((got.as_slice(), e), (csp.as_slice(), Some(1)));
    assert_eq!(parse_csp(&got).unwrap().dport, 31);
    let m6 = ax100_mode6_encode(&csp);
    assert_eq!(ax100_mode6_decode(&m6).unwrap().0, csp);
    let c = ccsds_encode(b"ccsds", 100);
    assert_eq!(c.len(), 104);
    let (d, _) = ccsds_decode(&c[4..]).unwrap();
    assert_eq!(&d[..5], b"ccsds");
}

#[test]
fn u482c_round_trips() {
    for flags in [
        U482C_RS | U482C_SCRAMBLER,
        U482C_CONV | U482C_RS | U482C_SCRAMBLER,
        U482C_CONV,
        0,
    ] {
        let p = rnd(60, flags as u64);
        let a = u482c_encode(&p, flags);
        let (got, _, fl) = u482c_decode(&a[4..]).unwrap();
        assert_eq!(got, p);
        assert_eq!(fl, flags);
    }
}

#[test]
fn ngham_round_trips() {
    for len in [5usize, 28, 29, 100, 220] {
        let p = rnd(len, len as u64);
        let a = ngham_encode(&p, 5, true);
        let mut b = a[4..].to_vec();
        b[10] ^= 0x42;
        b[1] ^= 0x01;
        let (got, e, f) = ngham_decode(&b).unwrap();
        assert_eq!((got, e, f), (p, 1, 5));
    }
}

#[test]
fn concat_and_usp() {
    let p = ConcatParams {
        frame_size: 446,
        interleave: 2,
        ..ConcatParams::default()
    };
    let d = rnd(446, 4);
    let blk = concat_block(&d, &p);
    assert_eq!(ccsds_concat_decode(&blk, &p).unwrap(), (d, 0));
    let ax = rnd(100, 8);
    let s = usp_encode(&ax);
    let soft: Vec<f32> = s[64..]
        .iter()
        .map(|&b| if b != 0 { 1.0 } else { -1.0 })
        .collect();
    assert_eq!(usp_frame_symbols(&soft), soft.len());
    let (got, e, dl) = usp_decode(&soft).unwrap();
    assert_eq!((got, e, dl), (ax, 0, 223));
}

#[test]
fn mobitex_round_trips() {
    for variant in [
        MobitexVariant::Default,
        MobitexVariant::Beesat1,
        MobitexVariant::Beesat9,
    ] {
        let nb = if variant == MobitexVariant::Beesat9 {
            32
        } else {
            5
        };
        let f = MobitexFrame {
            control: [0x20, 0x02],
            callsign: if variant == MobitexVariant::Beesat1 {
                String::new()
            } else {
                "DP0TBB".into()
            },
            blocks: (0..nb).map(|b| rnd(18, b as u64 + 1)).collect(),
            ..MobitexFrame::default()
        };
        let a = mobitex_encode(&f, true, variant);
        let mut body = a[2..].to_vec();
        for i in (40..body.len() * 8).step_by(37) {
            body[i / 8] ^= 0x80 >> (i % 8);
        }
        let g = mobitex_decode(&body, variant).unwrap();
        assert_eq!(g.blocks, f.blocks);
        assert_eq!(g.callsign, f.callsign);
        assert!(g.block_ok.iter().all(|&o| o));
        assert!(g.bit_errors > 0);
    }
}
