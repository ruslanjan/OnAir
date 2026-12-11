// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The layers above the demodulator, both directions (port of core/src/xband/xband_proto.cpp and the
// Reed-Solomon of core/src/ccsds/ccsds_tm.cpp): the CADU (sync word, randomiser, Reed-Solomon with
// interleave and shortening), the transfer frame header (AOS or TM), M_PDU to space packet reassembly
// and the packer of the test signal. Layouts from SatDump's pipelines (GPL-3.0, Copyright Aang23 and
// contributors), as the C++ has them.

use super::*;
use crate::link::ALL;
use crate::util::Rng;

#[test]
fn rs_codes_correct_and_refuse() {
    let mut rng = Rng::new(4);
    for (e, n) in [(16, 255), (8, 252), (8, 255), (16, 200)] {
        let rs = Rs::new(e, n);
        for dual in [true, false] {
            let mut cw: Vec<u8> = (0..n).map(|_| rng.next_u64() as u8).collect();
            rs.encode(&mut cw, dual);
            let clean = cw.clone();
            assert_eq!(rs.decode(&mut cw.clone(), dual), Some(0));
            for k in 0..e {
                cw[(k * 37 + 3) % n] ^= (k as u8) | 1;
            }
            assert_eq!(rs.decode(&mut cw, dual), Some(e), "{e} {n}");
            assert_eq!(cw, clean);
            for k in 0..e + 4 {
                cw[(k * 11 + 1) % n] ^= 0x5A;
            }
            let before = cw.clone();
            assert_eq!(rs.decode(&mut cw, dual), None);
            assert_eq!(cw, before);
        }
    }
}

#[test]
fn randomiser_matches_ccsds() {
    assert_eq!(&randomiser(4)[..], &[0xFF, 0x48, 0x0E, 0xC0]);
}

#[test]
fn cadu_round_trip_every_link() {
    let mut rng = Rng::new(8);
    for p in ALL {
        let l = p.link();
        if l.cadu == 0 {
            continue;
        }
        let c = Cadu::new(l);
        let mut f: Vec<u8> = (0..l.cadu).map(|_| rng.next_u64() as u8).collect();
        c.encode(&mut f);
        let mut g = f.clone();
        c.encode(&mut g);
        let mut d = f.clone();
        if l.rs_i > 0 {
            d[50] ^= 0x33;
        }
        let want = if l.rs_i > 0 { 1 } else { 0 };
        assert_eq!(c.decode(&mut d), Some(want), "{}", l.name);
        // decode(encode(x)) gives x back on the data bytes
        let mut again = d.clone();
        c.encode(&mut again);
        assert_eq!(again, f, "{}", l.name);
    }
}

#[test]
fn words_round_trip() {
    let w: Vec<u16> = (0..9).map(|i| (i * 457 % 4096) as u16).collect();
    let mut b = vec![0u8; 14];
    pack12(&w, &mut b);
    let mut o = vec![0u16; 9];
    unpack12(&b, 9, &mut o);
    assert_eq!(o, w);
    let w: Vec<u16> = (0..9).map(|i| (i * 457 % 1024) as u16).collect();
    let mut b = vec![0u8; 12];
    pack10(&w, &mut b);
    unpack10(&b, 9, &mut o);
    assert_eq!(o, w);
}
