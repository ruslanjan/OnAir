// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frame layouts, sync words, scramblers and the GVAR format are taken from SatDump's plugins goes_support, gk2a_support,
// cubesat_support, spacex_support and resources/pipelines (https://github.com/SatDump/SatDump, GPL-3.0, Copyright Aang23 and
// contributors). Written for RustyAirSDR; see THIRD_PARTY.md.

use super::*;
use crate::links::{Profile, SBAND};

#[test]
fn frames_round_trip() {
    let mut links: Vec<Link> = SBAND.to_vec();
    links.extend(Profile::Cda.links());
    links.extend(Profile::Cdas.links());
    links.extend(Profile::Erminaz.links());
    for l in links {
        let mut f = vec![0u8; 4];
        for i in 0..info_bytes(&l) {
            f.push((i * 31 + 7) as u8);
        }
        encode_frame(&l, &mut f);
        assert_eq!(f.len(), l.frame_bytes(), "{}", l.id);
        let mut g = f.clone();
        if l.rs_i > 0 {
            g[10] ^= 0x55;
            g[l.frame_bytes() - 3] ^= 0x11;
        }
        let r = decode_frame(&l, &mut g);
        assert!(r.is_some(), "{}", l.id);
        for i in 0..info_bytes(&l).min(200) {
            assert_eq!(g[4 + i], (i * 31 + 7) as u8, "{} byte {i}", l.id);
        }
    }
}

#[test]
fn gvar_round_trip() {
    let pix = |ch: usize, y: usize, x: usize| ((x * 3 + y * 5 + ch * 7) & 0x3FF) as u16;
    let mut f = vec![0u8; GVAR_BYTES];
    gvar_build_frame(1, 77, &pix, 90, &mut f);
    gvar_scramble(&mut f);
    let b = gvar_header(&f);
    assert!(b.crc_ok);
    assert_eq!(b.id, 1);
    assert_eq!(gvar_counter(&f), Some(77));
    let mut ir: [Vec<u16>; 4] = Default::default();
    gvar_ir_pixels(&f, gvar_ir_words(&f), &mut ir);
    assert_eq!(ir[0][100], pix(0, 154, 100));
    assert_eq!(ir[1][100], pix(0, 155, 100));
    assert_eq!(ir[2][100], pix(1, 154, 100));
    gvar_build_frame(5, 12, &pix, 90, &mut f);
    gvar_scramble(&mut f);
    let mut px = vec![0u16; GVAR_VIS_WIDTH];
    gvar_vis_pixels(&f, &mut px);
    assert_eq!(gvar_counter(&f), Some(12));
    for x in [0, 1, 500, GVAR_VIS_WIDTH - 1] {
        assert_eq!(px[x], pix(4, 12 * 8 + 2, x));
    }
}

#[test]
fn cubesat_frames() {
    let payload: Vec<u8> = (0..64).map(|i| i as u8 * 3).collect();
    let mut out = [0u8; GEOSCAN_DATA];
    geoscan_build(&payload, &mut out);
    assert!(geoscan_frame(&mut out));
    assert_eq!(&out[..64], &payload[..]);
    let p: [u8; 35] = core::array::from_fn(|i| i as u8);
    let mut f = lucky7_build(&p);
    assert!(lucky7_frame(&mut f));
    assert_eq!(&f[2..37], &p[..]);
    let s = spino_build(&[0xAA; 16], &[1, 2, 3, 4, 5]);
    let mut d = SpinoDeframer::default();
    let mut got = None;
    for b in [0u8; 8].iter().chain(s.iter()) {
        for k in (0..8).rev() {
            if let Some(f) = d.push((b >> k) & 1) {
                got = Some(f);
            }
        }
    }
    assert_eq!(got.unwrap()[18..23], [1, 2, 3, 4, 5]);
}
