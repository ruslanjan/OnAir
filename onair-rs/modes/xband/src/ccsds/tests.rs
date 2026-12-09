// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// CCSDS pieces, copied from the wxsat crate (modes/wxsat/src/ccsds.rs; port of core/src/meteor/meteor_proto.cpp's
// frame layer, core/src/hrpt/hrpt_proto.cpp's Viterbi and core/src/ccsds/ccsds_rice.cpp), with the Rice coder's
// plain CCSDS 121 bit stream (no byte alignment between reference sample intervals, as VIIRS sends it) added:
// the randomiser, Reed-Solomon (255,223) in the dual or the conventional basis, the K = 7 r = 1/2
// convolutional code and a soft Viterbi decoder, a bit deframer, CRC-16, space packets across
// M_PDU zones (both directions) and the CCSDS 121 Rice coder.

use super::*;
use crate::util::Rng;

#[test]
fn pn_starts_right() {
    let mut b = [0u8; 4];
    pn_xor(&mut b);
    assert_eq!(b, [0xFF, 0x48, 0x0E, 0xC0]);
}

#[test]
fn rs_corrects_16_both_bases() {
    let mut rng = Rng::new(3);
    for dual in [false, true] {
        let data: Vec<u8> = (0..223).map(|_| rng.next_u64() as u8).collect();
        let par = rs_encode(&data, dual);
        let mut cw = [0u8; 255];
        cw[..223].copy_from_slice(&data);
        cw[223..].copy_from_slice(&par);
        let clean = cw;
        assert_eq!(rs_decode(&mut cw.clone(), dual), Some(0));
        for k in 0..16 {
            cw[(k * 37 + 5) % 255] ^= (k as u8).wrapping_mul(7) | 1;
        }
        assert_eq!(rs_decode(&mut cw, dual), Some(16));
        assert_eq!(cw, clean);
        for k in 0..20 {
            cw[(k * 11 + 1) % 255] ^= 0x5A;
        }
        let before = cw;
        assert_eq!(rs_decode(&mut cw, dual), None);
        assert_eq!(cw, before);
    }
}

#[test]
fn frame_round_trip() {
    let data: Vec<u8> = (0..892).map(|i| (i * 7) as u8).collect();
    let mut f = encode_frame(&data, 4, false);
    f[100] ^= 0xFF;
    f[700] ^= 0x01;
    let mut out = vec![0u8; 892];
    assert_eq!(decode_frame(&f[4..], 4, false, &mut out), Some(2));
    assert_eq!(out, data);
}

#[test]
fn viterbi_decodes_noisy_stream() {
    let mut rng = Rng::new(9);
    let bits: Vec<u8> = (0..4000).map(|_| (rng.next_u64() & 1) as u8).collect();
    let mut e = ConvEncoder::new(false);
    let mut v = Viterbi::new();
    for &b in &bits {
        let (a, c) = e.push(b);
        let na = (if a == 1 { 40.0 } else { -40.0 }) + 25.0 * rng.gauss();
        let nc = (if c == 1 { 40.0 } else { -40.0 }) + 25.0 * rng.gauss();
        v.push(na as i32, nc as i32);
    }
    v.flush();
    let errs = v
        .out()
        .iter()
        .zip(&bits)
        .take(3950)
        .filter(|(a, b)| a != b)
        .count();
    let pos: Vec<usize> = v
        .out()
        .iter()
        .zip(&bits)
        .enumerate()
        .filter(|(_, (a, b))| a != b)
        .map(|(i, _)| i)
        .collect();
    assert!(errs < 5, "{errs} {pos:?} {}", v.out().len());
}

#[test]
fn packets_through_zones() {
    let mut mux = PacketMux::new(100);
    for k in 0..20u16 {
        mux.add(64 + k % 3, 3, k, &vec![k as u8; 30 + k as usize * 7]);
    }
    mux.flush();
    let mut d = PacketDemux::default();
    let mut out = Vec::new();
    let mut c = 0u32;
    while let Some((fhp, z)) = mux.next() {
        d.push(c, 1 << 24, fhp, &z, &mut out);
        c += 1;
    }
    assert_eq!(out.len(), 20);
    assert_eq!(out[19].data, vec![19u8; 30 + 19 * 7]);
}

#[test]
fn rice_round_trip() {
    let p = RiceParams {
        bits_per_sample: 8,
        block_size: 16,
        rsi_blocks: 7,
        preprocess: true,
        byte_align_rsi: true,
    };
    let mut rng = Rng::new(1);
    let line: Vec<u16> = (0..100)
        .map(|x| {
            if x < 40 {
                0
            } else {
                (x * 2 + (rng.next_u64() % 5) as usize) as u16
            }
        })
        .collect();
    let enc = rice_encode(&line, &p);
    let dec = rice_decode(&enc, &p, 100);
    assert_eq!(dec, line);
    assert!(rice_decode(&[0xFF; 3], &p, 100).len() <= 100);
}
