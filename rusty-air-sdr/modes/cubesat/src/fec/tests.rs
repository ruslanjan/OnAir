// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Port of `core/src/cubesat/cubesat_proto.cpp`, `cubesat_more.cpp` and `core/src/mobitex/mobitex_fec.cpp` (after gr-satellites, Daniel
// Estevez EA4GPZ and contributors, GPL-3.0-or-later, and libfec's `encode_rs_ccsds`).

use super::*;

struct R(u64);
impl R {
    fn next(&mut self) -> u8 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 24) as u8
    }
}

#[test]
fn reed_solomon_corrects() {
    let mut r = R(9);
    for nr in [16usize, 32] {
        for k in [10usize, 100, 255 - nr] {
            let d: Vec<u8> = (0..k).map(|_| r.next()).collect();
            let mut cw = d.clone();
            cw.extend(rs_parity_n(&d, nr));
            let good = cw.clone();
            assert_eq!(rs_decode_n(&mut cw, nr), Some(0));
            for e in 0..nr / 2 {
                let p = (e * 37 + 3) % cw.len();
                cw[p] ^= 0x5A ^ e as u8;
            }
            assert_eq!(rs_decode_n(&mut cw, nr), Some(nr / 2));
            assert_eq!(cw, good);
        }
    }
    // dual basis round trip
    let d: Vec<u8> = (0..223).map(|_| r.next()).collect();
    let mut cw = d.clone();
    cw.extend(rs_parity_dual(&d));
    cw[5] ^= 1;
    cw[200] ^= 0xFF;
    assert_eq!(rs_decode_dual(&mut cw), Some(2));
    assert_eq!(&cw[..223], &d[..]);
    // too many errors: refused, left as it was
    let mut bad = cw.clone();
    for b in bad.iter_mut().take(40) {
        *b ^= 0x33;
    }
    let keep = bad.clone();
    assert_eq!(rs_decode_dual(&mut bad), None);
    assert_eq!(bad, keep);
}

#[test]
fn ccsds_sequence_and_golay() {
    let mut z = [0u8; 4];
    ccsds_randomize(&mut z);
    assert_eq!(z, [0xFF, 0x48, 0x0E, 0xC0]);
    for d in [0u32, 0x123, 0xFFF, 0x5A5] {
        let w = golay_encode(d);
        assert_eq!(golay_decode(w), Some(d));
        assert_eq!(golay_decode(w ^ 0x80_0101), Some(d));
    }
}

#[test]
fn viterbi_round_trip() {
    let mut r = R(3);
    let mut bits: Vec<u8> = (0..400).map(|_| r.next() & 1).collect();
    bits.extend([0u8; 6]);
    for kind in [
        ConvKind::Ccsds,
        ConvKind::NasaDsn,
        ConvKind::CcsdsUninv,
        ConvKind::NasaDsnUninv,
    ] {
        let mut st = 0;
        let sym = conv_encode(&bits, kind, &mut st);
        let mut soft: Vec<f32> = sym
            .iter()
            .map(|&s| if s != 0 { 1.0 } else { -1.0 })
            .collect();
        for i in (0..soft.len()).step_by(23) {
            soft[i] = -soft[i];
        }
        assert_eq!(conv_viterbi(&soft, kind, true).unwrap(), bits);
        let mut cs = ConvStream::new(kind);
        for p in soft.chunks(2) {
            cs.push(p[0], p[1]);
        }
        let n = cs.out.len();
        assert!(n >= 200);
        assert_eq!(&cs.out[..], &bits[..n]);
    }
}

#[test]
fn hamming12() {
    for m in 0..=255u8 {
        let w = hamming12_encode(m);
        assert_eq!(hamming12_decode(w), (m, 0));
        for p in 0..12 {
            assert_eq!(hamming12_decode(w ^ (1 << p)), (m, 1));
        }
    }
    assert_eq!(crc16_xmodem(b"123456789"), 0x31C3);
}
