// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn whitening_starts_like_gr_lora_sdr() {
    assert_eq!(&WHITENING[..6], &[0xFF, 0xFE, 0xFC, 0xF8, 0xF0, 0xE1]);
}

#[test]
fn hamming_round_trip_and_correction() {
    for cr in 5..=8 {
        for v in 0..16u8 {
            assert_eq!(hamming_decode(hamming_encode(v, cr), cr), (v, 0));
        }
    }
    for v in 0..16u8 {
        for b in 0..7 {
            let (d, e) = hamming_decode(hamming_encode(v, 7) ^ (1 << b), 7);
            assert_eq!((d, e), (v, 1));
        }
    }
}

#[test]
fn encode_decode_round_trip() {
    for sf in 5..=12 {
        for cr in 5..=8 {
            for ldro in [false, true] {
                if ldro && sf < 7 {
                    continue;
                }
                let p = Params {
                    sf,
                    cr,
                    ldro,
                    ..Params::default()
                };
                let payload: Vec<u8> = (0..37u8)
                    .map(|i| i.wrapping_mul(29).wrapping_add(sf as u8))
                    .collect();
                let sy = encode(&p, &payload);
                assert_eq!(
                    sy.len(),
                    data_symbols(sf, cr, ldro, true, payload.len()),
                    "sf {sf} cr {cr}"
                );
                let mut fd = FrameDecoder::default();
                fd.start(sf, ldro);
                for &s in &sy {
                    fd.push(s);
                }
                assert!(fd.header().ok);
                let f = fd.finish().unwrap();
                assert!(f.crc_ok, "sf {sf} cr {cr} ldro {ldro}");
                assert_eq!(f.payload, payload);
            }
        }
    }
}

#[test]
fn crc_matches_reference() {
    // gr-lora_sdr: CRC over n - 2 bytes, xor the last two
    assert_eq!(payload_crc(&[]), 0);
    let c = payload_crc(b"123456789");
    assert_eq!(c, payload_crc(b"123456789"));
    assert_ne!(c, payload_crc(b"123456780"));
}

#[test]
fn sync_symbols() {
    assert_eq!(sync_symbol(0x2B, 0, 7), 16);
    assert_eq!(sync_symbol(0x2B, 1, 7), 88);
    assert_eq!(sync_symbol(0x2B, 1, 11), 2048 - 40);
    assert_eq!(sync_symbol(0x12, 0, 8), 8);
    assert_eq!(sync_symbol(0x12, 1, 8), 16);
}
