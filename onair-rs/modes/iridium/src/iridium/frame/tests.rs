// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Iridium frame layer (no radio): classification, BCH, de-interleaving and field decoding of one burst, pager message assembly,
// and the builders for the test signal. Port of `core/src/iridium/iridium_frame.cpp`, written from the field layouts of
// iridium-toolkit (bitsparser.py, bch.py, FORMAT.md) and the symbol mapping of gr-iridium; the code is our own.
//
// Bits are one per byte (0 / 1), beginning with the first bit after the unique word, in gr-iridium's RAW order. The decoder swaps
// the two bits of every symbol first, as the toolkit does, so everything below works in the toolkit's own order.

use super::*;

fn burst(bits: Bits) -> BurstBits {
    BurstBits {
        bits,
        downlink: true,
        ..Default::default()
    }
}

#[test]
fn ira_round_trip() {
    let f = decode_burst(&burst(build_ira(17, 5, 25.0, 55.0, 780.0, &[0x1234_5678])));
    assert!(f.ok, "{f:?}");
    assert_eq!(f.ftype, FrameType::Ira);
    assert_eq!((f.sat_id, f.beam_id, f.paged), (17, 5, 1));
    assert_eq!(f.tmsis, vec![0x1234_5678]);
    assert!(
        (f.lat - 25.0).abs() < 0.5 && (f.lon - 55.0).abs() < 0.5 && (f.alt_km - 780.0).abs() < 8.0
    );
    assert_eq!(build_ira(1, 2, 0.0, 0.0, 0.0, &[]).len(), 864);
}

#[test]
fn ibc_isy_ida_round_trip() {
    let t = 1_791_374_400.0;
    let mut b = burst(build_ibc(33, 7, t));
    b.ref_unix = t;
    let f = decode_burst(&b);
    assert!(f.ok && f.ftype == FrameType::Ibc && f.sat_id == 33 && f.beam_id == 7 && f.has_time);
    assert!((f.unix_time - t).abs() < 0.1);
    let f = decode_burst(&burst(build_isy()));
    assert!(f.ok && f.ftype == FrameType::Isy);
    let f = decode_burst(&burst(build_ida(b"HELLO IRIDIUM", 3, true)));
    assert!(f.ok && f.ftype == FrameType::Ida, "{f:?}");
    assert_eq!((f.ida_ctr, f.ida_cont, f.ida_len), (3, true, 13));
    assert_eq!(crate::util::unhex(&f.hex), b"HELLO IRIDIUM");
    let mut rng = crate::util::Noise::new(3);
    let f = decode_burst(&burst(build_voice_like(&mut rng)));
    assert_eq!(f.ftype, FrameType::Voice);
}

#[test]
fn pager_round_trip_and_bit_errors() {
    let text = "CALL OFFICE ASAP RE SHIPMENT 2231. CUSTOMS NEED THE INVOICE AND THE PACKING LIST BEFORE 1700 TODAY";
    let parts = build_msg_parts(2201844, 5, text);
    assert_eq!(parts.len(), 2);
    let mut asm = MsgAssembler::default();
    let mut done = Vec::new();
    for (i, p) in parts.iter().enumerate() {
        let mut p = p.clone();
        p[100 + 7 * i] ^= 1; // one bit error: BCH fixes it
        let f = decode_burst(&burst(p));
        assert!(f.ok && f.ftype == FrameType::Msg, "{f:?}");
        done.extend(asm.feed(&f, i as f64));
    }
    assert_eq!(done.len(), 1);
    assert!(done[0].complete && done[0].text == text && done[0].ric == 2201844);
    let f = decode_burst(&burst(build_msg_bcd(1234567, 2, "5551234")));
    assert!(f.ok && f.msg_text == "5551234");
}

#[test]
fn soft_repair_fixes_a_block() {
    let bits = build_ira(9, 3, 10.0, 20.0, 780.0, &[]);
    let mut d = bits.clone();
    let mut rel = vec![1.0f32; d.len()];
    // three errors in the first block of the toolkit order: BCH alone cannot fix them
    let sw: Vec<usize> = (0..d.len()).collect();
    let sw = swap_pairs(&sw);
    let blk = de_int3(&sw, 96);
    for &q in &blk[0][..3] {
        d[q] ^= 1;
        rel[q] = 0.01;
    }
    let mut b = burst(d);
    b.rel = rel;
    let f = decode_burst(&b);
    assert!(f.ok && f.sat_id == 9, "{f:?}");
}

#[test]
fn random_bits_never_panic() {
    let mut n = crate::util::Noise::new(7);
    let mut ok = 0;
    for len in [0usize, 1, 31, 63, 64, 70, 96, 200, 358, 400, 864, 900] {
        for _ in 0..50 {
            let bits: Bits = (0..len).map(|_| (n.next_u32() & 1) as u8).collect();
            let rel: Vec<f32> = (0..len).map(|_| n.uniform() as f32).collect();
            for down in [true, false] {
                let f = decode_burst(&BurstBits {
                    bits: bits.clone(),
                    downlink: down,
                    rel: rel.clone(),
                    ..Default::default()
                });
                if f.ok && f.ftype != FrameType::Voice && f.ftype != FrameType::Unknown {
                    ok += 1;
                }
            }
        }
    }
    assert!(ok < 6, "{ok} random frames accepted");
}
