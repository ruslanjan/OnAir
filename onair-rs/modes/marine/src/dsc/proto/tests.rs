// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn feed(d: &mut DscDecoder, bits: &[u8]) {
    for &b in bits {
        d.push_bit(if b == 1 { 0.9 } else { -0.9 });
    }
}

#[test]
fn symbols_round_trip() {
    for s in 0..128 {
        assert_eq!(symbol_decode(symbol_bits(s)), Some(s));
    }
    // a single bit error is always detected
    let b = symbol_bits(125) ^ 0x40;
    assert_eq!(symbol_decode(b), None);
}

#[test]
fn fields() {
    assert_eq!(mmsi_to_symbols("232123456"), Some([23, 21, 23, 45, 60]));
    assert_eq!(mmsi_from_symbols(&[23, 21, 23, 45, 60]), "232123456");
    assert_eq!(mmsi_lenient(&[23, -1, 23, 45, 60]), "23~~23456");
    let p = position_to_symbols(50.85, -1.3);
    let (la, lo, t) = position_from_symbols(&p).unwrap();
    assert!((la - 50.85).abs() < 0.01 && (lo + 1.3).abs() < 0.01, "{t}");
    assert_eq!(t, "50d51'N 001d18'W");
    assert_eq!(frequency_text(&frequency_to_symbols(82910)), "8291.0 kHz");
    assert_eq!(frequency_text(&frequency_to_symbols(900016)), "VHF ch 16");
    assert_eq!(time_from_symbols(88, 88), None);
}

#[test]
fn decode_clean_and_repaired() {
    let body = build_distress("232123456", 103, Some((50.85, -1.3)), Some((12, 34)), 109);
    let bits = frame_bits(&body, 127, 200);
    let mut d = DscDecoder::new(false, false);
    feed(&mut d, &bits);
    assert_eq!(d.calls.len(), 1);
    let c = &d.calls[0];
    assert!(c.ecc_ok);
    assert_eq!(c.kind, "Distress alert");
    assert_eq!(c.from_mmsi, "232123456");
    assert_eq!(c.nature_name, "Grounding");
    assert_eq!(c.time, Some((12, 34)));
    assert_eq!(c.from_country, "United Kingdom");
    // knock out a DX copy of one symbol: the RX copy repairs it
    let mut bits2 = frame_bits(&body, 127, 200);
    let off = 200 + 10 * (12 + 2 * 3);
    bits2[off + 2] ^= 1;
    bits2[off + 5] ^= 1;
    let mut d = DscDecoder::new(false, false);
    feed(&mut d, &bits2);
    assert!(d.calls[0].ecc_ok, "{:?}", d.calls[0]);
    assert_eq!(d.calls[0].from_mmsi, "232123456");
    // inverted bits with an inverting decoder
    let inv: Vec<u8> = bits.iter().map(|b| b ^ 1).collect();
    let mut d = DscDecoder::new(true, false);
    feed(&mut d, &inv);
    assert!(d.calls[0].ecc_ok);
}

#[test]
fn call_kinds() {
    let all = build_all_ships("235012345", 108, 100, 126, 900006, -1);
    let c = parse_call(&all, 127, true, 0);
    assert_eq!(c.kind, "All ships safety call");
    assert_eq!(c.freq_rx, "VHF ch 6");
    let ind = build_individual("002320064", 100, "232123456", 109, 126, 82910, 82910);
    let c = parse_call(&ind, 117, true, 0);
    assert_eq!(c.kind, "Individual call");
    assert_eq!(c.to_type, "coast station");
    let ack = build_distress_ack(
        "002320064",
        "232123456",
        103,
        Some((50.85, -1.3)),
        Some((12, 34)),
        109,
    );
    let c = parse_call(&ack, 127, true, 0);
    assert_eq!(c.kind, "Distress alert acknowledgement");
    assert_eq!(c.distress_mmsi, "232123456");
    assert!(c.pos.is_some());
}

#[test]
fn garbage_bits() {
    let mut d = DscDecoder::new(false, true);
    let mut x = 12345u32;
    for _ in 0..200_000 {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        d.push_bit(if x & 1 == 1 { 0.5 } else { -0.5 });
    }
    assert!(d.calls.iter().all(|c| !c.ecc_ok || c.format >= 0));
}
