// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn bits_round_trip() {
    let b: Bits = (0..400).map(|i| ((i * 7 + i / 3) % 5 == 0) as u8).collect();
    assert_eq!(g3ruh_descramble(&g3ruh_scramble(&b)), b);
    for o in [Order::Bpsk, Order::Qpsk, Order::Psk8] {
        for k in 0..o.points() {
            let mut out = [0u8; 3];
            symbol_bits(k, o, &mut out);
            assert_eq!(bits_symbol(&out, o), k);
        }
    }
    assert_eq!(pack_bits(&ccsds_sequence(16)), vec![0xFF, 0x48]);
    assert_eq!(
        pack_bits(&parse_bits_or_hex("0x1ACFFC1D")),
        vec![0x1A, 0xCF, 0xFC, 0x1D]
    );
    assert_eq!(parse_bits_or_hex("101"), vec![1, 0, 1]);
    assert!(parse_bits_or_hex("xyz").is_empty());
}

#[test]
fn blind_analysis_finds_rate_and_order() {
    for (o, baud, alpha) in [
        (Order::Bpsk, 1200.0, 0.35),
        (Order::Qpsk, 4800.0, 0.35),
        (Order::Psk8, 2400.0, 0.35),
    ] {
        let g = GenSpec {
            order: o,
            fs: 48000.0,
            baud,
            offset_hz: 700.0,
            esn0_db: 25.0,
            alpha,
            frames: 30,
            ..Default::default()
        };
        let (y, _) = generate(&g);
        let a = analyse(&y, 48000.0, &AnalyseOptions::default());
        eprintln!("{:?}: {} | {:?}", o, a.status, a.log);
        assert!(a.locked, "{o:?}");
        assert_eq!(a.order, o);
        assert!((a.baud - baud).abs() < 0.01 * baud, "{}", a.baud);
        assert!(
            (a.carrier_hz - 700.0).abs() < 0.02 * baud,
            "{}",
            a.carrier_hz
        );
    }
}
