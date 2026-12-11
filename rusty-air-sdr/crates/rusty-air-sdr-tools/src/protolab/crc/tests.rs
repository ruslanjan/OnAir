// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::util::Rng;

#[test]
fn catalogue_check_values() {
    // values over "123456789" from the CRC catalogue
    let want = [
        ("CRC-8", 0xF4),
        ("CRC-16/CCITT-FALSE", 0x29B1),
        ("CRC-16/X-25 (HDLC, PPP FCS)", 0x906E),
        ("CRC-16/ARC", 0xBB3D),
        ("CRC-32/ISO-HDLC (Ethernet, zip)", 0xCBF4_3926),
        ("CRC-32C (Castagnoli)", 0xE306_9283),
        ("CRC-16/DECT-X", 0x007F),
        ("CRC-8/MAXIM (Dallas 1-Wire)", 0xA1),
    ];
    for (n, v) in want {
        let m = CRC_CATALOG.iter().find(|m| m.name == n).unwrap();
        assert_eq!(crc_compute(m, b"123456789"), v, "{n}");
    }
}

fn packets(m: &CrcModel, r: &mut Rng, n: usize, len: usize, head: &[u8]) -> Vec<Vec<u8>> {
    (0..n)
        .map(|_| {
            let mut p = head.to_vec();
            let body: Vec<u8> = (0..len).map(|_| r.int(0, 255) as u8).collect();
            p.extend(&body);
            let c = crc_compute(m, &body);
            for k in (0..m.width / 8).rev() {
                p.push((c >> (8 * k)) as u8);
            }
            p
        })
        .collect()
}

#[test]
fn catalogue_search() {
    let mut r = Rng::new(4);
    let m = CRC_CATALOG
        .iter()
        .find(|m| m.name == "CRC-16/CCITT-FALSE")
        .unwrap();
    let pk = packets(m, &mut r, 8, 10, &[0x2D, 0xD4]);
    let h = search_crc(&pk, 2, &CrcOptions::default());
    assert!(!h.is_empty());
    assert_eq!(h[0].name, m.name);
    assert_eq!(h[0].data_start, 2);
    assert_eq!(h[0].matches, 8);
}

#[test]
fn generic_search_solves_unknown_polynomials() {
    let mut r = Rng::new(5);
    let odd = CrcModel {
        name: "",
        width: 16,
        poly: 0x4F13,
        init: 0xFFFF,
        refin: false,
        refout: false,
        xorout: 0,
    };
    let pk = packets(&odd, &mut r, 6, 12, &[]);
    let h = search_crc(&pk, 0, &CrcOptions::default());
    assert!(
        h.iter().any(|h| h.poly == 0x4F13 && h.matches == 6),
        "{h:?}"
    );
    let odd8 = CrcModel {
        name: "",
        width: 8,
        poly: 0x5D,
        init: 0,
        refin: true,
        refout: true,
        xorout: 0,
    };
    let pk = packets(&odd8, &mut r, 6, 9, &[]);
    let h = search_crc(&pk, 0, &CrcOptions::default());
    assert!(h.iter().any(|h| h.width == 8 && h.matches == 6), "{h:?}");
}

#[test]
fn no_false_crc_in_random_data() {
    let mut r = Rng::new(6);
    let mut confident = 0;
    for _ in 0..5 {
        let pk: Vec<Vec<u8>> = (0..8)
            .map(|_| (0..14).map(|_| r.int(0, 255) as u8).collect())
            .collect();
        let h = search_crc(&pk, 0, &CrcOptions::default());
        confident += h
            .iter()
            .filter(|h| h.matches * 10 >= h.total * 6 && h.matches >= 3)
            .count();
    }
    assert_eq!(confident, 0);
}
