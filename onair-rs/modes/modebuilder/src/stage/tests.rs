// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn crc_check_values() {
    let s = b"123456789";
    let chk = |n: &str, v: u32| {
        let m = crate::def::crc_preset(n).unwrap();
        assert_eq!(crc_compute(&m, s), v, "{n}");
    };
    chk("CRC-8", 0xF4);
    chk("CRC-8/MAXIM", 0xA1);
    chk("CRC-16/CCITT-FALSE", 0x29B1);
    chk("CRC-16/KERMIT", 0x2189);
    chk("CRC-16/X-25", 0x906E);
    chk("CRC-16/ARC", 0xBB3D);
    chk("CRC-16/MODBUS", 0x4B37);
    chk("CRC-16/DNP", 0xEA82);
    chk("CRC-24/OPENPGP", 0x21CF02);
    chk("CRC-32", 0xCBF43926);
    chk("CRC-32C", 0xE3069283);
    chk("CRC-32/BZIP2", 0xFC891918);
}

#[test]
fn line_codes_round_trip() {
    let bits: Vec<u8> = (0..80u32)
        .map(|i| ((i * 7 + i / 3) % 3 == 0) as u8)
        .collect();
    for l in [
        Line::Nrz,
        Line::Nrzi,
        Line::Manchester,
        Line::ManchesterThomas,
        Line::DiffManchester,
        Line::Miller,
        Line::B4b5,
        Line::B8b10,
    ] {
        for t in 0..2 {
            let c = line_encode(&bits, l, t);
            let mut pos = Vec::new();
            let back = line_decode(&c, l, t, 0, &mut pos);
            // the first bit of NRZI / differential codes depends on the level before it
            let skip = usize::from(matches!(l, Line::Nrzi | Line::DiffManchester));
            assert_eq!(&back[skip..bits.len()], &bits[skip..], "{l:?}");
        }
    }
}

#[test]
fn walsh_and_interleave() {
    let bits: Vec<u8> = (0..30).map(|i| (i % 3 == 1) as u8).collect();
    let mut c = walsh_encode(&bits, 3);
    c[5] ^= 1;
    assert_eq!(walsh_decode(&c, 3, 30), bits);
    let mut x = bits.clone();
    interleave(&mut x, 4, 7, true);
    interleave(&mut x, 4, 7, false);
    assert_eq!(x, bits);
}
