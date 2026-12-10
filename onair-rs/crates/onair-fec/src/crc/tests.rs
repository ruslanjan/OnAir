// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// The textbook form, written apart from the code under test: the remainder of the long division, with the
/// reflection of the Rocksoft model done on the data and on the result.
fn reference(w: u32, poly: u32, init: u32, refl: bool, xorout: u32, data: &[u8]) -> u32 {
    let mask = if w == 32 { u32::MAX } else { (1 << w) - 1 };
    let mut reg = init & mask;
    for &b in data {
        let b = if refl { b.reverse_bits() } else { b };
        for k in (0..8).rev() {
            let top = (reg >> (w - 1)) & 1;
            reg = (reg << 1) & mask;
            if top ^ ((b >> k) & 1) as u32 != 0 {
                reg ^= poly;
            }
        }
    }
    if refl {
        reg = reg.reverse_bits() >> (32 - w);
    }
    (reg ^ xorout) & mask
}

fn rng(s: &mut u64) -> u64 {
    *s ^= *s << 13;
    *s ^= *s >> 7;
    *s ^= *s << 17;
    *s
}

#[test]
fn catalogue_check_values() {
    let d = b"123456789";
    let all: [(&str, &CrcTable, u32); 15] = [
        ("X25", &CRC16_X25, 0x906E),
        ("KERMIT", &CRC16_KERMIT, 0x2189),
        ("MCRF4XX", &CRC16_MCRF4XX, 0x6F91),
        ("CCITT_FALSE", &CRC16_CCITT_FALSE, 0x29B1),
        ("XMODEM", &CRC16_XMODEM, 0x31C3),
        ("GENIBUS", &CRC16_GENIBUS, 0xD64E),
        ("GSM", &CRC16_GSM, 0xCE3C),
        ("AUG_CCITT", &CRC16_AUG_CCITT, 0xE5CC),
        ("MODBUS", &CRC16_MODBUS, 0x4B37),
        ("CMS", &CRC16_CMS, 0xAEE7),
        ("EN13757", &CRC16_EN13757, 0xC2B7),
        ("IEEE", &CRC32_IEEE, 0xCBF4_3926),
        ("MPEG2", &CRC32_MPEG2, 0x0376_E6E7),
        ("BZIP2", &CRC32_BZIP2, 0xFC89_1918),
        ("24Q", &CRC24_Q, 0xCD_E703),
    ];
    for (name, t, want) in all {
        assert_eq!(t.bytes(d), want, "{name} with the table");
        assert_eq!(t.model().bytes(d), want, "{name} bit by bit");
    }
}

#[test]
fn equal_to_the_reference_for_random_models_and_data() {
    let mut s = 0x1234_5678_9ABC_DEF1u64;
    for round in 0..400 {
        let w = 8 + (rng(&mut s) % 25) as u32;
        let mask = if w == 32 { u32::MAX } else { (1 << w) - 1 };
        let poly = (rng(&mut s) as u32 & mask) | 1;
        let init = rng(&mut s) as u32 & mask;
        let xorout = rng(&mut s) as u32 & mask;
        let n = (rng(&mut s) % 70) as usize;
        let data: Vec<u8> = (0..n).map(|_| (rng(&mut s) >> 24) as u8).collect();
        // left shift
        let c = Crc::msb(w, poly, init, xorout);
        let want = reference(w, poly, init, false, xorout, &data);
        assert_eq!(c.bytes(&data), want, "msb round {round}");
        assert_eq!(
            CrcTable::new(c).bytes(&data),
            want,
            "msb table round {round}"
        );
        // right shift: the same polynomial and start value, bit reversed
        let rp = poly.reverse_bits() >> (32 - w);
        let ri = init.reverse_bits() >> (32 - w);
        let c = Crc::lsb(w, rp, ri, xorout);
        let want = reference(w, poly, init, true, xorout, &data);
        assert_eq!(c.bytes(&data), want, "lsb round {round}");
        assert_eq!(
            CrcTable::new(c).bytes(&data),
            want,
            "lsb table round {round}"
        );
    }
}

#[test]
fn bits_are_equal_to_bytes() {
    let mut s = 77u64;
    let data: Vec<u8> = (0..41).map(|_| (rng(&mut s) >> 24) as u8).collect();
    let msb_first: Vec<u8> = data
        .iter()
        .flat_map(|&b| (0..8).rev().map(move |k| (b >> k) & 1))
        .collect();
    let lsb_first: Vec<u8> = data
        .iter()
        .flat_map(|&b| (0..8).map(move |k| (b >> k) & 1))
        .collect();
    for t in [&CRC16_CCITT_FALSE, &CRC32_MPEG2, &CRC24_Q, &CRC16_GSM] {
        assert_eq!(t.bits(&msb_first), t.bytes(&data));
    }
    for t in [&CRC16_X25, &CRC32_IEEE, &CRC16_MODBUS] {
        assert_eq!(t.bits(&lsb_first), t.bytes(&data));
    }
    // only the lowest bit of an element counts
    let dirty: Vec<u8> = msb_first.iter().map(|&b| b | 0xA4).collect();
    assert_eq!(CRC16_XMODEM.bits(&dirty), CRC16_XMODEM.bits(&msb_first));
}

#[test]
fn steps_and_small_widths() {
    let d = b"The quick brown fox";
    for t in [&CRC16_X25, &CRC32_MPEG2] {
        let (a, b) = d.split_at(7);
        let reg = t.update(t.update(t.start(), a), b);
        assert_eq!(t.finish(reg), t.bytes(d));
        assert_eq!(t.model().update(t.model().update(t.start(), a), b), reg);
    }
    // CRC-5/USB and CRC-7/MMC of the catalogue
    assert_eq!(Crc::lsb(5, 0x14, 0x1F, 0x1F).bytes(b"123456789"), 0x19);
    assert_eq!(Crc::msb(7, 0x09, 0, 0).bytes(b"123456789"), 0x75);
    assert_eq!(Crc::msb(8, 0x07, 0, 0).bytes(b"123456789"), 0xF4);
    assert_eq!(Crc::msb(16, 0x1021, 0, 0).bytes(&[]), 0);
    assert_eq!(CRC32_IEEE.bytes(&[]), 0);
}
