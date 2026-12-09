// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The named CRC models.

use super::*;

pub(super) struct CrcPresetRow {
    pub(super) name: &'static str,
    pub(super) w: u32,
    pub(super) poly: u32,
    pub(super) init: u32,
    pub(super) ri: bool,
    pub(super) ro: bool,
    pub(super) xo: u32,
}

pub(super) const fn p(
    name: &'static str,
    w: u32,
    poly: u32,
    init: u32,
    ri: bool,
    ro: bool,
    xo: u32,
) -> CrcPresetRow {
    CrcPresetRow {
        name,
        w,
        poly,
        init,
        ri,
        ro,
        xo,
    }
}

pub(super) const CRC_PRESETS: &[CrcPresetRow] = &[
    p("CRC-8", 8, 0x07, 0x00, false, false, 0x00),
    p("CRC-8/SMBUS", 8, 0x07, 0x00, false, false, 0x00),
    p("CRC-8/MAXIM", 8, 0x31, 0x00, true, true, 0x00),
    p("CRC-8/MAXIM-DOW", 8, 0x31, 0x00, true, true, 0x00),
    p("CRC-8/AUTOSAR", 8, 0x2F, 0xFF, false, false, 0xFF),
    p(
        "CRC-16/CCITT-FALSE",
        16,
        0x1021,
        0xFFFF,
        false,
        false,
        0x0000,
    ),
    p("CRC-16/IBM-3740", 16, 0x1021, 0xFFFF, false, false, 0x0000),
    p("CRC-16/CCITT", 16, 0x1021, 0x0000, true, true, 0x0000),
    p("CRC-16/KERMIT", 16, 0x1021, 0x0000, true, true, 0x0000),
    p("CRC-16/XMODEM", 16, 0x1021, 0x0000, false, false, 0x0000),
    p("CRC-16/X-25", 16, 0x1021, 0xFFFF, true, true, 0xFFFF),
    p("CRC-16/IBM", 16, 0x8005, 0x0000, true, true, 0x0000),
    p("CRC-16/ARC", 16, 0x8005, 0x0000, true, true, 0x0000),
    p("CRC-16/MODBUS", 16, 0x8005, 0xFFFF, true, true, 0x0000),
    p("CRC-16/DNP", 16, 0x3D65, 0x0000, true, true, 0xFFFF),
    p(
        "CRC-24/OPENPGP",
        24,
        0x864CFB,
        0xB704CE,
        false,
        false,
        0x000000,
    ),
    p(
        "CRC-32",
        32,
        0x04C11DB7,
        0xFFFF_FFFF,
        true,
        true,
        0xFFFF_FFFF,
    ),
    p(
        "CRC-32/ISO-HDLC",
        32,
        0x04C11DB7,
        0xFFFF_FFFF,
        true,
        true,
        0xFFFF_FFFF,
    ),
    p(
        "CRC-32C",
        32,
        0x1EDC6F41,
        0xFFFF_FFFF,
        true,
        true,
        0xFFFF_FFFF,
    ),
    p(
        "CRC-32/BZIP2",
        32,
        0x04C11DB7,
        0xFFFF_FFFF,
        false,
        false,
        0xFFFF_FFFF,
    ),
];

/// A named CRC model (case does not matter).
pub fn crc_preset(name: &str) -> Option<CrcModel> {
    let n = name.to_ascii_uppercase();
    CRC_PRESETS.iter().find(|r| r.name == n).map(|r| CrcModel {
        name: r.name.into(),
        width: r.w,
        poly: r.poly,
        init: r.init,
        xorout: r.xo,
        refin: r.ri,
        refout: r.ro,
    })
}
