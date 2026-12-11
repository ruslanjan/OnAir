// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The common CRC models with their tables. The names are those of the "Catalogue of parametrised CRC algorithms"
//! (reveng.sourceforge.io/crc-catalogue); the check value of each (the checksum of "123456789") is in the tests.

use super::{Crc, CrcTable};

/// CRC-16/IBM-SDLC (X.25, HDLC, ISO 14443-B): reflected 0x1021, start 0xFFFF, result inverted.
pub static CRC16_X25: CrcTable = CrcTable::new(Crc::lsb(16, 0x8408, 0xFFFF, 0xFFFF));
/// CRC-16/KERMIT (CCITT, V.41 LSB first): reflected 0x1021, start 0.
pub static CRC16_KERMIT: CrcTable = CrcTable::new(Crc::lsb(16, 0x8408, 0, 0));
/// CRC-16/MCRF4XX: reflected 0x1021, start 0xFFFF, result not inverted.
pub static CRC16_MCRF4XX: CrcTable = CrcTable::new(Crc::lsb(16, 0x8408, 0xFFFF, 0));
/// CRC-16/IBM-3740 ("CCITT-FALSE"): 0x1021, start 0xFFFF.
pub static CRC16_CCITT_FALSE: CrcTable = CrcTable::new(Crc::msb(16, 0x1021, 0xFFFF, 0));
/// CRC-16/XMODEM: 0x1021, start 0.
pub static CRC16_XMODEM: CrcTable = CrcTable::new(Crc::msb(16, 0x1021, 0, 0));
/// CRC-16/GENIBUS: 0x1021, start 0xFFFF, result inverted.
pub static CRC16_GENIBUS: CrcTable = CrcTable::new(Crc::msb(16, 0x1021, 0xFFFF, 0xFFFF));
/// CRC-16/GSM: 0x1021, start 0, result inverted.
pub static CRC16_GSM: CrcTable = CrcTable::new(Crc::msb(16, 0x1021, 0, 0xFFFF));
/// CRC-16/SPI-FUJITSU ("AUG-CCITT"): 0x1021, start 0x1D0F.
pub static CRC16_AUG_CCITT: CrcTable = CrcTable::new(Crc::msb(16, 0x1021, 0x1D0F, 0));
/// CRC-16/MODBUS: reflected 0x8005, start 0xFFFF.
pub static CRC16_MODBUS: CrcTable = CrcTable::new(Crc::lsb(16, 0xA001, 0xFFFF, 0));
/// CRC-16/CMS: 0x8005, start 0xFFFF.
pub static CRC16_CMS: CrcTable = CrcTable::new(Crc::msb(16, 0x8005, 0xFFFF, 0));
/// CRC-16/EN-13757 (wireless M-Bus): 0x3D65, start 0, result inverted.
pub static CRC16_EN13757: CrcTable = CrcTable::new(Crc::msb(16, 0x3D65, 0, 0xFFFF));
/// CRC-32/ISO-HDLC (IEEE 802.3, zip, PNG): reflected 0x04C11DB7, start and final XOR 0xFFFFFFFF.
pub static CRC32_IEEE: CrcTable =
    CrcTable::new(Crc::lsb(32, 0xEDB8_8320, 0xFFFF_FFFF, 0xFFFF_FFFF));
/// CRC-32/MPEG-2: 0x04C11DB7, start 0xFFFFFFFF.
pub static CRC32_MPEG2: CrcTable = CrcTable::new(Crc::msb(32, 0x04C1_1DB7, 0xFFFF_FFFF, 0));
/// CRC-32/BZIP2: 0x04C11DB7, start and final XOR 0xFFFFFFFF.
pub static CRC32_BZIP2: CrcTable =
    CrcTable::new(Crc::msb(32, 0x04C1_1DB7, 0xFFFF_FFFF, 0xFFFF_FFFF));
/// CRC-24/LTE-A and RTCM "CRC-24Q" share 0x864CFB with start 0 (CRC-24/LTE-A in the catalogue).
pub static CRC24_Q: CrcTable = CrcTable::new(Crc::msb(24, 0x86_4CFB, 0, 0));
