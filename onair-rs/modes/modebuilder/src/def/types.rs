// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The value types of a definition: modulation, line code, FEC, CRC, fields.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mod {
    Ook,
    Ask,
    Fsk,
    Gfsk,
    Gmsk,
    Psk,
    /// Parsed so a definition loads, but not received (see the README, Not ported).
    Ofdm,
}

impl Mod {
    pub fn name(self) -> &'static str {
        match self {
            Mod::Ook => "OOK",
            Mod::Ask => "ASK",
            Mod::Fsk => "FSK",
            Mod::Gfsk => "GFSK",
            Mod::Gmsk => "GMSK",
            Mod::Psk => "PSK",
            Mod::Ofdm => "OFDM",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pulse {
    None,
    Rrc,
    Rc,
    Gaussian,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Line {
    Nrz,
    Nrzi,
    Manchester,
    ManchesterThomas,
    DiffManchester,
    Miller,
    B4b5,
    B8b10,
}

impl Line {
    pub fn name(self) -> &'static str {
        match self {
            Line::Nrz => "NRZ",
            Line::Nrzi => "NRZI",
            Line::Manchester => "Manchester",
            Line::ManchesterThomas => "Manchester-Thomas",
            Line::DiffManchester => "Differential-Manchester",
            Line::Miller => "Miller",
            Line::B4b5 => "4b5b",
            Line::B8b10 => "8b10b",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Polarity {
    Normal,
    Inverted,
    Auto,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Scrambler {
    None,
    Additive,
    Multiplicative,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LenMode {
    Fixed,
    LengthField,
    EndFlag,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fec {
    None,
    Repetition,
    Hamming,
    Convolutional,
    ReedSolomon,
}

impl Fec {
    pub fn name(self) -> &'static str {
        match self {
            Fec::None => "none",
            Fec::Repetition => "repetition",
            Fec::Hamming => "hamming",
            Fec::Convolutional => "convolutional",
            Fec::ReedSolomon => "reed_solomon",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FieldType {
    Uint,
    Int,
    Bool,
    Enum,
    Bitflags,
    Ascii,
    Bcd,
    Float32,
    Lat,
    Lon,
    Hex,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CrcKind {
    None,
    Crc,
    Sum8,
    Xor8,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PayloadKind {
    None,
    Text,
    Hex,
}

/// A bit pattern, right-aligned: the last bit sent is bit 0.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct BitPattern {
    pub value: u64,
    pub bits: u32,
}

impl BitPattern {
    /// The bits, first sent first.
    pub fn to_bits(&self) -> Vec<u8> {
        (0..self.bits)
            .map(|i| ((self.value >> (self.bits - 1 - i)) & 1) as u8)
            .collect()
    }
}

/// A CRC model in the catalogue's form (poly, init, xorout not reflected).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CrcModel {
    pub name: String,
    pub width: u32,
    pub poly: u32,
    pub init: u32,
    pub xorout: u32,
    pub refin: bool,
    pub refout: bool,
}

impl Default for CrcModel {
    fn default() -> Self {
        CrcModel {
            name: String::new(),
            width: 16,
            poly: 0x1021,
            init: 0xFFFF,
            xorout: 0,
            refin: false,
            refout: false,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Field {
    pub name: String,
    pub offset_bits: u32,
    pub width_bits: u32,
    pub ty: FieldType,
    pub little: bool,
    pub scale: f64,
    pub offset: f64,
    pub units: String,
    pub format: String,
    pub enum_table: Vec<(i64, String)>,
    pub flags: Vec<(u32, String)>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct DisplayRule {
    /// Empty: always.
    pub when_field: String,
    pub equals: f64,
    pub tmpl: String,
}
