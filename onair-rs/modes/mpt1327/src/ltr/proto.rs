// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LTR word format (a port of `core/src/ltr/ltr_proto.cpp`, clean-room from public descriptions):
//! 40 bits, MSB first: the 9-bit sync 0x158, then AREA 1, GO-TO 5, HOME 5, ID 8, FREE 5, then 7 check bits.
//! 300 bit/s subaudible NRZ below 150 Hz. Talkgroup text A-HH-GGG; ids 240-247 tokens, 253 busy, 254 callsign ID,
//! 255 idle. The check bits are the XOR of one 7-bit value per set information bit; the table and the inverted-check
//! behaviour of inbound words are from DSheirer/sdrtrunk (GPL-3, CRCLTR.java, Copyright Dennis Sheirer).

pub const BAUD: f64 = 300.0;
pub const SYNC: u32 = 0x158;
pub const WORD_BITS: usize = 40;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Word {
    pub area: u32,
    pub goto_ch: u32,
    pub home: u32,
    pub id: u32,
    pub free_ch: u32,
    pub chk: u32,
}

impl Default for Word {
    fn default() -> Self {
        Word {
            area: 0,
            goto_ch: 0,
            home: 1,
            id: 255,
            free_ch: 31,
            chk: 0,
        }
    }
}

/// One 7-bit value per information bit, AREA first (sdrtrunk CRCLTR, GPL-3).
const CHK: [u8; 24] = [
    0x38, 0x1C, 0x0E, 0x46, 0x23, 0x51, 0x68, 0x75, 0x7A, 0x3D, 0x1F, 0x4F, 0x26, 0x52, 0x29, 0x15,
    0x0B, 0x45, 0x62, 0x31, 0x19, 0x0D, 0x07, 0x43,
];

impl Word {
    pub fn info(&self) -> u32 {
        ((self.area & 1) << 23)
            | ((self.goto_ch & 31) << 18)
            | ((self.home & 31) << 13)
            | ((self.id & 255) << 5)
            | (self.free_ch & 31)
    }
    /// The 7 check bits of the 24 information bits.
    pub fn checksum(&self) -> u32 {
        let info = self.info();
        (0..24)
            .filter(|i| (info >> (23 - i)) & 1 != 0)
            .fold(0u32, |c, i| c ^ u32::from(CHK[i as usize]))
    }
    /// chk == checksum, or (inverted words only) chk == ~checksum.
    pub fn check_ok(&self, inverted: bool) -> bool {
        let c = self.checksum();
        self.chk == c || (inverted && self.chk == (c ^ 127))
    }
    /// home 1-20, go-to 0-20 or 29-31, free 0-20 or 31.
    pub fn plausible(&self) -> bool {
        (1..=20).contains(&self.home)
            && (self.goto_ch <= 20 || self.goto_ch >= 29)
            && (self.free_ch <= 20 || self.free_ch == 31)
    }
    /// "A-HH-GGG".
    pub fn talkgroup(&self) -> String {
        format!("{}-{:02}-{:03}", self.area, self.home, self.id)
    }
    /// 40 bits as a number, the first bit most significant; chk written as given.
    pub fn encode(&self) -> u64 {
        (u64::from(SYNC) << 31) | (u64::from(self.info()) << 7) | u64::from(self.chk & 127)
    }
    /// The word of 40 bits; None when the sync is not 0x158.
    pub fn parse(w: u64) -> Option<Word> {
        if (w >> 31) & 0x1FF != u64::from(SYNC) {
            return None;
        }
        let g = |sh: u32, n: u32| ((w >> sh) & ((1 << n) - 1)) as u32;
        Some(Word {
            area: g(30, 1),
            goto_ch: g(25, 5),
            home: g(20, 5),
            id: g(12, 8),
            free_ch: g(7, 5),
            chk: g(0, 7),
        })
    }
}

/// "idle", "callsign ID", "busy", "token" or "".
pub fn kind_of(id: u32) -> &'static str {
    match id {
        255 => "idle",
        254 => "callsign ID",
        253 => "busy",
        240..=247 => "token",
        _ => "",
    }
}
