// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! D-STAR digital voice (GMSK 4800 bit/s, 6.25 kHz): the receiver and the test signal. The frame layer (header CRC and FEC, flags,
//! GPS text parsers) is the safe Rust crate `rust/rusty_air_sdr_dstar`. AMBE voice is not decoded: voice frames are counted.

pub mod rx;
pub mod signal;

#[cfg(test)]
mod tests;

/// The 15-bit frame sync before the header.
pub const FRAME_SYNC: [u8; 15] = [1, 1, 1, 0, 1, 1, 0, 0, 1, 0, 1, 0, 0, 0, 0];
/// The data sync of the first frame of each superframe.
pub const DATA_SYNC: [u8; 24] = [
    1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 1, 0, 1, 0, 0, 0, 1, 1, 0, 1, 0, 0, 0,
];
/// The end of a transmission.
pub const END_PATTERN: [u8; 48] = [
    1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0,
    0, 0, 0, 1, 0, 0, 1, 1, 0, 1, 0, 1, 1, 1, 1, 0,
];
/// The slow data scrambler.
pub const SLOW_SCRAMBLE: [u8; 3] = [0x70, 0x4F, 0x93];
pub const FRAME_BITS: usize = 96;
pub const VOICE_BITS: usize = 72;
pub const SUPERFRAME: usize = 21;
pub const HEADER_BITS: usize = rusty_air_sdr_dstar::fec::HEADER_BITS;
pub const HEADER_BYTES: usize = rusty_air_sdr_dstar::fec::HEADER_BYTES;

/// A header's fields as text.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Header {
    pub flag: [u8; 3],
    pub rpt2: String,
    pub rpt1: String,
    pub ur: String,
    pub my: String,
    pub sfx: String,
}

fn text(t: &rusty_air_sdr_dstar::header::Text) -> String {
    t.b[..t.n.min(8)].iter().map(|&c| c as char).collect()
}

/// Unpacks 41 header bytes; None when the CRC fails.
pub fn header_unpack(b: &[u8; HEADER_BYTES]) -> Option<Header> {
    let (h, ok) = rusty_air_sdr_dstar::header::unpack(b);
    ok.then(|| Header {
        flag: h.flag,
        rpt2: text(&h.rpt2),
        rpt1: text(&h.rpt1),
        ur: text(&h.ur),
        my: text(&h.my),
        sfx: text(&h.sfx),
    })
}

pub fn header_pack(h: &Header) -> [u8; HEADER_BYTES] {
    let mut o = [0u8; HEADER_BYTES];
    rusty_air_sdr_dstar::header::pack(
        h.flag,
        h.rpt2.as_bytes(),
        h.rpt1.as_bytes(),
        h.ur.as_bytes(),
        h.my.as_bytes(),
        h.sfx.as_bytes(),
        &mut o,
    );
    o
}

pub fn flag_text(f: &[u8; 3]) -> String {
    let mut b = [0u8; 96];
    let n = rusty_air_sdr_dstar::header::flag_text(f, &mut b);
    String::from_utf8_lossy(&b[..n]).into_owned()
}
