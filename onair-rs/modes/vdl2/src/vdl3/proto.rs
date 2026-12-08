// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! VDL Mode 3 bit layer (ICAO Annex 10 Vol III Part I 6.4): the four training sequences, the burst kinds and their lengths, the
//! Golay (24,12) code of the management and header words, the Mode 2 scrambler and the Reed-Solomon (72,62) word of a V/D data burst.

use crate::d8psk::{GRAY_BITS, step_for_bits};
use crate::rs::Rs;
use std::sync::OnceLock;

/// Training symbols.
pub const SYNC_SYMS: usize = 16;
pub const RS_N: usize = 72;
pub const RS_K: usize = 62;
/// User information bits of a V/D burst.
pub const VD_BITS: usize = 576;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sync {
    S1 = 0,
    S1Star = 1,
    S2 = 2,
    S2Star = 3,
}

impl Sync {
    pub fn name(self) -> &'static str {
        match self {
            Sync::S1 => "S1",
            Sync::S1Star => "S1*",
            Sync::S2 => "S2",
            Sync::S2Star => "S2*",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Kind {
    /// S2*, 32 symbols.
    MUplink,
    /// S2*, 128 symbols.
    MUplink3T,
    /// S2*, 40 symbols (3T handoff check).
    Handoff,
    /// S2*, 16 symbols (downlink).
    PollResponse,
    /// S1, 16 symbols.
    MDownlink,
    /// S1*, 16 symbols.
    NetEntry,
    /// S2, the user information is a good Reed-Solomon word.
    VdData,
    /// S2, anything else: vocoder frames (or data too damaged to correct).
    VdVoice,
}

pub const KINDS: [Kind; 8] = [
    Kind::MUplink,
    Kind::MUplink3T,
    Kind::Handoff,
    Kind::PollResponse,
    Kind::MDownlink,
    Kind::NetEntry,
    Kind::VdData,
    Kind::VdVoice,
];

impl Kind {
    pub fn name(self) -> &'static str {
        match self {
            Kind::MUplink => "M uplink",
            Kind::MUplink3T => "M uplink (3T)",
            Kind::Handoff => "H handoff check",
            Kind::PollResponse => "Poll response",
            Kind::MDownlink => "M downlink",
            Kind::NetEntry => "Net entry request",
            Kind::VdData => "V/D data",
            Kind::VdVoice => "V/D voice",
        }
    }
    /// Symbols after the training sequence.
    pub fn payload_symbols(self) -> usize {
        match self {
            Kind::MUplink => 32,
            Kind::MUplink3T => 128,
            Kind::Handoff => 40,
            Kind::PollResponse | Kind::MDownlink | Kind::NetEntry => 16,
            Kind::VdData | Kind::VdVoice => 200,
        }
    }
    /// Golay words after the training (V/D: the header only).
    pub fn golay_words(self) -> usize {
        match self {
            Kind::VdData | Kind::VdVoice => 1,
            k => k.payload_symbols() / 8,
        }
    }
    pub fn sync(self) -> Sync {
        match self {
            Kind::MDownlink => Sync::S1,
            Kind::NetEntry => Sync::S1Star,
            Kind::VdData | Kind::VdVoice => Sync::S2,
            _ => Sync::S2Star,
        }
    }
    pub fn is_uplink(self) -> bool {
        matches!(self, Kind::MUplink | Kind::MUplink3T | Kind::Handoff)
    }
    pub fn from_sync(s: Sync, symbols: usize) -> Option<Kind> {
        match (s, symbols) {
            (Sync::S1, 16) => Some(Kind::MDownlink),
            (Sync::S1Star, 16) => Some(Kind::NetEntry),
            (Sync::S2, 200) => Some(Kind::VdData),
            (Sync::S2Star, 16) => Some(Kind::PollResponse),
            (Sync::S2Star, 32) => Some(Kind::MUplink),
            (Sync::S2Star, 40) => Some(Kind::Handoff),
            (Sync::S2Star, 128) => Some(Kind::MUplink3T),
            _ => None,
        }
    }
}

// Annex 10 Vol III, Part I: 6.4.4.2.1.2 (S1, S1*), 6.4.4.3.1.2 (S2), 6.4.4.1.1.2 (S2*), each sent from left to right
const SYNC_TEXT: [&str; 4] = [
    "000 111 001 001 010 110 000 011 100 110 011 111 010 101 100 101",
    "000 001 111 111 100 000 110 101 010 000 101 001 100 011 010 011",
    "000 111 011 010 000 100 001 010 100 101 011 110 001 110 101 111",
    "000 001 101 100 110 010 111 100 010 011 101 000 111 000 011 001",
];

/// The 48 bits (16 symbols x 3, first sent first) of a training sequence.
pub fn sync_bits(s: Sync) -> Vec<u8> {
    SYNC_TEXT[s as usize]
        .bytes()
        .filter(|c| *c == b'0' || *c == b'1')
        .map(|c| c - b'0')
        .collect()
}

/// The absolute phases (units of pi/4) of the 16 training symbols from a ramp at phase 0.
pub fn sync_phases(s: Sync) -> &'static [u8; SYNC_SYMS] {
    static T: OnceLock<[[u8; SYNC_SYMS]; 4]> = OnceLock::new();
    let t = T.get_or_init(|| {
        let mut a = [[0u8; SYNC_SYMS]; 4];
        for (i, row) in a.iter_mut().enumerate() {
            let b = sync_bits(SYNC_STARS[i]);
            let mut cur = 0u8;
            for (k, c) in b.chunks(3).enumerate() {
                cur = (cur + step_for_bits((c[0] << 2) | (c[1] << 1) | c[2])) % 8;
                row[k] = cur;
            }
        }
        a
    });
    &t[s as usize]
}

const SYNC_STARS: [Sync; 4] = [Sync::S1, Sync::S1Star, Sync::S2, Sync::S2Star];

// 6.4.4.1.2: the parity part of G (the first 12 columns of each row; the last 12 are the identity)
const GOLAY_P: [u16; 12] = [
    0b110101110001,
    0b011111001001,
    0b111010010101,
    0b011000111011,
    0b111001101100,
    0b101100110110,
    0b100110011011,
    0b010110111100,
    0b001011011110,
    0b000101101111,
    0b110111000110,
    0b101011100011,
];

/// Data bit 11 is x1 (row 1 of G).
fn parity_of(d: u32) -> u32 {
    let mut p = 0;
    for (i, r) in GOLAY_P.iter().enumerate() {
        if d & (1 << (11 - i)) != 0 {
            p ^= *r as u32;
        }
    }
    p
}

/// syndrome -> error pattern + 1 for every pattern of 3 or fewer errors (0: none).
fn syndrome_table() -> &'static [u32] {
    static T: OnceLock<Vec<u32>> = OnceLock::new();
    T.get_or_init(|| {
        let mut t = vec![0u32; 4096];
        let mut add = |e: u32| {
            let s = ((e >> 12) & 0xFFF) ^ parity_of(e & 0xFFF);
            if t[s as usize] == 0 {
                t[s as usize] = e + 1;
            }
        };
        add(0);
        for a in 0..24 {
            add(1 << a);
            for b in a + 1..24 {
                add((1 << a) | (1 << b));
                for c in b + 1..24 {
                    add((1 << a) | (1 << b) | (1 << c));
                }
            }
        }
        t
    })
}

/// The 24-bit word, bit 23 first sent: 12 parity bits, then the data (bit 11 first).
pub fn golay_encode(d: u32) -> u32 {
    let d = d & 0xFFF;
    (parity_of(d) << 12) | d
}

/// (data, bits corrected), or None when more than three bits are wrong.
pub fn golay_decode(w: u32) -> Option<(u32, u32)> {
    let w = w & 0xFF_FFFF;
    let s = ((w >> 12) & 0xFFF) ^ parity_of(w & 0xFFF);
    let e1 = syndrome_table()[s as usize];
    if e1 == 0 {
        return None;
    }
    let e = e1 - 1;
    Some(((w ^ e) & 0xFFF, e.count_ones()))
}

/// XOR with the Mode 2 scrambler sequence (6.4.3.1.4), started at the first bit given.
pub fn scramble(bits: &mut [u8]) {
    let mut s: u16 = 0x6959;
    for b in bits {
        let x = ((s ^ (s >> 14)) & 1) as u8;
        s = (s >> 1) | ((x as u16) << 14);
        *b ^= x;
    }
}

fn rs() -> &'static Rs {
    static R: OnceLock<Rs> = OnceLock::new();
    R.get_or_init(|| Rs::new(0x187, RS_N - RS_K, 120, 1))
}

/// The 72-octet code word of up to 62 data octets (zero padded).
pub fn rs_encode(data: &[u8]) -> Vec<u8> {
    let mut d = vec![0u8; RS_K];
    let n = data.len().min(RS_K);
    d[..n].copy_from_slice(&data[..n]);
    let p = rs().encode(&d);
    d.extend(p);
    d
}

/// Corrects a 72-octet word in place: octets corrected, or None.
pub fn rs_decode(cw: &mut [u8]) -> Option<usize> {
    if cw.len() != RS_N {
        return None;
    }
    rs().decode(cw)
}

/// The bits after the training (not yet scrambled): the Golay words of `info`, and for V/D the 576 user bits (data: the RS word of
/// `data`, voice: `voice`).
pub fn payload_bits(k: Kind, info: &[u32], data: &[u8], voice: &[u8]) -> Vec<u8> {
    let mut b = Vec::with_capacity(3 * k.payload_symbols());
    for i in 0..k.golay_words() {
        let w = golay_encode(info.get(i).copied().unwrap_or(0));
        b.extend((0..24).rev().map(|j| ((w >> j) & 1) as u8));
    }
    match k {
        Kind::VdData => {
            for o in rs_encode(data) {
                b.extend((0..8).map(|j| (o >> j) & 1));
            }
        }
        Kind::VdVoice => b.extend((0..VD_BITS).map(|i| voice.get(i).copied().unwrap_or(0) & 1)),
        _ => {}
    }
    b
}

/// A whole burst as bits: the training sequence, then the scrambled payload.
pub fn burst_bits(k: Kind, info: &[u32], data: &[u8], voice: &[u8]) -> Vec<u8> {
    let mut b = sync_bits(k.sync());
    let mut p = payload_bits(k, info, data, voice);
    scramble(&mut p);
    b.extend(p);
    b
}

#[derive(Clone, Debug, Default)]
pub struct Decoded {
    pub kind: Option<Kind>,
    /// 12 information bits of each Golay word (V/D: the header).
    pub info: Vec<u32>,
    pub golay_fixed: u32,
    pub golay_ok: bool,
    pub rs_ok: bool,
    pub rs_fixed: usize,
    /// V/D data: the 62 information octets.
    pub data: Vec<u8>,
    /// V/D voice: the 72 user information octets as received.
    pub raw: Vec<u8>,
}

/// Descrambled payload bits of a burst with this training and `symbols` symbols after it.
pub fn decode_payload(sync: Sync, symbols: usize, bits: &[u8]) -> Option<Decoded> {
    let k = Kind::from_sync(sync, symbols)?;
    if bits.len() < symbols * 3 {
        return None;
    }
    let mut out = Decoded {
        kind: Some(k),
        golay_ok: true,
        ..Default::default()
    };
    for i in 0..k.golay_words() {
        let w = bits[24 * i..24 * i + 24]
            .iter()
            .fold(0u32, |w, &b| (w << 1) | (b & 1) as u32);
        match golay_decode(w) {
            Some((d, n)) => {
                out.golay_fixed += n;
                out.info.push(d);
            }
            None => {
                out.golay_ok = false;
                out.info.push(w & 0xFFF);
            }
        }
    }
    if k == Kind::VdData {
        let cw: Vec<u8> = (0..RS_N)
            .map(|i| (0..8).fold(0u8, |o, j| o | ((bits[24 + 8 * i + j] & 1) << j)))
            .collect();
        let mut fixed = cw.clone();
        match rs_decode(&mut fixed) {
            Some(n) => {
                out.rs_ok = true;
                out.rs_fixed = n;
                fixed.truncate(RS_K);
                out.data = fixed;
            }
            None => {
                out.kind = Some(Kind::VdVoice);
                out.raw = cw;
            }
        }
    }
    Some(out)
}

/// "A5C 012 ..." (3 hex digits a word).
pub fn info_hex(v: &[u32]) -> String {
    v.iter()
        .map(|w| format!("{:03X}", w & 0xFFF))
        .collect::<Vec<_>>()
        .join(" ")
}

/// The octets as text when at least 90 % of them (zero padding left out) are printable ASCII, else None.
pub fn printable_text(b: &[u8]) -> Option<String> {
    let n = b.iter().rposition(|&c| c != 0).map_or(0, |i| i + 1);
    if n < 4 {
        return None;
    }
    let good = b[..n].iter().filter(|c| (32..127).contains(*c)).count();
    (good * 10 >= n * 9).then(|| {
        b[..n]
            .iter()
            .map(|&c| {
                if (32..127).contains(&c) {
                    c as char
                } else {
                    '.'
                }
            })
            .collect()
    })
}

/// The three bits of a phase step (units of pi/4).
pub fn step_bits(step: u8) -> u8 {
    GRAY_BITS[(step & 7) as usize]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::Rng;

    #[test]
    fn golay_is_the_extended_golay_code() {
        let mut w = [0usize; 25];
        for d in 0..4096 {
            w[golay_encode(d).count_ones() as usize] += 1;
        }
        assert_eq!((w[0], w[8], w[12], w[16], w[24]), (1, 759, 2576, 759, 1));
        let mut r = Rng::new(3);
        let mut detected = 0;
        for _ in 0..800 {
            let d = r.below(4096) as u32;
            let c = golay_encode(d);
            let mut e = 0u32;
            while e.count_ones() < 3 {
                e |= 1 << r.below(24);
            }
            assert_eq!(golay_decode(c ^ e), Some((d, 3)));
            while e.count_ones() < 4 {
                e |= 1 << r.below(24);
            }
            if golay_decode(c ^ e).is_none() {
                detected += 1;
            }
        }
        assert_eq!(detected, 800);
    }

    #[test]
    fn rs_corrects_five() {
        let mut r = Rng::new(4);
        let mut flagged = 0;
        for t in 0..100 {
            let data: Vec<u8> = (0..RS_K).map(|_| r.below(256) as u8).collect();
            let cw = rs_encode(&data);
            assert_eq!(cw.len(), RS_N);
            let mut bad = cw.clone();
            let ne = if t < 50 { 5 } else { 6 };
            let mut pos = Vec::new();
            while pos.len() < ne {
                let p = r.below(RS_N as u64) as usize;
                if !pos.contains(&p) {
                    pos.push(p);
                    bad[p] ^= 1 + r.below(255) as u8;
                }
            }
            let res = rs_decode(&mut bad);
            if ne == 5 {
                assert_eq!(res, Some(5));
                assert_eq!(bad, cw);
            } else if res.is_none() {
                flagged += 1;
            }
        }
        assert!(flagged >= 45, "{flagged} of 50 six-error words flagged");
    }

    #[test]
    fn syncs() {
        for (a, b) in [(Sync::S1, Sync::S1Star), (Sync::S2, Sync::S2Star)] {
            let (pa, pb) = (sync_phases(a), sync_phases(b));
            for q in 1..SYNC_SYMS {
                let da = (pa[q] + 8 - pa[q - 1]) % 8;
                let db = (pb[q] + 8 - pb[q - 1]) % 8;
                assert_eq!((da + 4) % 8, db, "{} {}", a.name(), b.name());
            }
            assert_eq!(sync_bits(a).len(), 48);
            assert_eq!(pa[0], 0);
        }
    }

    #[test]
    fn bursts_round_trip() {
        for k in KINDS {
            let info: Vec<u32> = (0..k.golay_words() as u32)
                .map(|i| 0x5A3 + 77 * i)
                .collect();
            let voice: Vec<u8> = (0..VD_BITS).map(|i| (i * 7 % 3 == 0) as u8).collect();
            let b = burst_bits(k, &info, b"HELLO", &voice);
            assert_eq!(b.len(), 48 + 3 * k.payload_symbols());
            let mut p = b[48..].to_vec();
            scramble(&mut p);
            let d = decode_payload(k.sync(), k.payload_symbols(), &p).unwrap();
            assert_eq!(d.kind, Some(k));
            assert!(d.golay_ok);
            assert_eq!(d.info, info);
            if k == Kind::VdData {
                assert!(d.rs_ok);
                assert_eq!(printable_text(&d.data).as_deref(), Some("HELLO"));
            }
        }
    }
}
