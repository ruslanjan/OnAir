// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Ported from the C++ port of frank-1225/railair-terminal (GPL-3.0-or-later; see THIRD_PARTY.md and docs/railway.md).

//! BCH(26,16) syndromes and error patterns, and the frame finder.

use super::*;

/// The BCH(26,16) remainder of a 26 bit word (generator 0x5B9).
pub fn syndrome(mut word: u32) -> u32 {
    for i in (0..16).rev() {
        if word & (1 << (i + 10)) != 0 {
            word ^= 0x5B9 << i;
        }
    }
    word
}

/// Every error pattern of up to two bits, by syndrome.
pub(super) fn errors() -> &'static [Vec<u32>] {
    static T: OnceLock<Vec<Vec<u32>>> = OnceLock::new();
    T.get_or_init(|| {
        let mut t = vec![Vec::new(); 1024];
        t[0].push(0);
        for i in 0..26 {
            let a = 1u32 << i;
            t[syndrome(a) as usize].push(a);
            for j in 0..i {
                let b = a | (1 << j);
                t[syndrome(b) as usize].push(b);
            }
        }
        t
    })
}

/// The sync word.
pub const SYNC: u32 = 0x0DD4_259F;

#[derive(Clone, Debug)]
pub(super) struct Candidate {
    pub(super) bytes: Vec<u8>,
    pub(super) corrected: u32,
}

/// Finds frames in a bit stream. A syndrome can name several error patterns of up to two bits: all bounded candidates
/// are carried, and only a unique frame passing the CRC and the header checks is published.
#[derive(Clone, Debug, Default)]
pub struct FrameFinder {
    pub syncs: u64,
    pub crc_failures: u64,
    pub rejected: u64,
    pub ambiguous: u64,
    pub(super) shift: u32,
    pub(super) word: u32,
    pub(super) seen: u32,
    pub(super) bits: u32,
    pub(super) active: bool,
    pub(super) inverted: bool,
    pub(super) candidates: Vec<Candidate>,
}

impl FrameFinder {
    pub fn feed(&mut self, bit: bool, out: &mut Vec<Message>) {
        self.shift = (self.shift << 1) | u32::from(bit);
        self.seen = (self.seen + 1).min(32);
        if !self.active {
            if self.seen < 32 {
                return;
            }
            let e = (self.shift ^ SYNC).count_ones();
            if e > 2 && e < 30 {
                return;
            }
            self.active = true;
            self.inverted = e >= 30;
            self.word = 0;
            self.bits = 0;
            self.candidates = vec![Candidate {
                bytes: Vec::new(),
                corrected: 0,
            }];
            self.syncs += 1;
            return;
        }
        self.word = (self.word << 1) | u32::from(bit ^ self.inverted);
        self.bits += 1;
        if self.bits < 26 {
            return;
        }
        let word = self.word & 0x3FF_FFFF;
        let mut pending: BTreeMap<Vec<u8>, u32> = BTreeMap::new();
        let mut valid: BTreeMap<Vec<u8>, Message> = BTreeMap::new();
        for prev in &self.candidates {
            for &mask in &errors()[syndrome(word) as usize] {
                let value = (word ^ mask) >> 10;
                let mut data = prev.bytes.clone();
                data.push((value >> 8) as u8);
                data.push(value as u8);
                let expected = usize::from(data[1]) + 2;
                if data[0] != 0x0C || !(13..=257).contains(&expected) {
                    continue;
                }
                if data.len() >= 12
                    && (usize::from(data[1]) != usize::from(data[10]) + 11
                        || data[7] != 0x1F
                        || data[8] != 0x8C)
                {
                    continue;
                }
                let corrected = prev.corrected + mask.count_ones();
                if data.len() < expected {
                    let e = pending.entry(data).or_insert(corrected);
                    *e = (*e).min(corrected);
                } else {
                    data.truncate(expected);
                    if let Some(mut m) = parse_frame(&data) {
                        m.corrected_bits = corrected;
                        match valid.get(&data) {
                            Some(v) if v.corrected_bits <= corrected => {}
                            _ => {
                                valid.insert(data, m);
                            }
                        }
                    } else {
                        self.crc_failures += 1;
                    }
                }
            }
        }
        self.word = 0;
        self.bits = 0;
        if !valid.is_empty() {
            if valid.len() == 1 {
                out.extend(valid.into_values());
            } else {
                self.ambiguous += 1;
            }
            self.active = false;
            self.candidates.clear();
        } else if pending.is_empty() || pending.len() > 64 {
            self.rejected += 1;
            self.active = false;
            self.candidates.clear();
        } else {
            self.candidates = pending
                .into_iter()
                .map(|(bytes, corrected)| Candidate { bytes, corrected })
                .collect();
        }
    }
}
