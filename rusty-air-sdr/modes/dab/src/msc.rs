// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! One sub-channel of the main service channel (EN 300 401 clauses 11.3 and 12, port of `SubDec` in `core/src/dab/dab_rx.cpp`): the time
//! de-interleaver over 16 CIFs (lost CIFs go in as erasures), de-puncturing, Viterbi decoding and energy dispersal, giving one logical frame of
//! `bitrate * 3` bytes every 24 ms.

use crate::fec::*;
use crate::fic::SubChannel;

/// Time interleaving delays (table 21): bit i of a logical frame goes out `DELAY[i % 16]` CIFs late.
pub const DELAY: [usize; 16] = [0, 8, 4, 12, 2, 10, 6, 14, 1, 9, 5, 13, 3, 11, 7, 15];

pub struct SubDecoder {
    pub sub: SubChannel,
    coding: Option<SubCoding>,
    hist: Vec<Vec<i8>>,
    count: u64,
    /// CIFs before the first logical frame is decoded (10 for DAB+: Reed-Solomon and the CRCs catch a failed one).
    early: u64,
    vit: Viterbi,
    one: Vec<i8>,
    mother: Vec<i8>,
    bits: Vec<u8>,
}

impl SubDecoder {
    pub fn new(sub: SubChannel, dab_plus: bool) -> Self {
        let coding = sub_coding(sub.size, sub.prot)
            .filter(|c| c.size_cu == sub.size && sub.start + sub.size <= CIF_CU);
        SubDecoder {
            sub,
            coding,
            hist: vec![Vec::new(); 16],
            count: 0,
            early: if dab_plus { 10 } else { 16 },
            vit: Viterbi::new(),
            one: Vec::new(),
            mother: Vec::new(),
            bits: Vec::new(),
        }
    }

    pub fn usable(&self) -> bool {
        self.coding.is_some()
    }

    pub fn reset(&mut self) {
        self.hist = vec![Vec::new(); 16];
        self.count = 0;
    }

    /// One CIF of soft bits (the whole CIF; `None` = erased). Returns the logical frame decoded and whether most of it was erased.
    pub fn cif(&mut self, cif: Option<&[i8]>) -> Option<(Vec<u8>, bool)> {
        let coding = self.coding.as_ref()?;
        let nbits = self.sub.size * CU_BITS;
        let from = self.sub.start * CU_BITS;
        let slot = (self.count % 16) as usize;
        let h = &mut self.hist[slot];
        h.clear();
        match cif.and_then(|c| c.get(from..from + nbits)) {
            Some(src) => h.extend_from_slice(src),
            None => h.resize(nbits, 0),
        }
        self.count += 1;
        if self.count < self.early {
            return None;
        }
        self.one.clear();
        self.one.resize(nbits, 0);
        let mut zeros = 0usize;
        for i in 0..nbits {
            let back = (15 - DELAY[i & 15]) as u64;
            if back >= self.count {
                zeros += 1;
                continue;
            }
            let t = self.count - 1 - back;
            let v = self.hist[(t % 16) as usize].get(i).copied().unwrap_or(0);
            self.one[i] = v;
            zeros += (v == 0) as usize;
        }
        if self.count < 16 && zeros * 8 > nbits * 3 {
            return None;
        }
        self.mother.clear();
        self.mother.resize(4 * (coding.info_bits + 6), 0);
        for (k, &p) in coding.kept.iter().enumerate() {
            if let Some(m) = self.mother.get_mut(p as usize) {
                *m = self.one.get(k).copied().unwrap_or(0);
            }
        }
        self.vit
            .decode(&self.mother, coding.info_bits, &mut self.bits);
        scramble(&mut self.bits);
        Some((bits_to_bytes(&self.bits), zeros * 4 > nbits * 3))
    }
}
