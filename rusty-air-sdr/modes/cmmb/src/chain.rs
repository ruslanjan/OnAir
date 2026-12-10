// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CMMB (GY/T 220.1-2006): the forward error correction of the receiver. The equalised carriers of a slot ->
//! the soft demapper (5.4) -> the bit de-interleaver (5.3) -> LDPC (5.2) -> the byte de-interleaver and
//! RS (5.1) -> the payload bytes.
//!
//! The LDPC codewords of a slot are decoded in parallel (rayon); the result does not depend on the
//! scheduling, and nothing is dropped (the C++ app dropped slots when its worker threads fell behind).

use crate::defs::*;
use crate::fec::{bit_il_pos, byte_deinterleave, rs_decode};
use crate::ldpc::{LdpcCode, LdpcDecoder};
use rusty_air_sdr_core::Complex32;
use rayon::prelude::*;

const MAX_ITER: usize = 30;

/// What the chain hands out.
#[derive(Debug, PartialEq)]
pub enum ChainOut {
    /// Payload bytes of a block whose RS codewords all decoded.
    Payload(Vec<u8>),
    /// A block was lost.
    Loss,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct ChainStats {
    pub codewords_ok: u64,
    pub codewords_bad: u64,
    pub rs_ok: u64,
    pub rs_bad: u64,
    pub rs_corrected: u64,
    pub blocks_ok: u64,
    pub blocks_bad: u64,
    pub iterations: usize,
}

pub struct Chain {
    pub cfg: TxConfig,
    bytes: Vec<u8>,
    /// Per slot of `bytes`: a codeword of that slot did not decode.
    ldpc_bad: Vec<bool>,
    aligned: bool,
    pub stats: ChainStats,
}

/// The max-log soft demapper: positive means a zero bit; `rel` is 1 / noise variance of the carrier.
pub fn demap(m: Modulation, y: Complex32, rel: f32, out: &mut [f32]) {
    let pts = m.points();
    let bits = m.bits();
    let y = if y.re.is_finite() && y.im.is_finite() {
        y
    } else {
        Complex32::new(0.0, 0.0)
    };
    let rel = if rel.is_finite() {
        rel.clamp(0.0, 1e6)
    } else {
        0.0
    };
    for (b, o) in out.iter_mut().enumerate().take(bits) {
        let (mut d0, mut d1) = (f32::MAX, f32::MAX);
        for (k, p) in pts.iter().enumerate() {
            let d = (y - p).norm_sqr();
            if (k >> b) & 1 == 1 {
                d1 = d1.min(d);
            } else {
                d0 = d0.min(d);
            }
        }
        *o = ((d1 - d0) * rel).clamp(-1e4, 1e4);
    }
}

impl Chain {
    pub fn new(cfg: TxConfig) -> Chain {
        Chain {
            cfg,
            bytes: Vec::new(),
            ldpc_bad: Vec::new(),
            aligned: false,
            stats: ChainStats::default(),
        }
    }

    pub fn reset(&mut self) {
        self.bytes.clear();
        self.ldpc_bad.clear();
        self.aligned = false;
    }

    /// Drops `slots` slots from the front of the byte buffer.
    fn drop_slots(&mut self, slots: usize) {
        let n = (slots * self.cfg.slot_bytes()).min(self.bytes.len());
        self.bytes.drain(..n);
        let k = slots.min(self.ldpc_bad.len());
        self.ldpc_bad.drain(..k);
    }

    /// The soft bits of a slot, de-interleaved: 15 * bps codewords of 9216 values.
    pub fn soft_bits(&self, carriers: &[Complex32], rel: &[f32]) -> Vec<f32> {
        let m = self.cfg.modulation;
        let bps = m.bits();
        let map = carrier_map();
        let mut llr = vec![0f32; PAYLOAD_CARRIERS * bps];
        let mut p = 0;
        'outer: for s in 0..SYMBOLS {
            for i in 0..VALID {
                if map.kind[s % 2][i] != 0 {
                    continue;
                }
                if p >= PAYLOAD_CARRIERS {
                    break 'outer;
                }
                let r = rel.get(p).copied().unwrap_or(0.0);
                demap(
                    m,
                    carriers[s * VALID + i],
                    r,
                    &mut llr[p * bps..(p + 1) * bps],
                );
                p += 1;
            }
        }
        let mut out = vec![0f32; llr.len()];
        for b in 0..bps {
            let base = b * PAYLOAD_CARRIERS;
            for i in 0..PAYLOAD_CARRIERS {
                out[base + i] = llr[base + bit_il_pos(i)];
            }
        }
        out
    }

    /// One slot of carriers in; whole byte interleaver blocks out.
    pub fn push_slot(
        &mut self,
        carriers: &[Complex32],
        rel: &[f32],
        sync: bool,
        out: &mut Vec<ChainOut>,
    ) {
        if carriers.len() < SLOT_CARRIERS {
            return;
        }
        let llr = self.soft_bits(carriers, rel);
        let code = LdpcCode::get(self.cfg.rate);
        let k = self.cfg.rate.info_bits();
        let res: Vec<(bool, usize, Vec<u8>)> = llr
            .par_chunks(LDPC_N)
            .map_init(LdpcDecoder::new, |dec, cl| {
                let mut bits = vec![0u8; LDPC_N];
                let ok = dec.decode(code, cl, &mut bits, MAX_ITER);
                let info: Vec<u8> = (0..k).map(|j| code.info_bit(&bits, j)).collect();
                (ok, dec.iterations, info)
            })
            .collect();
        let mut slot = vec![0u8; self.cfg.slot_bytes()];
        let any_bad = res.iter().any(|r| !r.0);
        for (c, (ok, it, info)) in res.iter().enumerate() {
            if *ok {
                self.stats.codewords_ok += 1;
            } else {
                self.stats.codewords_bad += 1;
            }
            self.stats.iterations = *it;
            for (j, &b) in info.iter().enumerate() {
                let i = c * k + j;
                slot[i >> 3] |= b << (i & 7);
            }
        }
        if sync {
            // the byte interleaver starts a new block in this slot (Table 7, bit 6)
            if !self.bytes.is_empty() {
                out.push(ChainOut::Loss);
            }
            self.bytes.clear();
            self.ldpc_bad.clear();
            self.aligned = true;
        }
        self.bytes.extend_from_slice(&slot);
        self.ldpc_bad.push(any_bad);
        self.blocks(out);
        // bounded: never more than two blocks waiting
        if self.ldpc_bad.len() > 4 {
            self.drop_slots(self.ldpc_bad.len() - 2);
        }
    }

    fn blocks(&mut self, out: &mut Vec<ChainOut>) {
        let mi = self.cfg.mi();
        let block = mi * 240;
        let krs = self.cfg.rs.info_bytes();
        let mut rows = vec![0u8; block];
        while self.bytes.len() >= block {
            byte_deinterleave(mi, &self.bytes[..block], &mut rows);
            let mut good = 0;
            let mut payload = vec![0u8; mi * krs];
            for r in 0..mi {
                let mut cw = [0u8; 240];
                cw.copy_from_slice(&rows[r * 240..(r + 1) * 240]);
                if let Some(n) = rs_decode(self.cfg.rs, &mut cw) {
                    good += 1;
                    self.stats.rs_corrected += n as u64;
                    for j in 0..krs {
                        payload[j * mi + r] = cw[j];
                    }
                }
            }
            self.stats.rs_ok += good as u64;
            self.stats.rs_bad += (mi - good) as u64;
            // RS(240,240) has no check of its own: a codeword the LDPC did not decode loses the block
            let unchecked_bad =
                self.cfg.rs == RsCode::R240 && self.ldpc_bad.iter().take(2).any(|&b| b);
            if good < mi || unchecked_bad {
                self.stats.blocks_bad += 1;
                if !self.aligned {
                    // still looking for the start of a block: shift by one slot
                    self.drop_slots(1);
                    continue;
                }
                self.drop_slots(2);
                out.push(ChainOut::Loss);
                continue;
            }
            self.stats.blocks_ok += 1;
            self.aligned = true;
            self.drop_slots(2);
            out.push(ChainOut::Payload(payload));
        }
    }
}
