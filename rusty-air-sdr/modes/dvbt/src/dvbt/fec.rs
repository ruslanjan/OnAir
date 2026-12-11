// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-T channel decoder, port of `core/src/dvbt/dvbt_fec.cpp`: equalised data cells of each symbol in, transport
//! packets out (symbol and bit de-interleaving, demapping, depuncturing with a blind search of the puncturing phase,
//! Viterbi, byte and packet synchronisation, the Forney de-interleaver, Reed-Solomon and the energy dispersal).

use super::core::*;
use rusty_air_sdr_core::Complex32;

/// Counters of the decoder.
#[derive(Clone, Copy, Debug, Default)]
pub struct FecStats {
    pub packets: u64,
    pub rs_clean: u64,
    pub rs_corrected: u64,
    pub rs_failed: u64,
    pub bytes_corrected: u64,
    pub symbols: u64,
    pub phase_locked: bool,
    pub sync_locked: bool,
    pub punct_phase: usize,
    /// Path metric of the last block against a noiseless one (1 = clean).
    pub viterbi_margin: f64,
}

/// What comes out: good packets, and a mark where packets were lost.
#[derive(Clone, Debug, PartialEq)]
pub enum FecOut {
    Packet([u8; 188]),
    Loss,
}

const L: usize = 192;
const SYMBOLS_PER_BLOCK: usize = 16;
const PUNCT_LEN: [usize; 5] = [1, 2, 3, 5, 7];

pub struct FecDecoder {
    p: Params,
    lp: bool,
    st: FecStats,
    demap: Demapper,
    demap_qpsk: Demapper,
    llr_queue: Vec<f32>,
    blk_cells: Vec<Complex32>,
    blk_n0: Vec<f32>,
    blk_odd: bool,
    carry: Vec<i8>,
    bits: Vec<u8>,
    bit_offset: bool,
    after: Vec<u8>,
    deint: ConvInterleaver,
    group: usize,
    have_group: bool,
    warm: usize,
    sync_misses: usize,
    sync_searches: usize,
    pub out: Vec<FecOut>,
    // work buffers
    c2: Vec<Complex32>,
    n2: Vec<f32>,
    llr: Vec<f32>,
    full: Vec<f32>,
    soft: Vec<i8>,
    window: Vec<i8>,
    dec: Vec<u8>,
}

impl Default for FecDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl FecDecoder {
    pub fn new() -> Self {
        let p = Params::default();
        FecDecoder {
            p,
            lp: false,
            st: FecStats::default(),
            demap: Demapper::new(&constellation(p.modulation, p.hier)),
            demap_qpsk: Demapper::new(&constellation(0, 0)),
            llr_queue: Vec::new(),
            blk_cells: Vec::new(),
            blk_n0: Vec::new(),
            blk_odd: false,
            carry: Vec::new(),
            bits: Vec::new(),
            bit_offset: false,
            after: Vec::new(),
            deint: ConvInterleaver::new(true),
            group: 0,
            have_group: false,
            warm: 0,
            sync_misses: 0,
            sync_searches: 0,
            out: Vec::new(),
            c2: Vec::new(),
            n2: Vec::new(),
            llr: Vec::new(),
            full: Vec::new(),
            soft: Vec::new(),
            window: Vec::new(),
            dec: Vec::new(),
        }
    }

    pub fn configure(&mut self, p: &Params) {
        if !p.same_layout(&self.p) {
            self.p = *p;
            self.demap = Demapper::new(&constellation(p.modulation, p.hier));
            self.reset();
        } else {
            self.p = *p;
        }
    }

    pub fn params(&self) -> &Params {
        &self.p
    }

    /// Hierarchical: decode the low-priority stream.
    pub fn set_low_priority(&mut self, lp: bool) {
        if lp != self.lp {
            self.lp = lp;
            self.reset();
        }
    }

    pub fn stats(&self) -> &FecStats {
        &self.st
    }

    pub fn reset(&mut self) {
        self.st = FecStats::default();
        self.llr_queue.clear();
        self.blk_cells.clear();
        self.blk_n0.clear();
        self.carry.clear();
        self.bits.clear();
        self.after.clear();
        self.bit_offset = false;
        self.deint = ConvInterleaver::new(true);
        self.group = 0;
        self.have_group = false;
        self.warm = 0;
        self.sync_misses = 0;
        self.sync_searches = 0;
    }

    /// A symbol that could not be received: its place is kept with zero LLRs.
    pub fn push_erasure(&mut self, sym: usize, frame: usize) {
        let ns = data_carriers(self.p.mode);
        let cells = vec![Complex32::new(0.0, 0.0); ns];
        let n0 = vec![1e6f32; ns];
        self.push_symbol(&cells, &n0, sym, frame);
    }

    /// One symbol's data cells in carrier order with their noise variance; `sym` 0..67, `frame` 0..3.
    pub fn push_symbol(&mut self, cells: &[Complex32], n0: &[f32], sym: usize, frame: usize) {
        let ns = data_carriers(self.p.mode);
        if cells.len() < ns || n0.len() < ns {
            return;
        }
        let v = bits_per_cell(self.p.modulation);
        let b = interleaver_symbols(&self.p);
        let mut odd = sym & 1 == 1;
        let use_blk = b > 1;
        if use_blk {
            if sym.is_multiple_of(b) {
                self.blk_cells.clear();
                self.blk_n0.clear();
                self.blk_odd = interleaver_odd(&self.p, frame, sym);
            } else if self.blk_cells.is_empty() {
                return;
            }
            self.blk_cells.extend_from_slice(&cells[..ns]);
            self.blk_n0.extend_from_slice(&n0[..ns]);
            if self.blk_cells.len() < ns * b {
                return;
            }
            odd = self.blk_odd;
        }
        let n = ns * b;
        self.c2.resize(n, Complex32::new(0.0, 0.0));
        self.n2.resize(n, 0.0);
        let perm = symbol_permutation(if b > 1 { MODE_8K } else { self.p.mode });
        {
            let (ci, ni) = if use_blk {
                (&self.blk_cells[..], &self.blk_n0[..])
            } else {
                (&cells[..ns], &n0[..ns])
            };
            symbol_deinterleave(perm, odd, ci, ni, &mut self.c2, &mut self.n2);
        }
        if self.p.hier != 0 {
            self.full.resize(n * v, 0.0);
            self.demap.demap(&self.c2, &self.n2, &mut self.full);
            if self.lp {
                bit_deinterleave_lp(&self.full, v, &mut self.llr_queue);
            } else {
                self.llr.resize(n * 2, 0.0);
                for i in 0..n {
                    self.llr[2 * i] = self.full[i * v];
                    self.llr[2 * i + 1] = self.full[i * v + 1];
                }
                bit_deinterleave(&self.llr, 2, &mut self.llr_queue);
            }
        } else {
            self.llr.resize(n * v, 0.0);
            self.demap.demap(&self.c2, &self.n2, &mut self.llr);
            bit_deinterleave(&self.llr, v, &mut self.llr_queue);
        }
        let _ = &self.demap_qpsk;
        self.st.symbols += b as u64;
        if use_blk {
            self.blk_cells.clear();
            self.blk_n0.clear();
        }
        let m = if self.p.hier != 0 {
            if self.lp { v - 2 } else { 2 }
        } else {
            v
        };
        if self.llr_queue.len() >= ns * m * SYMBOLS_PER_BLOCK {
            self.process();
        }
    }

    fn rate(&self) -> u8 {
        if self.p.hier != 0 && self.lp {
            self.p.cr_lp
        } else {
            self.p.cr_hp
        }
    }

    fn process(&mut self) {
        let rate = self.rate().min(4);
        let k = PUNCT_LEN[rate as usize];
        if self.llr_queue.is_empty() {
            return;
        }
        let n = self.llr_queue.len();
        let mut acc = [0f32; 8];
        let n8 = n & !7;
        for c in self.llr_queue[..n8].chunks_exact(8) {
            for j in 0..8 {
                acc[j] += c[j].abs();
            }
        }
        let mut mean: f64 = acc.iter().map(|&x| x as f64).sum();
        for x in &self.llr_queue[n8..] {
            mean += x.abs() as f64;
        }
        mean /= n as f64;
        let scale = (22.0 / mean.max(1e-6)).min(40.0) as f32;
        if !self.st.phase_locked {
            let mut best = (i64::MIN, 0usize);
            let mut s = Vec::new();
            let mut b = Vec::new();
            for ph in 0..k {
                depuncture(&self.llr_queue, rate, ph, scale, &mut s);
                let m = viterbi(&s, &mut b);
                if m > best.0 {
                    best = (m, ph);
                }
            }
            self.st.punct_phase = best.1;
            self.st.phase_locked = true;
            self.carry.clear();
        }
        let used = depuncture(
            &self.llr_queue,
            rate,
            self.st.punct_phase,
            scale,
            &mut self.soft,
        );
        self.window.clear();
        self.window.extend_from_slice(&self.carry);
        self.window.extend_from_slice(&self.soft);
        let steps = self.window.len() / 2;
        let metric = viterbi(&self.window, &mut self.dec);
        self.st.viterbi_margin = if steps > 0 {
            metric as f64 / (steps as f64 * 2.0 * 22.0)
        } else {
            0.0
        };
        let from = if self.carry.is_empty() { 0 } else { L };
        let to = steps.saturating_sub(L);
        if to > from {
            self.bits.extend_from_slice(&self.dec[from..to]);
        }
        let keep = steps.min(2 * L);
        self.carry.clear();
        self.carry
            .extend_from_slice(&self.window[self.window.len() - 2 * keep..]);
        self.llr_queue.drain(..used.min(n));
        self.llr_queue.clear();
        self.packets();
    }

    fn packets(&mut self) {
        if !self.bit_offset {
            if self.bits.len() < 8 * 204 * 12 {
                return;
            }
            let mut best: Option<(usize, usize, usize)> = None;
            let mut by = Vec::new();
            for off in 0..8 {
                let nbytes = (self.bits.len() - off) / 8;
                by.clear();
                by.extend((0..nbytes).map(|i| {
                    self.bits[off + 8 * i..off + 8 * i + 8]
                        .iter()
                        .fold(0u8, |c, &b| (c << 1) | (b & 1))
                }));
                for pos in 0..204 {
                    let mut score = 0;
                    let mut total = 0;
                    let mut i = pos;
                    while i < nbytes {
                        total += 1;
                        if by[i] == 0x47 || by[i] == 0xB8 {
                            score += 1;
                        }
                        i += 204;
                    }
                    if total >= 8 && best.is_none_or(|b| score > b.2) {
                        best = Some((off, pos, score));
                    }
                }
            }
            match best {
                Some((off, pos, score))
                    if score >= 8 && score * 4 >= 3 * ((self.bits.len() - off) / 8 / 204) =>
                {
                    self.bit_offset = true;
                    self.bits.drain(..off + 8 * pos);
                    self.st.sync_locked = true;
                    self.sync_searches = 0;
                    self.deint = ConvInterleaver::new(true);
                    self.warm = 12;
                    self.after.clear();
                }
                _ => {
                    if self.bits.len() > 8 * 204 * 40 {
                        let cut = self.bits.len() - 8 * 204 * 20;
                        self.bits.drain(..cut);
                        self.sync_searches += 1;
                        if self.sync_searches >= 32 {
                            self.sync_searches = 0;
                            self.st.phase_locked = false;
                            self.carry.clear();
                        }
                    }
                    return;
                }
            }
        }
        let nb = self.bits.len() / 8 / 12 * 12;
        if nb == 0 {
            return;
        }
        let start = self.after.len();
        for i in 0..nb {
            let byte = self.bits[8 * i..8 * i + 8]
                .iter()
                .fold(0u8, |c, &b| (c << 1) | (b & 1));
            let o = self.deint.push(byte);
            self.after.push(o);
        }
        let _ = start;
        self.bits.drain(..nb * 8);
        let disp = dispersal();
        let mut pos = 0;
        while self.after.len() - pos >= 204 {
            if self.warm > 0 {
                self.warm -= 1;
                pos += 204;
                continue;
            }
            let blk = &mut self.after[pos..pos + 204];
            let sync_ok = blk[0] == 0x47 || blk[0] == 0xB8;
            let r = RS.decode(blk, false);
            self.st.packets += 1;
            let mut pkt = [0u8; 188];
            pkt.copy_from_slice(&blk[..188]);
            if r < 0 {
                self.st.rs_failed += 1;
            } else if r == 0 {
                self.st.rs_clean += 1;
            } else {
                self.st.rs_corrected += 1;
                self.st.bytes_corrected += r as u64;
            }
            if r >= 0 && pkt[0] == 0xB8 {
                self.group = 0;
                self.have_group = true;
            } else if self.have_group {
                self.group = (self.group + 1) % 8;
            }
            if self.have_group {
                if r >= 0 {
                    let key = &disp[self.group];
                    pkt[0] = 0x47;
                    for i in 1..188 {
                        pkt[i] ^= key[i];
                    }
                    self.out.push(FecOut::Packet(pkt));
                } else if self.out.last() != Some(&FecOut::Loss) {
                    self.out.push(FecOut::Loss);
                }
            }
            if r >= 0 || sync_ok {
                self.sync_misses = 0;
            } else {
                self.sync_misses += 1;
                if self.sync_misses > 100 {
                    self.st.sync_locked = false;
                    self.bit_offset = false;
                    self.bits.clear();
                    self.after.clear();
                    self.sync_misses = 0;
                    self.st.phase_locked = false;
                    self.carry.clear();
                    self.out.push(FecOut::Loss);
                    return;
                }
            }
            pos += 204;
        }
        self.after.drain(..pos);
    }
}
