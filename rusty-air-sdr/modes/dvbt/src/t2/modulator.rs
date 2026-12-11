// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-T2 test transmitter, port of the single-PLP path of `core/src/t2/t2gen.cpp`: P1, L1-pre and L1-post in the
//! P2 symbols, one type-1 data PLP carrying a transport stream in BB frames (normal mode), FEC, mapping, cell, time and
//! frequency interleaving, pilots and the OFDM symbols. One frame at a time, at the native rate of the bandwidth.

use super::fec::{PlpFec, bb_randomiser, bch_for, bit_map, cell_interleave, dims, qam_map_block};
use super::l1::{self, L1Post, L1Pre, PlpConf, PlpDyn};
use super::ldpc::ldpc_for;
use super::ofdm::*;
use super::tables::*;
use crate::dvbt::modulator::PacketSource;
use crate::fft::Fft;
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_mode_tvcore::bbunpack::{BbHeader, crc8};

pub const P1_LEN: usize = 2048;
pub const P1_C: usize = 542;
pub const P1_A: usize = 1024;
pub const P1_B: usize = 482;

/// What the transmitter sends.
#[derive(Clone, Copy, Debug)]
pub struct T2TxParams {
    /// S2 field 1: FFT size (0 2K, 1 8K, 2 4K, 3 1K, 4 16K, 5 32K).
    pub fft: u8,
    pub gi: u8,
    pub ext: bool,
    /// 0..7 = PP1..PP8.
    pub pp: u8,
    pub l1_mod: u32,
    pub plp: PlpFec,
    pub ti_blocks: usize,
    /// Symbols after P1 (P2 included); 0 = about 60 ms.
    pub symbols: usize,
    pub seed: u32,
    pub cell_id: u32,
}

impl Default for T2TxParams {
    fn default() -> Self {
        T2TxParams {
            fft: 1,
            gi: 2,
            ext: false,
            pp: 1,
            l1_mod: 1,
            plp: PlpFec {
                short: false,
                rate: 2,
                modulation: 2,
                rotation: true,
            },
            ti_blocks: 3,
            symbols: 0,
            seed: 1,
            cell_id: 0x1001,
        }
    }
}

/// The P1 symbol of S1 / S2 (2048 samples).
pub fn p1_symbol(s1: usize, s2: usize) -> Vec<Complex32> {
    let mut bits = Vec::with_capacity(384);
    let mut put = |b: u8| {
        for j in (0..8).rev() {
            bits.push((b >> j) & 1);
        }
    };
    for &b in &S1_PATTERNS[s1 % 8] {
        put(b);
    }
    for &b in &S2_PATTERNS[s2 % 16] {
        put(b);
    }
    for &b in &S1_PATTERNS[s1 % 8] {
        put(b);
    }
    let c = p1_carriers(&bits);
    let synth = |shift: i32| {
        let mut x = vec![Complex32::new(0.0, 0.0); 1024];
        for i in 0..384 {
            let f = P1_ACTIVE_CARRIERS[i] as i32 + 86 - 512 + shift;
            x[f.rem_euclid(1024) as usize] = Complex32::new(c[i], 0.0);
        }
        let mut fft = Fft::new(1024);
        fft.inverse(&mut x);
        let sc = 1.0 / 384f32.sqrt();
        x.iter_mut().for_each(|v| *v *= sc);
        x
    };
    let a = synth(0);
    let sh = synth(1);
    let mut out = Vec::with_capacity(P1_LEN);
    out.extend_from_slice(&sh[..P1_C]);
    out.extend_from_slice(&a);
    out.extend_from_slice(&sh[P1_C..P1_C + P1_B]);
    out
}

/// The P1 scrambling sequence (+-1).
pub fn p1_randomiser() -> [f32; 384] {
    let mut r = [0f32; 384];
    let mut sr = 0x4e46u32;
    for v in r.iter_mut() {
        let b = (sr ^ (sr >> 1)) & 1;
        *v = if b != 0 { -1.0 } else { 1.0 };
        sr >>= 1;
        if b != 0 {
            sr |= 0x4000;
        }
    }
    r
}

/// The 384 carrier values (+-1) of the P1 bits: DBPSK, then the scrambler.
pub fn p1_carriers(bits: &[u8]) -> Vec<f32> {
    let rnd = p1_randomiser();
    let mut d = 1f32;
    (0..384)
        .map(|i| {
            if bits.get(i).copied().unwrap_or(0) != 0 {
                d = -d;
            }
            d * rnd[i]
        })
        .collect()
}

pub struct T2Modulator {
    p: T2TxParams,
    pm: PilotMap,
    n: usize,
    g: usize,
    symbols: usize,
    p1: Vec<Complex32>,
    pre: L1Pre,
    post: L1Post,
    blocks: usize,
    frame_no: u32,
    rng: u32,
    crc_prev: u8,
    src: PacketSource,
    fft: Fft,
}

impl T2Modulator {
    pub fn new(p: T2TxParams, src: PacketSource) -> Option<T2Modulator> {
        let m = fft_mode(p.fft)?;
        let pm = PilotMap::new(PilotConfig {
            fft: p.fft,
            ext: p.ext && m.k_ext > 0,
            pp: p.pp,
            tr: false,
            gi: p.gi,
        })?;
        let n = m.n;
        let g = guard_samples(n, p.gi);
        let symbols = if p.symbols > 0 {
            p.symbols
        } else {
            let tsym = (n + g) as f64 * 7.0 / 64.0 * 1e-6;
            ((0.060 / tsym).round() as usize).max(m.n_p2 + 2).min(400)
        };
        let s2sig = if p.gi >= 4 && m.code == 5 {
            7
        } else if p.gi >= 4 && m.code == 1 {
            6
        } else {
            m.code as u32
        };
        let p1 = p1_symbol(0, (s2sig << 1) as usize);
        let mut pre = L1Pre {
            bwt_ext: pm.cfg.ext as u32,
            s2: s2sig << 1,
            guard_interval: p.gi as u32,
            l1_mod: p.l1_mod,
            pilot_pattern: p.pp as u32,
            cell_id: p.cell_id,
            network_id: 0x3085,
            system_id: 0x8001,
            num_frames: 255,
            num_data_syms: (symbols - m.n_p2) as u32,
            num_rf: 1,
            version: 2,
            post_scrambled: 1,
            ..Default::default()
        };
        let d = dims(&p.plp)?;
        let mut post = L1Post {
            sub_slices: 1,
            num_plp: 1,
            rf: vec![(0, 522_000_000)],
            plps: vec![PlpConf {
                id: 0,
                kind: 1,
                payload_type: 3,
                group_id: 1,
                cod: p.plp.rate as u32,
                modulation: p.plp.modulation as u32,
                rotation: p.plp.rotation as u32,
                fec_type: (!p.plp.short) as u32,
                frame_interval: 1,
                time_il_length: p.ti_blocks as u32,
                plp_mode: 1,
                ..Default::default()
            }],
            dynamic: vec![PlpDyn::default()],
            ..Default::default()
        };
        // capacity: the P2 cells after L1 and the data symbols' cells
        let mut tmp = pre.clone();
        let n_post = l1::encode_post(&mut tmp, &post, m.n_p2, false).len();
        let n_pre = 1840;
        let mut cap = (m.n_p2 * pm.c_p2).saturating_sub(n_pre + n_post);
        for s in m.n_p2..symbols {
            cap += pm.cells_of(s, symbols);
        }
        let blocks = cap / d.cells_per_block;
        if blocks == 0 {
            return None;
        }
        post.plps[0].num_blocks_max = blocks as u32;
        post.dynamic[0].num_blocks = blocks as u32;
        // set the L1 sizes once
        let _ = l1::encode_post(&mut pre, &post, m.n_p2, false);
        Some(T2Modulator {
            p,
            pm,
            n,
            g,
            symbols,
            p1,
            pre,
            post,
            blocks,
            frame_no: 0,
            rng: p.seed.max(1),
            crc_prev: 0,
            src,
            fft: Fft::new(n),
        })
    }

    pub fn frame_len(&self) -> usize {
        P1_LEN + self.symbols * (self.n + self.g)
    }

    pub fn blocks(&self) -> usize {
        self.blocks
    }

    pub fn symbols(&self) -> usize {
        self.symbols
    }

    pub fn l1(&self) -> (&L1Pre, &L1Post) {
        (&self.pre, &self.post)
    }

    fn rand(&mut self) -> u32 {
        let mut x = self.rng;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.rng = x;
        x
    }

    fn dummy(&mut self) -> Complex32 {
        let a = std::f32::consts::FRAC_1_SQRT_2;
        let r = self.rand();
        Complex32::new(
            if r & 1 != 0 { a } else { -a },
            if r & 2 != 0 { a } else { -a },
        )
    }

    /// The cells of this frame's FEC blocks (after cell and time interleaving).
    fn plp_cells(&mut self) -> Vec<Complex32> {
        let f = self.p.plp;
        let (Some(d), Some(ldpc), Some(map)) =
            (dims(&f), ldpc_for(f.short, f.rate), Some(bit_map(&f)))
        else {
            return Vec::new();
        };
        let Some(bch) = bch_for(f.short, d.t) else {
            return Vec::new();
        };
        let rnd = bb_randomiser();
        let npk = (d.k_bch - 80) / 1504;
        let mut cells = Vec::with_capacity(self.blocks * d.cells_per_block);
        // the CRC-8 in place of a sync byte is that of the packet before, also across BB frames
        let mut crc_prev = self.crc_prev;
        let mut bits = vec![0u8; d.n_ldpc];
        let mut labels = vec![0u16; d.cells_per_block];
        let mut cl = Vec::new();
        for _ in 0..self.blocks {
            let h = BbHeader {
                dfl: (npk * 1504) as u16,
                syncd: 0,
                ..Default::default()
            };
            let mut bytes = h.build().to_vec();
            for _ in 0..npk {
                let pk = (self.src)();
                bytes.push(crc_prev);
                bytes.extend_from_slice(&pk[1..]);
                crc_prev = crc8(&pk[1..]);
            }
            bits.fill(0);
            for (i, &b) in bytes.iter().enumerate() {
                for q in 0..8 {
                    bits[i * 8 + q] = (b >> (7 - q)) & 1;
                }
            }
            for i in 0..d.k_bch {
                bits[i] ^= rnd[i];
            }
            bch.encode(&mut bits, d.k_bch);
            ldpc.encode(&mut bits);
            for (c, l) in labels.iter_mut().enumerate() {
                let mut v = 0u16;
                for k in 0..d.bits_per_cell {
                    v = (v << 1) | bits[map[c * d.bits_per_cell + k] as usize] as u16;
                }
                *l = v;
            }
            qam_map_block(&f, &labels, &mut cl);
            cells.extend_from_slice(&cl);
        }
        self.crc_prev = crc_prev;
        let mut out = Vec::new();
        cell_interleave(&f, self.blocks, self.p.ti_blocks, &cells, &mut out);
        out
    }

    /// Appends one T2 frame (P1 and the symbols).
    pub fn next_frame(&mut self, out: &mut Vec<Complex32>) {
        out.extend_from_slice(&self.p1);
        self.post.frame_idx = self.frame_no % self.pre.num_frames.max(1);
        self.frame_no = self.frame_no.wrapping_add(1);
        let mut pre = self.pre.clone();
        let n_p2 = self.pm.n_p2;
        let post_cells = l1::encode_post(&mut pre, &self.post, n_p2, false);
        let pre_cells = l1::encode_pre(&pre);
        let c_p2 = self.pm.c_p2;
        let plp = self.plp_cells();
        let mut used = 0;
        let mut stream = Vec::with_capacity(n_p2 * c_p2);
        stream.extend_from_slice(&pre_cells);
        stream.extend_from_slice(&post_cells);
        while stream.len() < n_p2 * c_p2 {
            if used < plp.len() {
                stream.push(plp[used]);
                used += 1;
            } else {
                let d = self.dummy();
                stream.push(d);
            }
        }
        let p2sym = l1::p2_distribute(&stream, n_p2, c_p2, pre_cells.len(), post_cells.len());
        let k = self.pm.k;
        let kc = (k - 1) / 2;
        let norm = 5.0 / (27.0 * k as f32).sqrt();
        let mut types = Vec::new();
        let mut x = vec![Complex32::new(0.0, 0.0); self.n];
        for s in 0..self.symbols {
            self.pm.symbol_types(s, self.symbols, &mut types);
            let ncells = types.iter().filter(|&&t| t == CELL_DATA).count();
            let h = freq_seq(self.p.fft, ncells, s & 1 == 1);
            let logical: Vec<Complex32> = if s < n_p2 {
                p2sym[s].clone()
            } else {
                (0..ncells)
                    .map(|_| {
                        if used < plp.len() {
                            used += 1;
                            plp[used - 1]
                        } else {
                            self.dummy()
                        }
                    })
                    .collect()
            };
            x.fill(Complex32::new(0.0, 0.0));
            let mut j = 0;
            for kk in 0..k {
                let bin = (kk + self.n - kc) % self.n;
                match types[kk] {
                    CELL_DATA => {
                        x[bin] = logical.get(h[j] as usize).copied().unwrap_or_default();
                        j += 1;
                    }
                    CELL_P2_PAPR | CELL_TR_PAPR => {}
                    t => x[bin] = Complex32::new(self.pm.pilot(s, kk, t), 0.0),
                }
            }
            self.fft.inverse(&mut x);
            x.iter_mut().for_each(|v| *v *= norm);
            out.extend_from_slice(&x[self.n - self.g..]);
            out.extend_from_slice(&x);
        }
    }
}
